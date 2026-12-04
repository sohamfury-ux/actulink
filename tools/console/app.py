"""Setup / live plotting / gain tuning / firmware / diagnostics console.

Run: ACTULINK_IFACE=sim uvicorn tools.console.app:app --port 8080   (or ACTULINK_IFACE=can0)
"""
import asyncio
import os
from dataclasses import asdict
from pathlib import Path
from typing import Dict

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel
from starlette.concurrency import run_in_threadpool

from actulink import Actuator, Bus, DeviceError, Fault, Mode, Param
from actulink.tuning import step_response

bus = Bus(os.environ.get("ACTULINK_IFACE", "sim"), timeout=float(os.environ.get("ACTULINK_TIMEOUT", "0.25")))
app = FastAPI(title="Actuator console")


class EnableIn(BaseModel):
    on: bool


class CommandIn(BaseModel):
    mode: str
    setpoint: float = 0.0


class StepIn(BaseModel):
    amplitude: float = 0.5
    duration: float = 1.0


@app.exception_handler(DeviceError)
async def _device_error(_, exc: DeviceError):
    return JSONResponse({"detail": str(exc)}, status_code=409)


@app.exception_handler(TimeoutError)
async def _timeout(_, exc: TimeoutError):
    return JSONResponse({"detail": str(exc)}, status_code=504)


def fault_names(mask: int):
    return [f.name for f in Fault if f.value and mask & f.value]


@app.get("/")
def index():
    return FileResponse(Path(__file__).with_name("index.html"))


@app.get("/api/actuators")
def discover():
    return [asdict(d) for d in bus.discover()]


@app.get("/api/actuators/{node}/state")
def state(node: int):
    return asdict(Actuator(bus, node).state())


@app.post("/api/actuators/{node}/enable")
def enable(node: int, body: EnableIn):
    return {"enabled": Actuator(bus, node).enable(body.on)}


@app.post("/api/actuators/{node}/command")
def command(node: int, body: CommandIn):
    if body.mode not in Mode.__members__:
        raise HTTPException(422, f"mode must be one of {list(Mode.__members__)}")
    return asdict(Actuator(bus, node).command(Mode[body.mode], body.setpoint))


@app.post("/api/actuators/{node}/clear_faults")
def clear_faults(node: int):
    Actuator(bus, node).clear_faults()
    return {"ok": True}


@app.get("/api/actuators/{node}/params")
def get_params(node: int):
    return Actuator(bus, node).params()


@app.put("/api/actuators/{node}/params")
def set_params(node: int, body: Dict[str, float]):
    unknown = set(body) - set(Param.__members__)
    if unknown:
        raise HTTPException(422, f"unknown parameters: {sorted(unknown)}")
    act = Actuator(bus, node)
    return {name: act.set_param(Param[name], value) for name, value in body.items()}


@app.post("/api/actuators/{node}/step")
def step(node: int, body: StepIn):
    trace, target, metrics = step_response(Actuator(bus, node), body.amplitude, body.duration)
    return {"trace": trace, "target": target, "metrics": metrics}


@app.post("/api/actuators/{node}/firmware")
async def firmware(node: int, request: Request):
    image = await request.body()
    if len(image) < 3:
        raise HTTPException(422, "firmware image too small")
    return {"firmware": await run_in_threadpool(Actuator(bus, node).update_firmware, image)}


@app.get("/api/diagnostics")
def diagnostics():
    devices = []
    for d in bus.discover():
        s = Actuator(bus, d.node).state()
        devices.append({**asdict(d), "temperature": s.temperature, "enabled": s.enabled,
                        "mode": Mode(s.mode).name, "faults": fault_names(s.faults)})
    return {"bus": dict(bus.stats), "devices": devices}


@app.websocket("/ws/{node}")
async def telemetry(ws: WebSocket, node: int):
    """Streams state at ~50 Hz for live plotting."""
    await ws.accept()
    act = Actuator(bus, node)
    try:
        while True:
            await ws.send_json(asdict(await run_in_threadpool(act.state)))
            await asyncio.sleep(0.02)
    except (WebSocketDisconnect, RuntimeError, TimeoutError, DeviceError):
        pass
