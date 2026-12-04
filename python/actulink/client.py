"""High-level host SDK: discover, configure, command and monitor actuators."""
from __future__ import annotations

import logging
import queue
import threading
import time
import zlib
from typing import Callable, Dict, List, Optional, Tuple, Union

from . import protocol as p
from .protocol import Cmd, DeviceError, DeviceInfo, Frame, FwOp, Mode, Param, State
from .transport import Transport, open_transport

log = logging.getLogger(__name__)
StateCallback = Callable[[int, State], None]


class Bus:
    """Owns a transport and a background RX thread that routes replies to waiting requests.

    Thread-safe: requests to different nodes/commands run concurrently; requests with the same
    (cmd, node) key are serialized so replies can never be mismatched.
    """

    def __init__(self, transport: Union[Transport, str] = "sim", timeout: float = 0.25):
        self._t = open_transport(transport) if isinstance(transport, str) else transport
        self.timeout = timeout
        self.stats = {"tx": 0, "rx": 0, "timeouts": 0, "errors": 0}
        self._waiters: Dict[Tuple[int, int], "queue.Queue"] = {}
        self._key_locks: Dict[Tuple[int, int], threading.Lock] = {}
        self._lock = threading.Lock()
        self._listeners: List[StateCallback] = []
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, name="actulink-rx", daemon=True)
        self._thread.start()

    def __enter__(self) -> "Bus":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def close(self) -> None:
        self._running = False
        self._thread.join(timeout=1.0)
        self._t.close()

    def _rx_loop(self) -> None:
        while self._running:
            frame = self._t.recv(0.05)
            if frame is None:
                continue
            cmd, node, reply = p.parse_id(frame.arb_id)
            if not reply:
                continue
            self.stats["rx"] += 1
            if cmd in (Cmd.COMMAND, Cmd.STATE) and not p.is_error(frame.data):
                state = State.unpack(frame.data)
                for cb in list(self._listeners):
                    try:
                        cb(node, state)
                    except Exception:
                        log.exception("state listener failed")
            with self._lock:
                q = self._waiters.get((cmd, node)) or self._waiters.get((cmd, p.BROADCAST))
            if q is not None:
                q.put((node, frame.data))

    def subscribe(self, callback: StateCallback) -> Callable[[], None]:
        """Call `callback(node, state)` for every telemetry reply. Returns an unsubscribe function."""
        self._listeners.append(callback)
        return lambda: self._listeners.remove(callback)

    def post(self, cmd: Cmd, node: int, payload: bytes = b"") -> None:
        """Send without waiting (e.g. cyclic commands in a control loop); replies reach subscribers."""
        self._t.send(Frame(p.make_id(cmd, node), payload))
        self.stats["tx"] += 1

    def request(self, cmd: Cmd, node: int, payload: bytes = b"", timeout: Optional[float] = None,
                accept: Optional[Callable[[bytes], bool]] = None) -> bytes:
        """Send and wait for the reply. `accept` rejects stale replies (e.g. a late answer to an earlier request)."""
        key = (int(cmd), node)
        with self._lock:
            key_lock = self._key_locks.setdefault(key, threading.Lock())
        with key_lock:
            q: "queue.Queue" = queue.Queue()
            with self._lock:
                self._waiters[key] = q
            try:
                self.post(cmd, node, payload)
                deadline = time.monotonic() + (timeout or self.timeout)
                while True:
                    _, data = q.get(timeout=max(0.0, deadline - time.monotonic()))
                    if accept is None or p.is_error(data) or accept(data):
                        break
            except queue.Empty:
                self.stats["timeouts"] += 1
                raise TimeoutError(f"node {node}: no reply to {cmd.name}") from None
            finally:
                with self._lock:
                    self._waiters.pop(key, None)
        if p.is_error(data):
            self.stats["errors"] += 1
            raise DeviceError(data[1])
        return data

    def discover(self, window: float = 0.2) -> List[DeviceInfo]:
        """Broadcast DISCOVER and collect every reply that arrives within `window` seconds."""
        key, q = (int(Cmd.DISCOVER), p.BROADCAST), queue.Queue()
        with self._lock:
            self._waiters[key] = q
        found: Dict[int, DeviceInfo] = {}
        try:
            self.post(Cmd.DISCOVER, p.BROADCAST)
            deadline = time.monotonic() + window
            while (left := deadline - time.monotonic()) > 0:
                try:
                    node, data = q.get(timeout=left)
                except queue.Empty:
                    break
                found[node] = DeviceInfo.unpack(node, data)
        finally:
            with self._lock:
                self._waiters.pop(key, None)
        return [found[n] for n in sorted(found)]

    def actuator(self, node: int) -> "Actuator":
        return Actuator(self, node)


class Actuator:
    def __init__(self, bus: Bus, node: int):
        self.bus, self.node = bus, node

    def _req(self, cmd: Cmd, payload: bytes = b"", timeout: Optional[float] = None, accept=None) -> bytes:
        return self.bus.request(cmd, self.node, payload, timeout, accept)

    def info(self) -> DeviceInfo:
        return DeviceInfo.unpack(self.node, self._req(Cmd.DISCOVER))

    # configuration
    def _param(self, cmd: Cmd, param: Param, payload: bytes) -> float:
        same_id = lambda d: p.PARAM_ID.unpack_from(d)[0] == param  # noqa: E731
        return p.PARAM.unpack_from(self._req(cmd, payload, accept=same_id))[1]

    def get_param(self, param: Param) -> float:
        return self._param(Cmd.GET_PARAM, param, p.PARAM_ID.pack(param))

    def set_param(self, param: Param, value: float) -> float:
        return self._param(Cmd.SET_PARAM, param, p.PARAM.pack(param, value))

    def params(self) -> Dict[str, float]:
        return {prm.name: self.get_param(prm) for prm in Param}

    # commanding
    def enable(self, on: bool = True) -> bool:
        return bool(self._req(Cmd.ENABLE, bytes([int(on)]))[0])

    def disable(self) -> bool:
        return self.enable(False)

    def command(self, mode: Mode, setpoint: float = 0.0) -> State:
        return State.unpack(self._req(Cmd.COMMAND, p.COMMAND.pack(mode, setpoint)))

    def set_position(self, rad: float) -> State:
        return self.command(Mode.POSITION, rad)

    def set_velocity(self, rad_s: float) -> State:
        return self.command(Mode.VELOCITY, rad_s)

    def set_torque(self, nm: float) -> State:
        return self.command(Mode.TORQUE, nm)

    # monitoring
    def state(self) -> State:
        return State.unpack(self._req(Cmd.STATE))

    def clear_faults(self) -> None:
        self._req(Cmd.CLEAR_FAULTS)

    def update_firmware(self, image: bytes, progress: Optional[Callable[[float], None]] = None) -> str:
        """Flash `image` (first 3 bytes = version). Returns the firmware version reported afterwards."""
        def fw(op: FwOp, payload: bytes) -> None:
            self._req(Cmd.FIRMWARE, payload, timeout=1.0, accept=lambda d: d[0] == op)

        self.disable()
        fw(FwOp.BEGIN, p.FW_BEGIN.pack(FwOp.BEGIN, len(image), zlib.crc32(image)))
        for offset in range(0, len(image), p.FW_CHUNK):
            chunk = image[offset:offset + p.FW_CHUNK]
            fw(FwOp.DATA, p.FW_DATA.pack(FwOp.DATA, offset, len(chunk)) + chunk)
            if progress:
                progress(min(offset + p.FW_CHUNK, len(image)) / len(image))
        fw(FwOp.END, bytes([FwOp.END]))
        return self.info().firmware
