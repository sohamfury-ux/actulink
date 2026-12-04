"""Automated test station: runs end-of-line (EOL) or dyno tests on every actuator on the bus,
logs telemetry to CSV and uploads results per serial number to the test data service.

  python tools/test_station.py --iface sim --suite eol --service http://localhost:8000
  python tools/test_station.py --iface can0 --suite dyno --torque-sensor /dev/ttyUSB0
"""
import argparse
import csv
import json
import statistics
import sys
import time
import urllib.request
from pathlib import Path

from actulink import Actuator, Bus, Mode, Param
from actulink.modbus import ModbusRTU
from actulink.tuning import step_response

EOL_LIMITS = {  # metric: (min, max)
    "param_roundtrip": (1, 1), "settling_time": (0, 0.6), "overshoot_pct": (0, 15),
    "steady_state_error": (0, 0.02), "velocity_error": (0, 0.2), "temperature": (0, 60), "faults": (0, 0),
}
DYNO_LIMITS = {"damping": (0.02, 0.1), "max_speed": (15, 30), "peak_temperature": (0, 60), "faults": (0, 0)}


def hold(act: Actuator, seconds: float, rate_hz: float = 100):
    """Poll state for `seconds` (each reply is also captured by the CSV recorder)."""
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        out.append(act.state())
        time.sleep(1 / rate_hz)
    return out


def run_eol(act: Actuator, _sensor=None):
    m = {}
    act.clear_faults()
    m["param_roundtrip"] = float(act.set_param(Param.VEL_LIMIT, 20.0) == act.get_param(Param.VEL_LIMIT) == 20.0)
    _, _, step = step_response(act, amplitude=0.5, duration=1.0)
    m.update(step)
    act.set_velocity(5.0)
    hold(act, 0.5)
    m["velocity_error"] = abs(statistics.mean(s.velocity for s in hold(act, 0.2)) - 5.0)
    act.set_velocity(0.0)
    hold(act, 0.3)
    s = act.state()
    m["temperature"], m["faults"] = s.temperature, float(s.faults)
    act.disable()
    return m, EOL_LIMITS


def run_dyno(act: Actuator, sensor=None):
    """Torque sweep: steady-state speed per torque step -> viscous damping estimate."""
    act.clear_faults()
    act.enable()
    points = []
    for tau in (0.2, 0.4, 0.6, 0.8, 1.0):
        act.command(Mode.TORQUE, tau)
        s = hold(act, 1.0)[-1]
        measured = sensor.read_float(1, 0) if sensor else s.torque  # external transducer if fitted
        points.append((measured, s.velocity, s.temperature))
    act.command(Mode.TORQUE, 0.0)
    act.disable()
    m = {
        "damping": statistics.mean(t / v for t, v, _ in points if v),
        "max_speed": max(v for _, v, _ in points),
        "peak_temperature": max(temp for *_, temp in points),
        "faults": float(act.state().faults),
    }
    return m, DYNO_LIMITS


def upload(service: str, payload: dict) -> None:
    req = urllib.request.Request(f"{service.rstrip('/')}/results", data=json.dumps(payload).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=5) as r:
        r.read()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default="sim", help="'sim', 'can0', 'pcan:PCAN_USBBUS1', ...")
    ap.add_argument("--suite", choices=["eol", "dyno"], default="eol")
    ap.add_argument("--service", help="test data service URL, e.g. http://localhost:8000")
    ap.add_argument("--station", default="station-1")
    ap.add_argument("--torque-sensor", help="serial port of a Modbus RTU torque transducer (dyno)")
    ap.add_argument("--out", default="logs", help="directory for telemetry CSV logs")
    ap.add_argument("--timeout", type=float, default=0.25, help="reply timeout [s]")
    args = ap.parse_args(argv)

    sensor = ModbusRTU(args.torque_sensor) if args.torque_sensor else None
    suite = run_eol if args.suite == "eol" else run_dyno
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    all_passed = True

    with Bus(args.iface, timeout=args.timeout) as bus:
        devices = bus.discover()
        if not devices:
            print("no actuators found", file=sys.stderr)
            return 2
        for dev in devices:
            samples, t0 = [], time.monotonic()

            def record(node, s, _dev=dev, _samples=samples, _t0=t0):
                if node == _dev.node:
                    _samples.append({"t": round(time.monotonic() - _t0, 4), "position": s.position,
                                    "velocity": s.velocity, "torque": s.torque, "temperature": s.temperature})

            unsubscribe = bus.subscribe(record)
            try:
                metrics, limits = suite(Actuator(bus, dev.node), sensor)
            finally:
                unsubscribe()
            failed = [k for k, (lo, hi) in limits.items() if not lo <= metrics[k] <= hi]
            passed = not failed
            all_passed &= passed

            log_path = out_dir / f"{dev.serial}_{args.suite}_{time.strftime('%Y%m%d-%H%M%S')}.csv"
            with log_path.open("w", newline="") as f:
                writer = csv.DictWriter(f, ["t", "position", "velocity", "torque", "temperature"])
                writer.writeheader()
                writer.writerows(samples)

            print(f"{dev.serial} (node {dev.node}, fw {dev.firmware}): {'PASS' if passed else 'FAIL ' + str(failed)}")
            for k, v in metrics.items():
                print(f"    {k:<20} {v:10.4f}   limits {limits.get(k, '')}")
            if args.service:
                step = max(1, len(samples) // 500)
                upload(args.service, {"serial": dev.serial, "kind": args.suite, "passed": passed,
                                      "station": args.station, "model": str(dev.model), "firmware": dev.firmware,
                                      "metrics": metrics, "samples": samples[::step]})
    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
