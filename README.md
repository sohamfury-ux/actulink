# Actulink: plug-and-play software for robotic actuators

[![CI](https://github.com/sohamfury-ux/actulink/actions/workflows/ci.yml/badge.svg)](https://github.com/sohamfury-ux/actulink/actions/workflows/ci.yml)

Actulink is the host-side software stack for smart actuators (frameless motor, gear reducer, encoders and drive in one module).
It includes:

- **C++ and Python SDKs** to discover, configure, command and monitor actuators over **CAN-FD**, **EtherCAT** and **Modbus RTU (RS-485/UART)**
- a **ROS 2 `ros2_control` hardware interface**, so a robot can use the actuators out of the box
- a **web console** for setup, live plotting, gain tuning, firmware updates and diagnostics
- **REST and gRPC services** with a data pipeline that stores dyno and end-of-line results per serial number
- an **automated test station** that logs telemetry and uploads results
- **unit tests, hardware-in-the-loop tests, CI and Docker**

Every component also runs against a **physics-based actuator simulator** that speaks the real wire protocol.
The whole stack can therefore be tested and demoed without hardware.

```
                 ┌──────────── web console (FastAPI + WebSocket + Chart.js) ─────────────┐
                 │                                                                       │
 ROS 2 app ─ ros2_control ─ C++ SDK ─┐                       Python SDK ─ test station ──┼─► REST / gRPC test-data service ─► SQLite ─► CSV export (AI team)
                                     ├─ CAN-FD (SocketCAN) ─┤
                                     └─ simulator           ├─ EtherCAT (pysoem)
                                                            └─ Modbus RTU (dyno torque sensor)
```

## Repository layout

| Path | What it is |
|---|---|
| [python/actulink/](python/actulink/) | Python SDK: `client.py` (Bus/Actuator, multithreaded RX), `protocol.py`, `transport.py` (sim, SocketCAN/PCAN via python-can), `ethercat.py`, `modbus.py`, `sim.py`, `tuning.py` |
| [cpp/](cpp/) | C++17 SDK (`Bus`, `Actuator`, SocketCAN CAN-FD transport, simulator), demo, tests; CMake package |
| [ros2/actulink_hardware/](ros2/actulink_hardware/) | `ros2_control` SystemInterface plugin, URDF, controllers, launch file |
| [tools/console/](tools/console/) | Web tool: discovery, enable/command, live plot, gain tuning with step-response metrics, firmware update, diagnostics |
| [tools/test_station.py](tools/test_station.py) | Automated EOL / dyno test station: limits, CSV telemetry logs, result upload |
| [services/testdata/](services/testdata/) | REST (FastAPI) and gRPC services, SQLite store of results per serial number, CSV export |
| [tests/](tests/) | Unit tests (simulator) and HIL tests (`pytest -m hil` on a real bus) |
| [docs/PROTOCOL.md](docs/PROTOCOL.md) | CAN-FD / EtherCAT / Modbus protocol specification |
| [.github/workflows/ci.yml](.github/workflows/ci.yml) | CI: Python lint+tests (3.10 & 3.12), C++ build+ctest, ROS 2 Humble colcon build, Docker build |

## Quick start (no hardware needed)

```bash
pip install -e "./python[tools,dev]"
pytest -q                                              # unit tests (HIL tests skip without hardware)

uvicorn tools.console.app:app --port 8080              # web console → http://localhost:8080
uvicorn services.testdata.api:app --port 8000          # REST test-data service → http://localhost:8000/docs
python -m services.testdata.grpc_server                # gRPC service on :50051
python tools/test_station.py --suite eol --service http://localhost:8000
python tools/test_station.py --suite dyno --service http://localhost:8000
curl localhost:8000/units/SIM-0001                     # full history of one actuator
curl localhost:8000/export.csv                         # flat dataset for analysis / ML
```

Or run everything at once with `docker compose up`.

## Python SDK

```python
from actulink import Bus, Actuator, Mode, Param

with Bus("can0") as bus:                     # "sim", "can0", "pcan:PCAN_USBBUS1", ...
    for dev in bus.discover():
        print(dev.node, dev.serial, dev.firmware)

    act = Actuator(bus, node=1)
    act.set_param(Param.POS_KP, 25.0)        # configure
    act.enable()
    act.set_position(1.57)                   # command (position / velocity / torque)
    print(act.state())                       # monitor: position, velocity, torque, temperature, faults
    bus.subscribe(lambda node, s: print(node, s.position))   # telemetry callback (RX thread)
    act.update_firmware(open("fw.bin", "rb").read(), progress=print)
```

The Modbus RTU and EtherCAT APIs work the same way:

```python
from actulink.modbus import ModbusRTU
torque_nm = ModbusRTU("/dev/ttyUSB0").read_float(unit=1, addr=0)

from actulink.ethercat import EtherCATBus
ec = EtherCATBus("eth0"); ec.command(0, Mode.VELOCITY, 2.0); print(ec.state(0))
```

## C++ SDK

```bash
cmake -S cpp -B build && cmake --build build && ctest --test-dir build
./build/actulink_demo sim        # or: ./build/actulink_demo can0
```

```cpp
actulink::Bus bus(actulink::open_transport("can0"));
actulink::Actuator a(bus, 1);
a.enable();
a.command(actulink::Mode::Position, 1.0f);
bus.on_state([](uint8_t node, const actulink::State& s) { /* RX thread */ });
```

## ROS 2 (`ros2_control`)

```bash
# in a colcon workspace: src/actulink (= cpp/) and src/actulink_hardware
colcon build && source install/setup.bash
ros2 launch actulink_hardware demo.launch.py interface:=sim      # or interface:=can0
ros2 topic pub /forward_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [1.0, -0.5]}"
```

Each joint declares `node_id` in the URDF and exports position, velocity and effort interfaces.
The plugin switches the actuator's control mode when controllers change.
`write()` does not block, and replies are read by the SDK's RX thread.
The plugin returns `ERROR` from `read()` on any device fault, so `ros2_control` deactivates safely.

## Hardware

```bash
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
ACTULINK_IFACE=can0 pytest -m hil                                 # hardware-in-the-loop tests
python tools/test_station.py --iface can0 --suite dyno --torque-sensor /dev/ttyUSB0
```

## Design notes

- **One protocol, many front-ends.** The Python SDK, the C++ SDK, the simulator and the docs share one spec ([docs/PROTOCOL.md](docs/PROTOCOL.md)).
- **Threading.** One RX thread per bus routes replies to waiting requests by `(cmd, node)`.
  Requests to different actuators run concurrently. Telemetry reaches subscribers without polling.
- **Testability.** The simulator models cascaded PI control, inertia and damping, heating and over-temperature faults, and firmware CRC checks.
  Unit tests, the console demo, the test station and the ROS 2 mock hardware all use it.
- **Traceability.** Every test result is stored per serial number with its metrics and downsampled telemetry.
  `/export.csv` gives firmware and AI teams a dataset that is ready to use.

## License

MIT, see [LICENSE](LICENSE).
