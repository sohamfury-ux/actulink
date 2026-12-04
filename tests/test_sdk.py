import os
import threading
import time

import pytest

from actulink import Actuator, Bus, DeviceError, Fault, Mode, Param, SimActuator, SimTransport
from actulink import protocol as p
from actulink.tuning import analyze


@pytest.fixture
def sims():
    return [SimActuator(1, "SN-0001"), SimActuator(2, "SN-0002")]


@pytest.fixture
def bus(sims):
    with Bus(SimTransport(sims), timeout=1.0) as b:  # generous: a busy desktop can stall threads for >100 ms
        yield b


def test_id_roundtrip():
    for cmd in p.Cmd:
        assert p.parse_id(p.make_id(cmd, 42, reply=True)) == (cmd, 42, True)


def test_state_unpack_tolerates_canfd_padding():
    s = p.State(1.0, 2.0, 3.0, 40.0, 1, 2, True)
    assert p.State.unpack(s.pack() + b"\0" * 4) == s


def test_discover(bus):
    found = [(d.node, d.serial, d.firmware) for d in bus.discover()]
    assert found == [(1, "SN-0001", "1.0.0"), (2, "SN-0002", "1.0.0")]


def test_param_roundtrip(bus):
    a = Actuator(bus, 1)
    assert a.set_param(Param.VEL_LIMIT, 12.5) == 12.5
    assert a.get_param(Param.VEL_LIMIT) == 12.5
    assert set(a.params()) == set(Param.__members__)


def test_device_errors(bus, sims):
    a = Actuator(bus, 1)
    with pytest.raises(DeviceError):
        a.get_param(99)
    sims[0].faults = Fault.OVER_TEMP
    with pytest.raises(DeviceError):
        a.enable()
    a.clear_faults()
    assert a.enable()


def test_timeout_for_missing_node(bus):
    with pytest.raises(TimeoutError):
        Actuator(bus, 9).state()
    assert bus.stats["timeouts"] == 1


def test_position_and_velocity_control(bus):
    a = Actuator(bus, 1)
    a.enable()
    a.set_position(1.0)
    time.sleep(0.6)
    assert a.state().position == pytest.approx(1.0, abs=0.02)
    a.set_velocity(5.0)
    time.sleep(0.5)
    assert a.state().velocity == pytest.approx(5.0, abs=0.2)
    assert a.state().mode == Mode.VELOCITY


def test_telemetry_subscription(bus):
    seen = []
    unsubscribe = bus.subscribe(lambda node, s: seen.append(node))
    Actuator(bus, 2).state()
    unsubscribe()
    Actuator(bus, 2).state()
    assert seen == [2]


def test_concurrent_requests(bus):
    errors = []

    def worker(node):
        try:
            for _ in range(50):
                Actuator(bus, node).state()
        except Exception as e:  # pragma: no cover
            errors.append(e)

    threads = [threading.Thread(target=worker, args=(1 + i % 2,)) for i in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert not errors


def test_firmware_update(bus):
    image = bytes([2, 1, 0]) + os.urandom(1000)
    progress = []
    assert Actuator(bus, 1).update_firmware(image, progress.append) == "2.1.0"
    assert progress[-1] == 1.0
    assert Actuator(bus, 2).info().firmware == "1.0.0"


def test_step_metrics():
    trace = [(i * 0.01, min(1.1, i * 0.1)) for i in range(12)] + [(0.12 + i * 0.01, 1.0) for i in range(20)]
    m = analyze(trace, 0.0, 1.0)
    assert m["overshoot_pct"] == pytest.approx(10.0)
    assert m["rise_time"] == pytest.approx(0.08)
    assert m["steady_state_error"] == pytest.approx(0.0)
