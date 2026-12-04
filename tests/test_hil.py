"""Hardware-in-the-loop tests. Run on a bench with real actuators:

    ACTULINK_IFACE=can0 pytest -m hil
"""
import os
import time

import pytest

from actulink import Actuator, Bus

IFACE = os.environ.get("ACTULINK_IFACE")
pytestmark = [pytest.mark.hil, pytest.mark.skipif(not IFACE or IFACE.startswith("sim"), reason="no hardware bus")]


@pytest.fixture(scope="module")
def bus():
    with Bus(IFACE, timeout=0.05) as b:
        yield b


def test_every_actuator_answers_and_holds_position(bus):
    devices = bus.discover(window=0.5)
    assert devices, "no actuators on the bus"
    for d in devices:
        a = Actuator(bus, d.node)
        a.clear_faults()
        start = a.state().position
        a.enable()
        a.set_position(start + 0.2)
        time.sleep(1.0)
        assert abs(a.state().position - (start + 0.2)) < 0.02
        a.set_position(start)
        time.sleep(1.0)
        a.disable()
        assert a.state().faults == 0


def test_round_trip_latency(bus):
    node = bus.discover(window=0.5)[0].node
    a = Actuator(bus, node)
    t0 = time.perf_counter()
    for _ in range(200):
        a.state()
    assert (time.perf_counter() - t0) / 200 < 0.002  # < 2 ms per request/reply on CAN-FD
