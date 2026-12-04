"""Frame transports: simulated bus, or any CAN-FD adapter supported by python-can (SocketCAN, PCAN, ...)."""
from __future__ import annotations

import queue
import threading
from abc import ABC, abstractmethod
from typing import Iterable, Optional

from .protocol import Frame


class Transport(ABC):
    @abstractmethod
    def send(self, frame: Frame) -> None: ...

    @abstractmethod
    def recv(self, timeout: float) -> Optional[Frame]: ...

    def close(self) -> None:  # noqa: B027 - optional hook, most transports need no cleanup
        pass


class SimTransport(Transport):
    """In-process bus connecting the host to simulated actuators."""

    def __init__(self, devices: Iterable):
        self.devices = list(devices)
        self._rx: "queue.Queue[Frame]" = queue.Queue()
        self._lock = threading.Lock()

    def send(self, frame: Frame) -> None:
        with self._lock:
            for dev in self.devices:
                for reply in dev.handle(frame):
                    self._rx.put(reply)

    def recv(self, timeout: float) -> Optional[Frame]:
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return None


class CanTransport(Transport):
    """CAN-FD through python-can, e.g. CanTransport('can0') or CanTransport('PCAN_USBBUS1', 'pcan')."""

    def __init__(self, channel: str, interface: str = "socketcan", **kwargs):
        import can  # optional dependency: pip install actulink[can]

        self._can = can
        self._bus = can.Bus(channel=channel, interface=interface, fd=True, **kwargs)

    def send(self, frame: Frame) -> None:
        self._bus.send(self._can.Message(arbitration_id=frame.arb_id, data=frame.data,
                                         is_extended_id=False, is_fd=True, bitrate_switch=True))

    def recv(self, timeout: float) -> Optional[Frame]:
        msg = self._bus.recv(timeout)
        return Frame(msg.arbitration_id, bytes(msg.data)) if msg is not None and not msg.is_error_frame else None

    def close(self) -> None:
        self._bus.shutdown()


def open_transport(spec: str = "sim") -> Transport:
    """Open a transport from a spec string.

    'sim' / 'sim:N' -> N simulated actuators; 'can0' -> SocketCAN; 'pcan:PCAN_USBBUS1' -> other python-can backends.
    """
    if spec.startswith("sim"):
        from .sim import SimActuator

        count = int(spec.split(":")[1]) if ":" in spec else 3
        return SimTransport(SimActuator(i + 1, f"SIM-{i + 1:04d}") for i in range(count))
    interface, _, channel = spec.rpartition(":")
    return CanTransport(channel, interface or "socketcan")
