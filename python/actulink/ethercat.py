"""EtherCAT master for actuators (needs `pip install actulink[ethercat]`, a NIC and root/raw-socket rights).

Process data per slave:  RxPDO (outputs) = mode u8, setpoint f32   (protocol.COMMAND)
                         TxPDO (inputs)  = protocol.STATE layout
Parameters are SDOs at index 0x2000 + Param, subindex 0, float32.
"""
from __future__ import annotations

import struct
import threading
import time
from typing import List

from .protocol import COMMAND, DeviceInfo, Mode, Param, State


class EtherCATBus:
    def __init__(self, ifname: str, cycle_s: float = 0.001):
        import pysoem

        self._ec = pysoem
        self.master = pysoem.Master()
        self.master.open(ifname)
        if self.master.config_init() <= 0:
            raise RuntimeError(f"no EtherCAT slaves found on {ifname}")
        self.master.config_map()
        self._set_state(pysoem.SAFEOP_STATE)
        for slave in self.master.slaves:
            slave.output = COMMAND.pack(Mode.IDLE, 0.0)
        self.master.send_processdata()
        self.master.receive_processdata(2000)
        self._set_state(pysoem.OP_STATE)
        self._lock = threading.Lock()
        self._cycle, self._running = cycle_s, True
        self._thread = threading.Thread(target=self._loop, name="ethercat-pdo", daemon=True)
        self._thread.start()

    def _set_state(self, state: int) -> None:
        self.master.state = state
        self.master.write_state()
        if self.master.state_check(state, 50_000) != state:
            raise RuntimeError(f"EtherCAT slaves did not reach state {state}")

    def _loop(self) -> None:
        while self._running:
            with self._lock:
                self.master.send_processdata()
                self.master.receive_processdata(1000)
            time.sleep(self._cycle)

    def discover(self) -> List[DeviceInfo]:
        out = []
        for i, s in enumerate(self.master.slaves):
            serial = struct.unpack("<I", s.sdo_read(0x1018, 4))[0]
            fw = s.sdo_read(0x100A, 0).decode(errors="ignore").strip("\0")
            out.append(DeviceInfo(i, str(serial), fw, s.id))
        return out

    def get_param(self, slave: int, param: Param) -> float:
        return struct.unpack("<f", self.master.slaves[slave].sdo_read(0x2000 + int(param), 0))[0]

    def set_param(self, slave: int, param: Param, value: float) -> None:
        self.master.slaves[slave].sdo_write(0x2000 + int(param), 0, struct.pack("<f", value))

    def command(self, slave: int, mode: Mode, setpoint: float) -> None:
        with self._lock:
            self.master.slaves[slave].output = COMMAND.pack(mode, setpoint)

    def state(self, slave: int) -> State:
        with self._lock:
            return State.unpack(bytes(self.master.slaves[slave].input))

    def close(self) -> None:
        self._running = False
        self._thread.join(timeout=1.0)
        self._set_state(self._ec.INIT_STATE)
        self.master.close()
