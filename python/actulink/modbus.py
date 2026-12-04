"""Modbus RTU master over UART / RS-485 (dyno torque transducers, power analysers, legacy drives)."""
from __future__ import annotations

import struct
import threading
from typing import List


class ModbusError(Exception):
    pass


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def frame(unit: int, pdu: bytes) -> bytes:
    body = bytes([unit]) + pdu
    return body + struct.pack("<H", crc16(body))


class ModbusRTU:
    def __init__(self, port, baudrate: int = 115200, timeout: float = 0.2):
        if isinstance(port, str):
            import serial  # optional dependency: pip install actulink[serial]

            port = serial.Serial(port, baudrate, timeout=timeout)
        self._port = port
        self._lock = threading.Lock()

    def _transact(self, unit: int, pdu: bytes, resp_len: int) -> bytes:
        with self._lock:
            self._port.reset_input_buffer()
            self._port.write(frame(unit, pdu))
            head = self._port.read(2)
            if len(head) < 2:
                raise ModbusError(f"unit {unit}: timeout")
            if head[1] & 0x80:
                code = self._port.read(3)[:1]
                raise ModbusError(f"unit {unit}: exception {code[0] if code else '?'}")
            raw = head + self._port.read(resp_len + 2)
        if len(raw) != resp_len + 4 or crc16(raw[:-2]) != struct.unpack("<H", raw[-2:])[0]:
            raise ModbusError(f"unit {unit}: bad length or CRC")
        if raw[0] != unit or raw[1] != pdu[0]:
            raise ModbusError(f"unit {unit}: unexpected response")
        return raw[2:-2]

    def read_holding(self, unit: int, addr: int, count: int) -> List[int]:
        data = self._transact(unit, struct.pack(">BHH", 3, addr, count), 1 + 2 * count)
        return list(struct.unpack(f">{count}H", data[1:]))

    def write_registers(self, unit: int, addr: int, values: List[int]) -> None:
        n = len(values)
        self._transact(unit, struct.pack(">BHHB", 16, addr, n, 2 * n) + struct.pack(f">{n}H", *values), 4)

    def read_float(self, unit: int, addr: int) -> float:
        return struct.unpack(">f", struct.pack(">2H", *self.read_holding(unit, addr, 2)))[0]

    def write_float(self, unit: int, addr: int, value: float) -> None:
        self.write_registers(unit, addr, list(struct.unpack(">2H", struct.pack(">f", value))))
