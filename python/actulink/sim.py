"""Simulated devices that speak the real wire protocols. Used by tests, CI, demos and the console."""
from __future__ import annotations

import struct
import time
import zlib

from . import modbus
from . import protocol as p
from .protocol import Cmd, DeviceError, ErrorCode, Fault, Frame, FwOp, Mode, Param, State

DT = 0.001          # physics step [s]
INERTIA = 0.01      # [kg m^2]
DAMPING = 0.05      # [Nm s/rad]
AMBIENT = 25.0      # [degC]
MAX_TEMP = 80.0


def _clamp(x: float, limit: float) -> float:
    return max(-limit, min(limit, x))


class SimActuator:
    """Actuator with a cascaded position/velocity controller, rigid-body dynamics and a thermal model."""

    def __init__(self, node: int, serial: str, firmware=(1, 0, 0), model: int = 1, clock=time.monotonic):
        self.node, self.serial, self.firmware, self.model = node, serial, tuple(firmware), model
        self.params = {Param.POS_KP: 20.0, Param.VEL_KP: 0.5, Param.VEL_KI: 5.0,
                       Param.TORQUE_LIMIT: 30.0, Param.VEL_LIMIT: 20.0}
        self.pos = self.vel = self.torque = self.setpoint = self._integ = 0.0
        self.temp = AMBIENT
        self.faults = Fault.NONE
        self.mode = Mode.IDLE
        self.enabled = False
        self._clock = clock
        self._last = clock()
        self._fw = None

    # --- physics -------------------------------------------------------------------------
    def _advance(self) -> None:
        steps = int((self._clock() - self._last) / DT)
        if steps > 2000:  # don't simulate long idle gaps step by step
            self._last, steps = self._clock(), 2000
        else:
            self._last += steps * DT
        for _ in range(steps):
            self._step(DT)

    def _step(self, dt: float) -> None:
        pr, tau = self.params, 0.0
        if self.enabled and self.mode != Mode.IDLE:
            if self.mode == Mode.TORQUE:
                tau = self.setpoint
            else:
                vref = self.setpoint if self.mode == Mode.VELOCITY else pr[Param.POS_KP] * (self.setpoint - self.pos)
                err = _clamp(vref, pr[Param.VEL_LIMIT]) - self.vel
                windup = pr[Param.TORQUE_LIMIT] / max(pr[Param.VEL_KI], 1e-6)
                self._integ = _clamp(self._integ + err * dt, windup)
                tau = pr[Param.VEL_KP] * err + pr[Param.VEL_KI] * self._integ
            tau = _clamp(tau, pr[Param.TORQUE_LIMIT])
        self.torque = tau
        self.vel += (tau - DAMPING * self.vel) / INERTIA * dt
        self.pos += self.vel * dt
        self.temp += (0.02 * tau * tau - (self.temp - AMBIENT) / 60.0) * dt
        if self.temp > MAX_TEMP:
            self.faults |= Fault.OVER_TEMP
            self.enabled, self.mode = False, Mode.IDLE

    def _state(self) -> bytes:
        return State(self.pos, self.vel, self.torque, self.temp, int(self.faults), int(self.mode), self.enabled).pack()

    # --- protocol ------------------------------------------------------------------------
    def handle(self, frame: Frame):
        cmd, node, reply = p.parse_id(frame.arb_id)
        if reply or not (node == self.node or (node == p.BROADCAST and cmd == Cmd.DISCOVER)):
            return []
        self._advance()
        try:
            data = self._dispatch(cmd, frame.data)
        except DeviceError as e:
            data = bytes([p.ERR_MARKER, e.code])
        except (struct.error, ValueError, IndexError):
            data = bytes([p.ERR_MARKER, ErrorCode.BAD_REQUEST])
        return [Frame(p.make_id(cmd, self.node, reply=True), data)]

    def _dispatch(self, cmd: Cmd, d: bytes) -> bytes:
        if cmd == Cmd.DISCOVER:
            return p.pack_info(self.serial, self.firmware, self.model)
        if cmd in (Cmd.GET_PARAM, Cmd.SET_PARAM):
            pid, value = p.PARAM.unpack_from(d) if cmd == Cmd.SET_PARAM else (p.PARAM_ID.unpack_from(d)[0], 0.0)
            if pid not in self.params or value < 0:
                raise DeviceError(ErrorCode.BAD_PARAM)
            if cmd == Cmd.SET_PARAM:
                self.params[Param(pid)] = value
            return p.PARAM.pack(pid, self.params[Param(pid)])
        if cmd == Cmd.ENABLE:
            if d[0] and self.faults:
                raise DeviceError(ErrorCode.FAULTED)
            self.enabled, self._integ = bool(d[0]), 0.0
            if not self.enabled:
                self.mode = Mode.IDLE
            return bytes([int(self.enabled)])
        if cmd == Cmd.COMMAND:
            mode, setpoint = p.COMMAND.unpack_from(d)
            if self.faults:
                raise DeviceError(ErrorCode.FAULTED)
            self.mode, self.setpoint = Mode(mode), setpoint
            return self._state()
        if cmd == Cmd.STATE:
            return self._state()
        if cmd == Cmd.CLEAR_FAULTS:
            self.faults = Fault.NONE
            return b""
        if cmd == Cmd.FIRMWARE:
            return self._firmware(d)
        raise DeviceError(ErrorCode.BAD_REQUEST)

    def _firmware(self, d: bytes) -> bytes:
        op = FwOp(d[0])
        if op == FwOp.BEGIN:
            if self.enabled:
                raise DeviceError(ErrorCode.BAD_REQUEST)
            _, size, crc = p.FW_BEGIN.unpack_from(d)
            self._fw = (bytearray(size), crc)
        elif self._fw is None:
            raise DeviceError(ErrorCode.BAD_REQUEST)
        elif op == FwOp.DATA:
            _, offset, length = p.FW_DATA.unpack_from(d)
            buf = self._fw[0]
            if offset + length > len(buf):
                raise DeviceError(ErrorCode.BAD_REQUEST)
            buf[offset:offset + length] = d[p.FW_DATA.size:p.FW_DATA.size + length]
        else:
            buf, crc = self._fw
            self._fw = None
            if zlib.crc32(bytes(buf)) != crc or len(buf) < 3:
                raise DeviceError(ErrorCode.FW_CRC)
            self.firmware = tuple(buf[:3])  # image header carries the version
        return p.FW_STATUS.pack(op, 1)


class SimModbusPort:
    """A loopback 'serial port' with a Modbus RTU slave behind it (e.g. a dyno torque transducer)."""

    def __init__(self, unit: int = 1, registers=None):
        self.unit, self.registers, self._out = unit, dict(registers or {}), b""

    def reset_input_buffer(self) -> None:
        self._out = b""

    def write(self, data: bytes) -> None:
        if len(data) < 4 or modbus.crc16(data[:-2]) != struct.unpack("<H", data[-2:])[0] or data[0] != self.unit:
            return  # a real slave stays silent
        fc = data[1]
        addr, count = struct.unpack(">HH", data[2:6])
        if fc == 3:
            values = [self.registers.get(addr + i, 0) for i in range(count)]
            pdu = struct.pack(">BB", 3, 2 * count) + struct.pack(f">{count}H", *values)
        elif fc == 16:
            for i, v in enumerate(struct.unpack(f">{count}H", data[7:7 + 2 * count])):
                self.registers[addr + i] = v
            pdu = data[1:6]
        else:
            pdu = bytes([fc | 0x80, 1])  # illegal function
        self._out = modbus.frame(self.unit, pdu)

    def read(self, n: int) -> bytes:
        out, self._out = self._out[:n], self._out[n:]
        return out
