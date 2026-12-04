"""Actulink CAN-FD wire protocol, shared by the Python SDK, the C++ SDK and device firmware.

Arbitration ID (11-bit): [reply:1][cmd:3][node:7]. Payloads are little-endian and may be
zero-padded to a valid CAN-FD length. An error reply is exactly 2 bytes: 0xFF, ErrorCode.
"""
from __future__ import annotations

import struct
from dataclasses import astuple, dataclass
from enum import IntEnum, IntFlag

BROADCAST = 0x7F
ERR_MARKER = 0xFF
FW_CHUNK = 56  # firmware bytes per frame: 6-byte header + 56 = 62 <= 64


class Cmd(IntEnum):
    DISCOVER = 0
    GET_PARAM = 1
    SET_PARAM = 2
    ENABLE = 3
    COMMAND = 4
    FIRMWARE = 5
    CLEAR_FAULTS = 6
    STATE = 7


class Mode(IntEnum):
    IDLE = 0
    POSITION = 1
    VELOCITY = 2
    TORQUE = 3


class Param(IntEnum):
    POS_KP = 1
    VEL_KP = 2
    VEL_KI = 3
    TORQUE_LIMIT = 4
    VEL_LIMIT = 5


class Fault(IntFlag):
    NONE = 0
    OVER_TEMP = 1
    OVER_CURRENT = 2
    ENCODER = 4
    COMM_TIMEOUT = 8


class ErrorCode(IntEnum):
    BAD_PARAM = 1
    BAD_REQUEST = 2
    FAULTED = 3
    FW_CRC = 4


class FwOp(IntEnum):
    BEGIN = 0
    DATA = 1
    END = 2


INFO = struct.Struct("<16s3BH")      # serial, fw major/minor/patch, model
STATE = struct.Struct("<4fHBB")      # pos, vel, torque, temp, faults, mode, enabled
PARAM_ID = struct.Struct("<H")
PARAM = struct.Struct("<Hf")
COMMAND = struct.Struct("<Bf")       # mode, setpoint
FW_BEGIN = struct.Struct("<BII")     # op, size, crc32
FW_DATA = struct.Struct("<BIB")      # op, offset, length (+ data)
FW_STATUS = struct.Struct("<BB")     # op, ok


class DeviceError(Exception):
    def __init__(self, code: int):
        self.code = code
        try:
            name = ErrorCode(code).name
        except ValueError:
            name = f"code {code}"
        super().__init__(f"device error: {name}")


def make_id(cmd: int, node: int, reply: bool = False) -> int:
    return (int(reply) << 10) | (int(cmd) << 7) | (node & 0x7F)


def parse_id(arb_id: int):
    return Cmd((arb_id >> 7) & 0x7), arb_id & 0x7F, bool((arb_id >> 10) & 1)


def is_error(data: bytes) -> bool:
    return len(data) == 2 and data[0] == ERR_MARKER


@dataclass(frozen=True)
class Frame:
    arb_id: int
    data: bytes = b""


@dataclass
class DeviceInfo:
    node: int
    serial: str
    firmware: str
    model: int

    @classmethod
    def unpack(cls, node: int, data: bytes) -> "DeviceInfo":
        serial, major, minor, patch, model = INFO.unpack_from(data)
        return cls(node, serial.rstrip(b"\0").decode(), f"{major}.{minor}.{patch}", model)


def pack_info(serial: str, firmware, model: int) -> bytes:
    return INFO.pack(serial.encode(), *firmware, model)


@dataclass
class State:
    position: float
    velocity: float
    torque: float
    temperature: float
    faults: int
    mode: int
    enabled: bool

    @classmethod
    def unpack(cls, data: bytes) -> "State":
        *values, enabled = STATE.unpack_from(data)
        return cls(*values, bool(enabled))

    def pack(self) -> bytes:
        return STATE.pack(*astuple(self))
