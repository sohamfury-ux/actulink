import pytest

from actulink import SimModbusPort
from actulink.modbus import ModbusError, ModbusRTU, crc16


def test_crc16_reference_vector():
    # Read holding register 0 from unit 1: 01 03 00 00 00 01 84 0A
    assert crc16(bytes.fromhex("010300000001")).to_bytes(2, "little") == bytes.fromhex("840A")


def test_read_write_registers_and_floats():
    m = ModbusRTU(SimModbusPort(unit=1, registers={10: 1234}))
    assert m.read_holding(1, 10, 1) == [1234]
    m.write_registers(1, 20, [1, 2, 3])
    assert m.read_holding(1, 20, 3) == [1, 2, 3]
    m.write_float(1, 0, 3.5)
    assert m.read_float(1, 0) == 3.5


def test_wrong_unit_times_out():
    with pytest.raises(ModbusError, match="timeout"):
        ModbusRTU(SimModbusPort(unit=1)).read_holding(7, 0, 1)
