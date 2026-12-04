# Wire protocol

## CAN-FD

11-bit arbitration ID: `[reply:1][cmd:3][node:7]`. Node `0x7F` is broadcast (DISCOVER only).
Payloads are little-endian. Receivers ignore trailing zero bytes, because CAN-FD pads frames to 12/16/20/24/32/48/64 bytes.
An **error reply** is exactly `FF <code>` (1 bad param, 2 bad request, 3 faulted, 4 firmware CRC).

| cmd | name         | request payload                     | reply payload                                  |
|-----|--------------|-------------------------------------|------------------------------------------------|
| 0   | DISCOVER     | –                                   | `serial[16] fw[3] model:u16`                    |
| 1   | GET_PARAM    | `id:u16`                            | `id:u16 value:f32`                              |
| 2   | SET_PARAM    | `id:u16 value:f32`                  | `id:u16 value:f32` (value now in effect)        |
| 3   | ENABLE       | `on:u8`                             | `enabled:u8`                                    |
| 4   | COMMAND      | `mode:u8 setpoint:f32`              | STATE                                           |
| 5   | FIRMWARE     | `0 size:u32 crc32:u32` / `1 offset:u32 len:u8 data[≤56]` / `2` | `op:u8 ok:u8`       |
| 6   | CLEAR_FAULTS | –                                   | –                                               |
| 7   | STATE        | –                                   | STATE                                           |

STATE = `position:f32 velocity:f32 torque:f32 temperature:f32 faults:u16 mode:u8 enabled:u8`

Modes: 0 idle, 1 position [rad], 2 velocity [rad/s], 3 torque [Nm].
Params: 1 POS_KP, 2 VEL_KP, 3 VEL_KI, 4 TORQUE_LIMIT, 5 VEL_LIMIT.
Fault bits: 1 over-temperature, 2 over-current, 4 encoder, 8 comm timeout.

## EtherCAT

RxPDO = `mode:u8 setpoint:f32`, TxPDO = STATE. Params are SDO `0x2000 + id`, sub 0, float32.
Identity comes from `0x1018:04` (serial) and `0x100A` (firmware version).

## Modbus RTU (RS-485)

Function codes 03 (read holding registers) and 16 (write multiple). A float32 takes two registers, high word first.
The dyno torque transducer reports torque [Nm] at register 0.
