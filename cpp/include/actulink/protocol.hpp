// Actulink CAN-FD wire protocol (mirror of python/actulink/protocol.py).
// 11-bit ID: [reply:1][cmd:3][node:7]. Little-endian payloads (host assumed little-endian: x86/ARM).
#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace actulink {

enum class Cmd : uint8_t { Discover = 0, GetParam, SetParam, Enable, Command, Firmware, ClearFaults, State };
enum class Mode : uint8_t { Idle = 0, Position, Velocity, Torque };
enum class Param : uint16_t { PosKp = 1, VelKp, VelKi, TorqueLimit, VelLimit };
enum class ErrorCode : uint8_t { BadParam = 1, BadRequest, Faulted, FwCrc };

constexpr uint8_t kBroadcast = 0x7F;
constexpr uint8_t kErrMarker = 0xFF;

struct Frame {
  uint32_t id = 0;
  std::vector<uint8_t> data;
};

constexpr uint32_t make_id(Cmd c, uint8_t node, bool reply = false) {
  return (uint32_t(reply) << 10) | (uint32_t(c) << 7) | (node & 0x7Fu);
}
constexpr Cmd id_cmd(uint32_t id) { return Cmd((id >> 7) & 0x7u); }
constexpr uint8_t id_node(uint32_t id) { return uint8_t(id & 0x7Fu); }
constexpr bool id_is_reply(uint32_t id) { return (id >> 10) & 1u; }
inline bool is_error(const std::vector<uint8_t>& d) { return d.size() == 2 && d[0] == kErrMarker; }

#pragma pack(push, 1)
struct DeviceInfoWire { char serial[16]; uint8_t fw[3]; uint16_t model; };
struct State { float position, velocity, torque, temperature; uint16_t faults; uint8_t mode, enabled; };
struct ParamWire { uint16_t id; float value; };
struct CommandWire { uint8_t mode; float setpoint; };
#pragma pack(pop)

struct ProtocolError : std::runtime_error { using std::runtime_error::runtime_error; };

template <class T>
std::vector<uint8_t> pack(const T& v) {
  std::vector<uint8_t> b(sizeof(T));
  std::memcpy(b.data(), &v, sizeof(T));
  return b;
}

template <class T>
T unpack(const std::vector<uint8_t>& b) {  // trailing CAN-FD padding is ignored
  if (b.size() < sizeof(T)) throw ProtocolError("payload too short");
  T v;
  std::memcpy(&v, b.data(), sizeof(T));
  return v;
}

}  // namespace actulink
