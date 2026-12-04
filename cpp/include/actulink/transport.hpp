#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "actulink/protocol.hpp"

namespace actulink {

class Transport {
 public:
  virtual ~Transport() = default;
  virtual void send(const Frame& frame) = 0;
  virtual std::optional<Frame> recv(std::chrono::milliseconds timeout) = 0;
};

#ifdef __linux__
std::unique_ptr<Transport> make_socketcan(const std::string& ifname);  // CAN-FD raw socket
#endif

// "sim" -> three simulated actuators (nodes 1..3); anything else -> SocketCAN interface name.
std::unique_ptr<Transport> open_transport(const std::string& spec);

}  // namespace actulink
