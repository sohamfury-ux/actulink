#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "actulink/transport.hpp"

namespace actulink {

struct DeviceError : std::runtime_error {
  explicit DeviceError(uint8_t c) : std::runtime_error("device error " + std::to_string(c)), code(c) {}
  uint8_t code;
};
struct TimeoutError : std::runtime_error { using std::runtime_error::runtime_error; };

struct DeviceInfo {
  uint8_t node;
  std::string serial, firmware;
  uint16_t model;
};

using StateCallback = std::function<void(uint8_t node, const State&)>;

// Owns a transport and an RX thread that routes replies to waiting requests and telemetry listeners.
class Bus {
 public:
  explicit Bus(std::unique_ptr<Transport> transport,
               std::chrono::milliseconds timeout = std::chrono::milliseconds(100));
  ~Bus();
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;

  std::vector<uint8_t> request(Cmd cmd, uint8_t node, const std::vector<uint8_t>& payload = {});
  void post(Cmd cmd, uint8_t node, const std::vector<uint8_t>& payload = {});  // fire-and-forget
  std::vector<DeviceInfo> discover(std::chrono::milliseconds window = std::chrono::milliseconds(200));
  void on_state(StateCallback cb);

 private:
  using Reply = std::pair<uint8_t, std::vector<uint8_t>>;
  static uint32_t key(Cmd c, uint8_t node) { return (uint32_t(c) << 8) | node; }
  void rx_loop();

  std::unique_ptr<Transport> t_;
  std::chrono::milliseconds timeout_;
  std::mutex req_mu_;  // one outstanding request at a time
  std::mutex mu_;
  std::condition_variable cv_;
  std::unordered_map<uint32_t, std::deque<Reply>> pending_;
  std::vector<StateCallback> listeners_;
  std::atomic<bool> running_{true};
  std::thread rx_;  // declared last: started after everything above is initialised
};

class Actuator {
 public:
  Actuator(Bus& bus, uint8_t node) : bus_(bus), node_(node) {}
  DeviceInfo info();
  float get_param(Param p);
  float set_param(Param p, float value);
  bool enable(bool on = true);
  State command(Mode mode, float setpoint);
  State state();
  void clear_faults();
  uint8_t node() const { return node_; }

 private:
  Bus& bus_;
  uint8_t node_;
};

}  // namespace actulink
