// Simulated actuators behind an in-process transport: unit tests, CI and ros2_control mock hardware.
#pragma once

#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "actulink/transport.hpp"

namespace actulink {

class SimActuator {
 public:
  SimActuator(uint8_t node, std::string serial);
  std::optional<Frame> handle(const Frame& f);

 private:
  void advance();
  void step(double dt);
  State state() const;
  std::vector<uint8_t> dispatch(Cmd cmd, const std::vector<uint8_t>& d);

  uint8_t node_;
  std::string serial_;
  std::map<uint16_t, float> params_;
  double pos_ = 0, vel_ = 0, torque_ = 0, integ_ = 0, temp_ = 25, setpoint_ = 0;
  uint16_t faults_ = 0;
  Mode mode_ = Mode::Idle;
  bool enabled_ = false;
  std::chrono::steady_clock::time_point last_;
};

class SimTransport : public Transport {
 public:
  explicit SimTransport(const std::vector<uint8_t>& nodes);
  void send(const Frame& f) override;
  std::optional<Frame> recv(std::chrono::milliseconds timeout) override;

 private:
  std::mutex dev_mu_, mu_;
  std::condition_variable cv_;
  std::deque<Frame> rx_;
  std::vector<SimActuator> devices_;
};

}  // namespace actulink
