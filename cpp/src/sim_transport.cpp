#include "actulink/sim_transport.hpp"

#include <algorithm>

namespace actulink {
namespace {
constexpr double kDt = 0.001, kInertia = 0.01, kDamping = 0.05, kAmbient = 25.0, kMaxTemp = 80.0;
double clamp(double x, double lim) { return std::max(-lim, std::min(lim, x)); }
struct SimError { ErrorCode code; };
}  // namespace

SimActuator::SimActuator(uint8_t node, std::string serial)
    : node_(node), serial_(std::move(serial)), last_(std::chrono::steady_clock::now()) {
  params_ = {{uint16_t(Param::PosKp), 20.f}, {uint16_t(Param::VelKp), 0.5f}, {uint16_t(Param::VelKi), 5.f},
             {uint16_t(Param::TorqueLimit), 30.f}, {uint16_t(Param::VelLimit), 20.f}};
}

void SimActuator::advance() {
  const auto now = std::chrono::steady_clock::now();
  auto steps = static_cast<long>(std::chrono::duration<double>(now - last_).count() / kDt);
  if (steps > 2000) {
    last_ = now;
    steps = 2000;
  } else {
    last_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(steps * kDt));
  }
  for (long i = 0; i < steps; ++i) step(kDt);
}

void SimActuator::step(double dt) {
  double tau = 0;
  if (enabled_ && mode_ != Mode::Idle) {
    if (mode_ == Mode::Torque) {
      tau = setpoint_;
    } else {
      const double vref = mode_ == Mode::Velocity ? setpoint_ : params_[uint16_t(Param::PosKp)] * (setpoint_ - pos_);
      const double err = clamp(vref, params_[uint16_t(Param::VelLimit)]) - vel_;
      const double ki = params_[uint16_t(Param::VelKi)];
      integ_ = clamp(integ_ + err * dt, params_[uint16_t(Param::TorqueLimit)] / std::max(ki, 1e-6));
      tau = params_[uint16_t(Param::VelKp)] * err + ki * integ_;
    }
    tau = clamp(tau, params_[uint16_t(Param::TorqueLimit)]);
  }
  torque_ = tau;
  vel_ += (tau - kDamping * vel_) / kInertia * dt;
  pos_ += vel_ * dt;
  temp_ += (0.02 * tau * tau - (temp_ - kAmbient) / 60.0) * dt;
  if (temp_ > kMaxTemp) {
    faults_ |= 1;  // OVER_TEMP
    enabled_ = false;
    mode_ = Mode::Idle;
  }
}

State SimActuator::state() const {
  return State{float(pos_), float(vel_), float(torque_), float(temp_), faults_, uint8_t(mode_), uint8_t(enabled_)};
}

std::optional<Frame> SimActuator::handle(const Frame& f) {
  const Cmd cmd = id_cmd(f.id);
  const uint8_t node = id_node(f.id);
  if (id_is_reply(f.id) || !(node == node_ || (node == kBroadcast && cmd == Cmd::Discover))) return std::nullopt;
  advance();
  std::vector<uint8_t> data;
  try {
    data = dispatch(cmd, f.data);
  } catch (const SimError& e) {
    data = {kErrMarker, uint8_t(e.code)};
  } catch (const ProtocolError&) {
    data = {kErrMarker, uint8_t(ErrorCode::BadRequest)};
  }
  return Frame{make_id(cmd, node_, true), std::move(data)};
}

std::vector<uint8_t> SimActuator::dispatch(Cmd cmd, const std::vector<uint8_t>& d) {
  switch (cmd) {
    case Cmd::Discover: {
      DeviceInfoWire w{};
      std::memcpy(w.serial, serial_.data(), std::min(serial_.size(), sizeof w.serial));
      w.fw[0] = 1;
      w.model = 1;
      return pack(w);
    }
    case Cmd::GetParam:
    case Cmd::SetParam: {
      ParamWire p{};
      if (cmd == Cmd::SetParam) {
        p = unpack<ParamWire>(d);
      } else {
        p.id = unpack<uint16_t>(d);
      }
      auto it = params_.find(p.id);
      if (it == params_.end() || p.value < 0) throw SimError{ErrorCode::BadParam};
      if (cmd == Cmd::SetParam) it->second = p.value;
      p.value = it->second;
      return pack(p);
    }
    case Cmd::Enable:
      if (d.empty()) throw SimError{ErrorCode::BadRequest};
      if (d[0] && faults_) throw SimError{ErrorCode::Faulted};
      enabled_ = d[0] != 0;
      integ_ = 0;
      if (!enabled_) mode_ = Mode::Idle;
      return {uint8_t(enabled_)};
    case Cmd::Command: {
      const auto c = unpack<CommandWire>(d);
      if (faults_) throw SimError{ErrorCode::Faulted};
      if (c.mode > uint8_t(Mode::Torque)) throw SimError{ErrorCode::BadRequest};
      mode_ = Mode(c.mode);
      setpoint_ = c.setpoint;
      return pack(state());
    }
    case Cmd::State:
      return pack(state());
    case Cmd::ClearFaults:
      faults_ = 0;
      return {};
    default:
      throw SimError{ErrorCode::BadRequest};
  }
}

SimTransport::SimTransport(const std::vector<uint8_t>& nodes) {
  for (auto n : nodes) devices_.emplace_back(n, "SIM-000" + std::to_string(n));
}

void SimTransport::send(const Frame& f) {
  std::vector<Frame> replies;
  {
    std::lock_guard<std::mutex> lk(dev_mu_);
    for (auto& d : devices_)
      if (auto r = d.handle(f)) replies.push_back(std::move(*r));
  }
  std::lock_guard<std::mutex> lk(mu_);
  for (auto& r : replies) rx_.push_back(std::move(r));
  cv_.notify_all();
}

std::optional<Frame> SimTransport::recv(std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lk(mu_);
  if (!cv_.wait_for(lk, timeout, [&] { return !rx_.empty(); })) return std::nullopt;
  Frame f = std::move(rx_.front());
  rx_.pop_front();
  return f;
}

}  // namespace actulink
