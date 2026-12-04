#include "actulink/bus.hpp"

#include <cstring>
#include <map>

#include "actulink/sim_transport.hpp"

namespace actulink {

std::unique_ptr<Transport> open_transport(const std::string& spec) {
  if (spec == "sim") return std::make_unique<SimTransport>(std::vector<uint8_t>{1, 2, 3});
#ifdef __linux__
  return make_socketcan(spec);
#else
  throw std::runtime_error("SocketCAN is only available on Linux");
#endif
}

Bus::Bus(std::unique_ptr<Transport> transport, std::chrono::milliseconds timeout)
    : t_(std::move(transport)), timeout_(timeout), rx_([this] { rx_loop(); }) {}

Bus::~Bus() {
  running_ = false;
  if (rx_.joinable()) rx_.join();
}

void Bus::rx_loop() {
  while (running_) {
    auto f = t_->recv(std::chrono::milliseconds(20));
    if (!f || !id_is_reply(f->id)) continue;
    const Cmd cmd = id_cmd(f->id);
    const uint8_t node = id_node(f->id);
    try {
      if ((cmd == Cmd::Command || cmd == Cmd::State) && !is_error(f->data)) {
        const State s = unpack<State>(f->data);
        std::vector<StateCallback> cbs;
        {
          std::lock_guard<std::mutex> lk(mu_);
          cbs = listeners_;
        }
        for (auto& cb : cbs) cb(node, s);
      }
    } catch (const ProtocolError&) {
      continue;  // malformed telemetry: drop
    }
    std::lock_guard<std::mutex> lk(mu_);
    auto it = pending_.find(key(cmd, node));
    if (it == pending_.end()) it = pending_.find(key(cmd, kBroadcast));
    if (it != pending_.end()) {
      it->second.emplace_back(node, std::move(f->data));
      cv_.notify_all();
    }
  }
}

void Bus::post(Cmd cmd, uint8_t node, const std::vector<uint8_t>& payload) {
  t_->send(Frame{make_id(cmd, node), payload});
}

std::vector<uint8_t> Bus::request(Cmd cmd, uint8_t node, const std::vector<uint8_t>& payload) {
  std::lock_guard<std::mutex> serial(req_mu_);
  const uint32_t k = key(cmd, node);
  std::unique_lock<std::mutex> lk(mu_);
  pending_[k].clear();
  lk.unlock();
  post(cmd, node, payload);
  lk.lock();
  const bool ok = cv_.wait_for(lk, timeout_, [&] { return !pending_[k].empty(); });
  if (!ok) {
    pending_.erase(k);
    throw TimeoutError("node " + std::to_string(node) + ": no reply");
  }
  std::vector<uint8_t> data = std::move(pending_[k].front().second);
  pending_.erase(k);
  lk.unlock();
  if (is_error(data)) throw DeviceError(data[1]);
  return data;
}

std::vector<DeviceInfo> Bus::discover(std::chrono::milliseconds window) {
  std::lock_guard<std::mutex> serial(req_mu_);
  const uint32_t k = key(Cmd::Discover, kBroadcast);
  {
    std::lock_guard<std::mutex> lk(mu_);
    pending_[k].clear();
  }
  post(Cmd::Discover, kBroadcast);
  std::this_thread::sleep_for(window);
  std::deque<Reply> replies;
  {
    std::lock_guard<std::mutex> lk(mu_);
    replies = std::move(pending_[k]);
    pending_.erase(k);
  }
  std::map<uint8_t, DeviceInfo> found;
  for (auto& [node, data] : replies) {
    if (is_error(data) || data.size() < sizeof(DeviceInfoWire)) continue;
    const auto w = unpack<DeviceInfoWire>(data);
    found[node] = DeviceInfo{node, std::string(w.serial, strnlen(w.serial, sizeof w.serial)),
                             std::to_string(w.fw[0]) + "." + std::to_string(w.fw[1]) + "." + std::to_string(w.fw[2]),
                             w.model};
  }
  std::vector<DeviceInfo> out;
  for (auto& kv : found) out.push_back(kv.second);
  return out;
}

void Bus::on_state(StateCallback cb) {
  std::lock_guard<std::mutex> lk(mu_);
  listeners_.push_back(std::move(cb));
}

// ---- Actuator ---------------------------------------------------------------------------
DeviceInfo Actuator::info() {
  const auto w = unpack<DeviceInfoWire>(bus_.request(Cmd::Discover, node_));
  return {node_, std::string(w.serial, strnlen(w.serial, sizeof w.serial)),
          std::to_string(w.fw[0]) + "." + std::to_string(w.fw[1]) + "." + std::to_string(w.fw[2]), w.model};
}

float Actuator::get_param(Param p) {
  const auto id = static_cast<uint16_t>(p);
  return unpack<ParamWire>(bus_.request(Cmd::GetParam, node_, pack(id))).value;
}

float Actuator::set_param(Param p, float value) {
  return unpack<ParamWire>(bus_.request(Cmd::SetParam, node_, pack(ParamWire{uint16_t(p), value}))).value;
}

bool Actuator::enable(bool on) { return bus_.request(Cmd::Enable, node_, {uint8_t(on)}).at(0) != 0; }

State Actuator::command(Mode mode, float setpoint) {
  return unpack<State>(bus_.request(Cmd::Command, node_, pack(CommandWire{uint8_t(mode), setpoint})));
}

State Actuator::state() { return unpack<State>(bus_.request(Cmd::State, node_)); }

void Actuator::clear_faults() { bus_.request(Cmd::ClearFaults, node_); }

}  // namespace actulink
