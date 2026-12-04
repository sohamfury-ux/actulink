// ros2_control SystemInterface for Actulink actuators.
// URDF <hardware> params:  interface = "sim" | "can0" ...      <joint> params: node_id
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "actulink/bus.hpp"
#include "actulink/sim_transport.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace actulink_hardware {

namespace hi = hardware_interface;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class ActulinkSystem : public hi::SystemInterface {
 public:
  CallbackReturn on_init(const hi::HardwareInfo& info) override {
    if (hi::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    std::vector<uint8_t> nodes;
    try {
      for (const auto& j : info_.joints) {
        Joint joint;
        joint.name = j.name;
        joint.node = static_cast<uint8_t>(std::stoi(j.parameters.at("node_id")));
        joints_.push_back(joint);
        nodes.push_back(joint.node);
      }
      const auto it = info_.hardware_parameters.find("interface");
      const std::string iface = it == info_.hardware_parameters.end() ? "sim" : it->second;
      std::unique_ptr<actulink::Transport> transport;
      if (iface == "sim") {
        transport = std::make_unique<actulink::SimTransport>(nodes);
      } else {
        transport = actulink::open_transport(iface);
      }
      bus_ = std::make_unique<actulink::Bus>(std::move(transport), std::chrono::milliseconds(20));
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger(), "init failed: %s (each joint needs a node_id param)", e.what());
      return CallbackReturn::ERROR;
    }
    bus_->on_state([this](uint8_t node, const actulink::State& s) {
      std::lock_guard<std::mutex> lk(mu_);
      latest_[node] = s;
    });
    RCLCPP_INFO(logger(), "configured %zu joint(s)", joints_.size());
    return CallbackReturn::SUCCESS;
  }

  std::vector<hi::StateInterface> export_state_interfaces() override {
    std::vector<hi::StateInterface> out;
    for (auto& j : joints_) {
      out.emplace_back(j.name, hi::HW_IF_POSITION, &j.pos);
      out.emplace_back(j.name, hi::HW_IF_VELOCITY, &j.vel);
      out.emplace_back(j.name, hi::HW_IF_EFFORT, &j.eff);
    }
    return out;
  }

  std::vector<hi::CommandInterface> export_command_interfaces() override {
    std::vector<hi::CommandInterface> out;
    for (auto& j : joints_) {
      out.emplace_back(j.name, hi::HW_IF_POSITION, &j.cmd_pos);
      out.emplace_back(j.name, hi::HW_IF_VELOCITY, &j.cmd_vel);
      out.emplace_back(j.name, hi::HW_IF_EFFORT, &j.cmd_eff);
    }
    return out;
  }

  hi::return_type perform_command_mode_switch(const std::vector<std::string>& start,
                                              const std::vector<std::string>& /*stop*/) override {
    for (auto& j : joints_)
      for (const auto& name : start) {
        if (name == j.name + "/" + hi::HW_IF_POSITION) j.mode = actulink::Mode::Position;
        if (name == j.name + "/" + hi::HW_IF_VELOCITY) j.mode = actulink::Mode::Velocity;
        if (name == j.name + "/" + hi::HW_IF_EFFORT) j.mode = actulink::Mode::Torque;
      }
    return hi::return_type::OK;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    try {
      for (auto& j : joints_) {
        actulink::Actuator a(*bus_, j.node);
        a.clear_faults();
        a.enable(true);
        const auto s = a.state();
        j.pos = j.cmd_pos = s.position;  // hold current position: no jump on activation
        j.cmd_vel = j.cmd_eff = 0.0;
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger(), "activation failed: %s", e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    for (auto& j : joints_) {
      try {
        actulink::Actuator(*bus_, j.node).enable(false);
      } catch (const std::exception& e) {
        RCLCPP_WARN(logger(), "disable node %u: %s", j.node, e.what());
      }
    }
    return CallbackReturn::SUCCESS;
  }

  hi::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override {
    std::lock_guard<std::mutex> lk(mu_);
    for (auto& j : joints_) {
      const auto it = latest_.find(j.node);
      if (it == latest_.end()) continue;
      j.pos = it->second.position;
      j.vel = it->second.velocity;
      j.eff = it->second.torque;
      if (it->second.faults) {
        RCLCPP_ERROR(logger(), "joint %s faulted (0x%x)", j.name.c_str(), it->second.faults);
        return hi::return_type::ERROR;
      }
    }
    return hi::return_type::OK;
  }

  hi::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override {
    for (const auto& j : joints_) {
      const double sp = j.mode == actulink::Mode::Position ? j.cmd_pos
                        : j.mode == actulink::Mode::Velocity ? j.cmd_vel : j.cmd_eff;
      if (std::isnan(sp)) continue;
      // Non-blocking: the state reply arrives on the RX thread and is picked up by the next read().
      bus_->post(actulink::Cmd::Command, j.node,
                 actulink::pack(actulink::CommandWire{uint8_t(j.mode), static_cast<float>(sp)}));
    }
    return hi::return_type::OK;
  }

 private:
  struct Joint {
    std::string name;
    uint8_t node = 0;
    actulink::Mode mode = actulink::Mode::Position;
    double pos = 0, vel = 0, eff = 0, cmd_pos = 0, cmd_vel = 0, cmd_eff = 0;
  };
  static rclcpp::Logger logger() { return rclcpp::get_logger("ActulinkSystem"); }

  std::vector<Joint> joints_;
  std::unique_ptr<actulink::Bus> bus_;
  std::mutex mu_;
  std::map<uint8_t, actulink::State> latest_;
};

}  // namespace actulink_hardware

PLUGINLIB_EXPORT_CLASS(actulink_hardware::ActulinkSystem, hardware_interface::SystemInterface)
