// Usage: actulink_demo [sim|can0]
#include <cstdio>
#include <thread>

#include "actulink/bus.hpp"

int main(int argc, char** argv) {
  using namespace actulink;
  Bus bus(open_transport(argc > 1 ? argv[1] : "sim"));

  const auto devices = bus.discover();
  for (const auto& d : devices) std::printf("node %u  serial %s  fw %s\n", d.node, d.serial.c_str(), d.firmware.c_str());
  if (devices.empty()) return 1;

  bus.on_state([](uint8_t node, const State& s) {
    std::printf("node %u  pos %7.3f  vel %7.3f  torque %6.2f  temp %5.1f\n", node, s.position, s.velocity, s.torque,
                s.temperature);
  });

  Actuator a(bus, devices.front().node);
  a.set_param(Param::PosKp, 25.f);
  a.enable();
  a.command(Mode::Position, 1.0f);
  for (int i = 0; i < 10; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    a.state();
  }
  a.enable(false);
  return 0;
}
