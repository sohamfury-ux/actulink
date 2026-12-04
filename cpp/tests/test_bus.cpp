#include <atomic>
#include <cmath>
#include <cstdio>
#include <thread>

#include "actulink/bus.hpp"
#include "actulink/sim_transport.hpp"

#define CHECK(x)                                                         \
  do {                                                                   \
    if (!(x)) {                                                          \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); \
      return 1;                                                          \
    }                                                                    \
  } while (0)

using namespace actulink;

template <class E, class F>
bool throws(F&& f) {
  try {
    f();
  } catch (const E&) {
    return true;
  }
  return false;
}

int main() {
  Bus bus(std::make_unique<SimTransport>(std::vector<uint8_t>{1, 2}));

  const auto devices = bus.discover();
  CHECK(devices.size() == 2);
  CHECK(devices[0].node == 1 && devices[0].serial == "SIM-0001" && devices[0].firmware == "1.0.0");

  Actuator a(bus, 1);
  CHECK(a.set_param(Param::VelLimit, 12.5f) == 12.5f);
  CHECK(a.get_param(Param::VelLimit) == 12.5f);
  CHECK(throws<DeviceError>([&] { a.get_param(Param(99)); }));
  CHECK(throws<TimeoutError>([&] { Actuator(bus, 9).state(); }));

  std::atomic<int> telemetry{0};
  bus.on_state([&](uint8_t, const State&) { ++telemetry; });
  CHECK(a.enable());
  a.command(Mode::Position, 1.0f);
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  CHECK(std::fabs(a.state().position - 1.0f) < 0.02f);
  CHECK(telemetry > 0);

  std::atomic<int> errors{0};
  std::vector<std::thread> threads;
  for (int i = 0; i < 4; ++i)
    threads.emplace_back([&, i] {
      for (int k = 0; k < 50; ++k) try {
          Actuator(bus, uint8_t(1 + i % 2)).state();
        } catch (...) {
          ++errors;
        }
    });
  for (auto& t : threads) t.join();
  CHECK(errors == 0);

  std::puts("all C++ SDK tests passed");
  return 0;
}
