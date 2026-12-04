// CAN-FD over Linux SocketCAN.  Bring up the interface first, e.g.:
//   sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <system_error>

#include "actulink/transport.hpp"

namespace actulink {
namespace {

uint8_t fd_len(size_t n) {  // round up to a valid CAN-FD payload length
  static constexpr uint8_t kLens[] = {8, 12, 16, 20, 24, 32, 48, 64};
  if (n <= 8) return uint8_t(n);
  for (auto l : kLens)
    if (n <= l) return l;
  throw ProtocolError("CAN-FD payload > 64 bytes");
}

class SocketCan : public Transport {
 public:
  explicit SocketCan(const std::string& ifname) {
    fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "socket");
    const int on = 1;
    ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &on, sizeof on);
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    sockaddr_can addr{};
    if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) fail("ioctl " + ifname);
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0) fail("bind " + ifname);
  }
  ~SocketCan() override { ::close(fd_); }

  void send(const Frame& f) override {
    canfd_frame cf{};
    cf.can_id = f.id;
    cf.len = fd_len(f.data.size());
    cf.flags = CANFD_BRS;
    std::memcpy(cf.data, f.data.data(), f.data.size());
    if (::write(fd_, &cf, CANFD_MTU) != ssize_t(CANFD_MTU)) throw std::system_error(errno, std::generic_category(), "write");
  }

  std::optional<Frame> recv(std::chrono::milliseconds timeout) override {
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, int(timeout.count())) <= 0) return std::nullopt;
    canfd_frame cf{};
    const auto n = ::read(fd_, &cf, sizeof cf);
    if ((n != ssize_t(CANFD_MTU) && n != ssize_t(CAN_MTU)) || (cf.can_id & (CAN_EFF_FLAG | CAN_ERR_FLAG | CAN_RTR_FLAG))) return std::nullopt;
    return Frame{cf.can_id & CAN_SFF_MASK, std::vector<uint8_t>(cf.data, cf.data + cf.len)};
  }

 private:
  [[noreturn]] void fail(const std::string& what) {
    const int e = errno;
    ::close(fd_);
    throw std::system_error(e, std::generic_category(), what);
  }
  int fd_ = -1;
};

}  // namespace

std::unique_ptr<Transport> make_socketcan(const std::string& ifname) { return std::make_unique<SocketCan>(ifname); }

}  // namespace actulink
