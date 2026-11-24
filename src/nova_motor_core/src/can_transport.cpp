#include "nova_motor_core/can_transport.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace nova {

SocketCanTransport::SocketCanTransport(std::string iface) : iface_(std::move(iface)) {}

SocketCanTransport::~SocketCanTransport() { close(); }

bool SocketCanTransport::open() {
  close();
  fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd_ < 0) return false;

  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, iface_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    close();
    return false;
  }

  // Receive bus error frames so we can report bus-off / error-passive.
  can_err_mask_t err_mask = CAN_ERR_BUSOFF | CAN_ERR_CRTL | CAN_ERR_RESTARTED | CAN_ERR_ACK;
  ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask, sizeof(err_mask));

  // Larger receive buffer: 16 motors * 200 Hz must never overflow between two ticks.
  int rcvbuf = 256 * 1024;
  ::setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  struct sockaddr_can addr {};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
    close();
    return false;
  }
  stats_.open = true;
  want_reopen_ = false;
  return true;
}

void SocketCanTransport::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
  stats_.open = false;
}

bool SocketCanTransport::send(const CanFrame& f) {
  if (fd_ < 0) {
    ++stats_.tx_dropped;
    return false;
  }
  struct can_frame tx {};
  tx.can_id = (f.id & CAN_EFF_MASK) | (f.extended ? CAN_EFF_FLAG : 0);
  tx.can_dlc = f.len > 8 ? 8 : f.len;
  std::memcpy(tx.data, f.data, tx.can_dlc);
  const ssize_t n = ::send(fd_, &tx, sizeof(tx), MSG_DONTWAIT);
  if (n == static_cast<ssize_t>(sizeof(tx))) {
    ++stats_.tx_ok;
    return true;
  }
  if (errno == ENOBUFS || errno == EAGAIN || errno == EWOULDBLOCK) {
    ++stats_.tx_dropped;  // TX queue full: motors probably unpowered (no ACK)
  } else {
    ++stats_.tx_errors;
    if (errno == ENETDOWN || errno == ENODEV || errno == ENXIO) want_reopen_ = true;
  }
  return false;
}

bool SocketCanTransport::recv(CanFrame& f) {
  while (fd_ >= 0) {
    struct can_frame rx {};
    const ssize_t n = ::recv(fd_, &rx, sizeof(rx), MSG_DONTWAIT);
    if (n != static_cast<ssize_t>(sizeof(rx))) {
      if (n < 0 && (errno == ENETDOWN || errno == ENODEV || errno == ENXIO)) want_reopen_ = true;
      return false;
    }
    if (rx.can_id & CAN_ERR_FLAG) {
      ++stats_.rx_error_frames;
      if (rx.can_id & CAN_ERR_BUSOFF) stats_.bus_off = true;
      if (rx.can_id & CAN_ERR_RESTARTED) stats_.bus_off = false;
      if (rx.can_id & CAN_ERR_CRTL) {
        stats_.error_passive = (rx.data[1] & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE)) != 0;
      }
      continue;
    }
    if (rx.can_id & CAN_RTR_FLAG) continue;
    f.extended = (rx.can_id & CAN_EFF_FLAG) != 0;
    f.id = rx.can_id & (f.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
    f.len = rx.can_dlc > 8 ? 8 : rx.can_dlc;
    std::memcpy(f.data, rx.data, f.len);
    ++stats_.rx_frames;
    stats_.bus_off = false;  // receiving data frames means the bus is alive
    return true;
  }
  return false;
}

std::string busStuckHint(const std::string& iface, const BusStats& s) {
  if (!s.open) return iface + " is not open (interface down? run the CAN bring-up commands)";
  if (s.bus_off) return iface + " is BUS-OFF: the kernel restarts it by itself (restart-ms); if it never comes back, check wiring/termination";
  if (s.error_passive)
    return iface + ": no motor acknowledges (motor power off / e-stop pressed?)";
  return iface + ": the CAN driver is not sending (crashed?). Check: dmesg | grep mcp251 . If "
         "'sudo ip link set " + iface + " down' hangs, reboot the Pi";
}

void SocketCanTransport::service(std::chrono::steady_clock::time_point now) {
  tx_prog_.update(stats_, now);
  if ((fd_ < 0 || want_reopen_) && now >= next_reopen_) {
    next_reopen_ = now + std::chrono::seconds(1);
    if (open()) ++stats_.reopen_count;
  }
}

}  // namespace nova
