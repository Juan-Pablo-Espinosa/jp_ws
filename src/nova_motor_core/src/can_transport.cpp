#include "nova_motor_core/can_transport.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/netlink.h>
#include <linux/can/raw.h>
#include <linux/if_link.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>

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

StuckCause classifyStuck(const BusStats& s) {
  if (!s.open) return StuckCause::NotOpen;
  if (s.tx_stuck_s <= 0.0) return StuckCause::None;
  if (s.ctrl_state >= 0) {  // the kernel's current view beats remembered error frames
    switch (s.ctrl_state) {
      case CAN_STATE_STOPPED: return StuckCause::NotOpen;
      case CAN_STATE_BUS_OFF: return StuckCause::BusOff;
      case CAN_STATE_ERROR_PASSIVE:
      case CAN_STATE_ERROR_WARNING: return StuckCause::NoAck;
      case CAN_STATE_ERROR_ACTIVE: return s.berr_tx >= 96 ? StuckCause::NoAck : StuckCause::DriverHung;
      default: break;
    }
  }
  if (s.bus_off) return StuckCause::BusOff;
  if (s.error_passive) return StuckCause::NoAck;
  return StuckCause::Unknown;
}

const char* stuckCauseName(StuckCause c) {
  switch (c) {
    case StuckCause::None: return "none";
    case StuckCause::NotOpen: return "not open";
    case StuckCause::BusOff: return "bus-off";
    case StuckCause::NoAck: return "no ACK";
    case StuckCause::DriverHung: return "driver hung";
    case StuckCause::Unknown: return "unknown";
  }
  return "?";
}

std::string busStuckHint(const std::string& iface, const BusStats& s) {
  std::string h;
  switch (classifyStuck(s)) {
    case StuckCause::NotOpen:
      h = iface + " is not open / stopped (interface down? sudo systemctl restart nova-can)";
      break;
    case StuckCause::BusOff:
      h = iface + " is BUS-OFF: the kernel restarts it by itself (restart-ms); if it never comes back, "
          "check wiring/termination";
      break;
    case StuckCause::NoAck:
      h = iface + ": no motor acknowledges (tx error counter " + std::to_string(s.berr_tx) +
          ") - motor power off / e-stop pressed / connector? Power the motors: it recovers by itself";
      break;
    case StuckCause::DriverHung:
      h = iface + ": the CAN controller reports no errors but nothing goes out - the driver is hung "
          "(dmesg | grep mcp251). The CAN watchdog re-initialises it; if that fails, reboot the Pi";
      break;
    default:
      h = iface + ": nothing goes out - motor power off / e-stop? If the motors ARE powered the driver "
          "may be hung (dmesg | grep mcp251); if 'sudo ip link set " + iface + " down' hangs, reboot the Pi";
  }
  if (!s.reset_status.empty()) h += " [can watchdog: " + s.reset_status + "]";
  return h;
}

// Reads the CAN controller state + error counters of `iface` from the kernel (rtnetlink, what
// `ip -d link show` prints). No root needed. Non-blocking: the kernel answers inside send().
bool readKernelCanState(const std::string& iface, int& state, uint16_t& txerr, uint16_t& rxerr) {
  const unsigned idx = if_nametoindex(iface.c_str());
  if (idx == 0) return false;
  const int nl = ::socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_ROUTE);
  if (nl < 0) return false;
  struct {
    nlmsghdr nh;
    ifinfomsg ifi;
  } req{};
  req.nh.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
  req.nh.nlmsg_type = RTM_GETLINK;
  req.nh.nlmsg_flags = NLM_F_REQUEST;
  req.nh.nlmsg_seq = 1;
  req.ifi.ifi_family = AF_UNSPEC;
  req.ifi.ifi_index = static_cast<int>(idx);
  bool found = false;
  if (::send(nl, &req, req.nh.nlmsg_len, 0) == static_cast<ssize_t>(req.nh.nlmsg_len)) {
    pollfd pfd{nl, POLLIN, 0};
    alignas(nlmsghdr) char buf[16384];
    const ssize_t n = ::poll(&pfd, 1, 2) > 0 ? ::recv(nl, buf, sizeof(buf), MSG_DONTWAIT) : -1;
    int len = static_cast<int>(n);
    for (auto* nh = reinterpret_cast<nlmsghdr*>(buf); n > 0 && NLMSG_OK(nh, len); nh = NLMSG_NEXT(nh, len)) {
      if (nh->nlmsg_type != RTM_NEWLINK) continue;
      auto* ifi = static_cast<ifinfomsg*>(NLMSG_DATA(nh));
      int alen = static_cast<int>(IFLA_PAYLOAD(nh));
      for (auto* a = IFLA_RTA(ifi); RTA_OK(a, alen); a = RTA_NEXT(a, alen)) {
        if ((a->rta_type & NLA_TYPE_MASK) != IFLA_LINKINFO) continue;
        int ilen = static_cast<int>(RTA_PAYLOAD(a));
        for (auto* i = static_cast<rtattr*>(RTA_DATA(a)); RTA_OK(i, ilen); i = RTA_NEXT(i, ilen)) {
          if ((i->rta_type & NLA_TYPE_MASK) != IFLA_INFO_DATA) continue;
          int dlen = static_cast<int>(RTA_PAYLOAD(i));
          for (auto* d = static_cast<rtattr*>(RTA_DATA(i)); RTA_OK(d, dlen); d = RTA_NEXT(d, dlen)) {
            const int t = d->rta_type & NLA_TYPE_MASK;
            if (t == IFLA_CAN_STATE && RTA_PAYLOAD(d) >= sizeof(uint32_t)) {
              uint32_t v;
              std::memcpy(&v, RTA_DATA(d), sizeof(v));
              state = static_cast<int>(v);
              found = true;
            } else if (t == IFLA_CAN_BERR_COUNTER && RTA_PAYLOAD(d) >= sizeof(can_berr_counter)) {
              can_berr_counter c;
              std::memcpy(&c, RTA_DATA(d), sizeof(c));
              txerr = c.txerr;
              rxerr = c.rxerr;
            }
          }
        }
      }
    }
  }
  ::close(nl);
  return found;
}

void SocketCanTransport::pollKernelState() {
  int st = -1;
  uint16_t tx = 0, rx = 0;
  if (readKernelCanState(iface_, st, tx, rx)) {
    stats_.ctrl_state = st;
    stats_.berr_tx = tx;
    stats_.berr_rx = rx;
  } else {
    stats_.ctrl_state = -1;
  }
  std::ifstream f(std::string(kWatchdogDir) + "/status-" + iface_);  // tmpfs: cheap
  std::string line;
  if (f && std::getline(f, line)) stats_.reset_status = line;
}

bool SocketCanTransport::requestReset() {
  const std::string path = std::string(kWatchdogDir) + "/request-" + iface_;
  FILE* f = std::fopen(path.c_str(), "w");  // the directory exists only if the watchdog runs
  if (!f) return false;
  const bool ok = std::fputs("reset\n", f) >= 0;
  return (std::fclose(f) == 0) && ok;
}

void SocketCanTransport::service(std::chrono::steady_clock::time_point now) {
  tx_prog_.update(stats_, now);
  if (stats_.tx_stuck_s > 0.0 && now >= next_poll_) {  // only while stuck: ~1 Hz, ~50 us
    next_poll_ = now + std::chrono::seconds(1);
    pollKernelState();
  } else if (stats_.tx_stuck_s == 0.0 && stats_.ctrl_state != -1) {
    stats_.ctrl_state = -1;  // healthy again: forget the stale view
    stats_.reset_status.clear();
    next_poll_ = {};
  }
  if ((fd_ < 0 || want_reopen_) && now >= next_reopen_) {
    next_reopen_ = now + std::chrono::seconds(1);
    if (open()) ++stats_.reopen_count;
  }
}

}  // namespace nova
