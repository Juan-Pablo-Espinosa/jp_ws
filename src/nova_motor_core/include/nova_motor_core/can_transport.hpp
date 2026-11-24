// CAN transport. Everything here is NON-BLOCKING: the control loop must never stall on I/O.
//
//  - send(): if the kernel TX queue is full (e.g. motors unpowered -> no ACK -> frames pile up)
//    the frame is dropped and counted instead of blocking the loop.
//  - recv(): returns false immediately when nothing is waiting.
//  - Bus-off is handled by the kernel (`ip link set canX ... restart-ms 100`, see systemd unit),
//    so no sudo / `ip` calls are needed from the control process.
//  - If the interface disappears (ENETDOWN/ENODEV) the socket is re-opened periodically.
#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "nova_motor_core/protocol.hpp"

namespace nova {

struct BusStats {
  uint64_t tx_ok = 0;
  uint64_t tx_dropped = 0;     // queue full / no ACK
  uint64_t tx_errors = 0;      // other errors
  uint64_t rx_frames = 0;
  uint64_t rx_error_frames = 0;
  uint64_t reopen_count = 0;
  bool bus_off = false;        // last error frame reported bus-off
  bool error_passive = false;
  bool open = false;
  double tx_stuck_s = 0.0;     // trying to send but NOTHING went out for this long (0 = fine)
};

// Tracks whether frames are still going out. A bus whose sends keep failing while not a single
// frame is sent is "stuck": motors unpowered (no ACK), bus-off, or the CAN driver itself hung
// (bench 2026-11-23: mcp251xfd kernel Oops after an e-stop, TX dead until reboot).
struct TxProgress {
  uint64_t ok = 0, dropped = 0;
  std::chrono::steady_clock::time_point since{};
  void update(BusStats& s, std::chrono::steady_clock::time_point now) {
    if (since == std::chrono::steady_clock::time_point{} || s.tx_ok != ok || s.tx_dropped == dropped) {
      ok = s.tx_ok;  // something went out, or we are not trying: fine
      dropped = s.tx_dropped;
      since = now;
      s.tx_stuck_s = 0.0;
    } else {
      s.tx_stuck_s = std::chrono::duration<double>(now - since).count();
    }
  }
};

// One line telling the operator what is wrong and what to do.
std::string busStuckHint(const std::string& iface, const BusStats& s);

class CanTransport {
 public:
  virtual ~CanTransport() = default;
  virtual bool send(const CanFrame& f) = 0;
  virtual bool recv(CanFrame& f) = 0;  // non-blocking; error frames are consumed internally
  virtual void service(std::chrono::steady_clock::time_point now) = 0;  // reopen etc.
  virtual const BusStats& stats() const = 0;
  virtual const std::string& name() const = 0;
};

class SocketCanTransport : public CanTransport {
 public:
  explicit SocketCanTransport(std::string iface);
  ~SocketCanTransport() override;
  SocketCanTransport(const SocketCanTransport&) = delete;
  SocketCanTransport& operator=(const SocketCanTransport&) = delete;

  bool open();
  void close();
  bool send(const CanFrame& f) override;
  bool recv(CanFrame& f) override;
  void service(std::chrono::steady_clock::time_point now) override;
  const BusStats& stats() const override { return stats_; }
  const std::string& name() const override { return iface_; }

 private:
  std::string iface_;
  int fd_ = -1;
  bool want_reopen_ = false;
  std::chrono::steady_clock::time_point next_reopen_{};
  BusStats stats_;
  TxProgress tx_prog_;
};

}  // namespace nova
