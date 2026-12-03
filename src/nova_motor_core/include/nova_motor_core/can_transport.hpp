// CAN transport. Everything here is NON-BLOCKING: the control loop must never stall on I/O.
//
//  - send(): if the kernel TX queue is full (e.g. motors unpowered -> no ACK -> frames pile up)
//    the frame is dropped and counted instead of blocking the loop.
//  - recv(): returns false immediately when nothing is waiting.
//  - Bus-off is handled by the kernel (`ip link set canX ... restart-ms 100`, see systemd unit),
//    so no sudo / `ip` calls are needed from the control process.
//  - If the interface disappears (ENETDOWN/ENODEV) the socket is re-opened periodically.
//  - CAN watchdog: while a bus is stuck the transport reads the controller state from the kernel
//    (netlink, no root) to say WHY (classifyStuck). A hung driver can only be fixed by
//    re-initialising the interface, which needs root: requestReset() drops a request file that
//    the root service nova-can-watchdog acts on (src/nova_control/systemd/).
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
  // Kernel view of the CAN controller, refreshed ~1 Hz while stuck (an error frame is only sent
  // on a state CHANGE, so a socket opened after the change never sees it - bench 2026-12-02).
  int ctrl_state = -1;         // linux/can/netlink.h CAN_STATE_* (0 active .. 3 bus-off, 4 stopped); -1 unknown
  uint16_t berr_tx = 0, berr_rx = 0;
  std::string reset_status;    // last line from nova-can-watchdog ("" = none / not installed)
};

// Why a bus is stuck. NoAck: nobody acknowledges (motor power off, e-stop, wiring): resetting
// does not help. DriverHung: the controller reports no errors yet nothing goes out (mcp251xfd
// hang, bench 2026-11-23): only a reset (or a reboot) helps.
enum class StuckCause { None, NotOpen, BusOff, NoAck, DriverHung, Unknown };
StuckCause classifyStuck(const BusStats& s);
const char* stuckCauseName(StuckCause c);
// Kernel CAN state + error counters of an interface (what `ip -d link show` prints), via rtnetlink.
// Read-only, no root, non-blocking. false = no such interface / not a CAN interface.
bool readKernelCanState(const std::string& iface, int& state, uint16_t& txerr, uint16_t& rxerr);

// Tracks whether frames are still going out. A bus whose sends keep failing while not a single
// frame is sent is "stuck": motors unpowered (no ACK), bus-off, or the CAN driver itself hung
// (bench 2026-11-23: mcp251xfd kernel Oops after an e-stop, TX dead until reboot).
// Failed sends of any kind count as "trying" (an interface being re-initialised gives ENETDOWN,
// not a full queue: that must not look like "sending again").
struct TxProgress {
  uint64_t ok = 0, failed = 0;
  std::chrono::steady_clock::time_point since{};
  void update(BusStats& s, std::chrono::steady_clock::time_point now) {
    const uint64_t f = s.tx_dropped + s.tx_errors;
    if (since == std::chrono::steady_clock::time_point{} || s.tx_ok != ok || f == failed) {
      ok = s.tx_ok;  // something went out, or we are not trying: fine
      failed = f;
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
  // Ask the root CAN watchdog to re-initialise this interface. false = not supported / failed.
  virtual bool requestReset() { return false; }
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
  bool requestReset() override;

  // Where nova-can-watchdog looks for requests and writes its status (RuntimeDirectory).
  static constexpr const char* kWatchdogDir = "/run/nova-can";

 private:
  void pollKernelState();
  std::string iface_;
  int fd_ = -1;
  bool want_reopen_ = false;
  std::chrono::steady_clock::time_point next_reopen_{};
  std::chrono::steady_clock::time_point next_poll_{};
  BusStats stats_;
  TxProgress tx_prog_;
};

}  // namespace nova
