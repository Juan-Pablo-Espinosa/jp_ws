// In-process simulation of RobStride motors on one CAN bus, for tests only.
// Implements the protocol subset the controller uses (stop/enable/param read+write/MIT)
// with a simple rigid-body model, the +-4pi position loop and the 0..2pi power-on frame.
#pragma once

#include <cmath>
#include <deque>
#include <map>

#include "nova_motor_core/can_transport.hpp"

namespace nova::test {

struct SimMotor {
  Model model = Model::RS04;
  bool powered = true;
  uint8_t mode = kModeReset;
  uint8_t run_mode = 0;
  uint32_t can_timeout = 0;
  float limit_torque = 0;
  uint8_t faults = 0;
  double x = 0.0;      // true output angle, multi-turn (rad, relative to encoder zero)
  double v = 0.0;
  double inertia = 0.02;
  double ext_torque = 0.0;  // e.g. gravity / load
  bool stuck = false;       // mechanically blocked
  double v_report_offset = 0.0;  // added to the REPORTED speed only (sensor noise)
  double pos_report_override = NAN;  // if set: the REPORTED position (bogus frame after a power cut)
  // last MIT command
  float p_cmd = 0, v_cmd = 0, kp = 0, kd = 0, t_ff = 0;
  double since_cmd = 0;
  double frame_base = 0;    // reported = x - frame_base (power-on frame offset)
  void powerOn();           // re-establish the 0..2pi power-on frame
  double reported() const;  // wrapped into the +-4pi loop
};

class FakeBus : public CanTransport {
 public:
  explicit FakeBus(std::string name) : name_(std::move(name)) { stats_.open = true; }
  bool send(const CanFrame& f) override;
  bool recv(CanFrame& f) override;
  void service(std::chrono::steady_clock::time_point now) override { tx_prog_.update(stats_, now); }
  bool tx_jam = false;  // nothing goes out (driver hung)
  const BusStats& stats() const override { return stats_; }
  const std::string& name() const override { return name_; }

  void step(double dt);  // advance physics
  SimMotor& motor(uint8_t id) { return motors_[id]; }
  bool has(uint8_t id) const { return motors_.count(id) > 0; }
  void add(uint8_t id, Model m, double x0) {
    auto& s = motors_[id];
    s.model = m;
    s.x = x0;
    s.powerOn();
  }
  void clearRx() { rx_.clear(); }
  void inject(const CanFrame& f) { rx_.push_back(f); }  // frame from "someone else" on the bus
  int sent_stop = 0, sent_mit = 0;

 private:
  void reply(uint8_t id, const SimMotor& s);
  std::string name_;
  BusStats stats_;
  TxProgress tx_prog_;
  std::map<uint8_t, SimMotor> motors_;
  std::deque<CanFrame> rx_;
};

}  // namespace nova::test
