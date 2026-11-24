// SOLUTION of exercise 7: write real unit tests against the controller (lesson 7).
//
// The Rig below is a small copy of the one in src/nova_motor_core/test/test_controller.cpp:
// the real nova_robot.yaml, simulated motors (FakeBus) and a real nova::Controller, ticked by
// hand at 200 Hz. Nothing here touches CAN.
//
// TODO 1  ActionTimeoutGoesToDamp: arm, send actions for a while, then STOP sending.
//         Check: still ACTIVE after 50 ms, DAMP after 150 ms, and the last event mentions "no action".
// TODO 2  TimeoutCanHoldInstead: set r.cfg.safety.on_action_timeout = nova::TimeoutAction::Hold,
//         r.make(), same scenario -> the robot must end in STANDBY (holding), not DAMP.
// TODO 3  (your idea) e.g. "a knee target far outside the range in a bench (limited) config is
//         clamped": act 9.0 rad for 2 s, check target == the knee's max limit.
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "fake_bus.hpp"
#include "nova_motor_core/controller.hpp"

using namespace nova;
using namespace nova::test;
using namespace std::chrono_literals;

namespace {
struct Rig {
  RobotConfig cfg;
  FakeBus left{"can1"}, right{"can0"};
  std::unique_ptr<Controller> ctl;
  TimePoint t = TimePoint{} + 1000s;
  Rig() {
    cfg = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
    for (auto& b : cfg.buses) b.enabled = true;
    for (auto& m : cfg.motors) {
      m.has_raw_range = false;
      m.enabled = true;
      m.joint.default_pos = 0.0;
    }
    for (auto& a : cfg.ankles) a.pitch.default_pos = a.roll.default_pos = 0.0;
    cfg.safety.policy_targets = TargetMode::Limited;
    for (const auto& m : cfg.motors)
      (m.bus == "left_leg" ? left : right).add(m.id, m.model, m.role == MotorRole::Ankle ? 1.57 : 0.2);
    make();
  }
  void make() {
    std::vector<CanTransport*> tr;
    for (const auto& b : cfg.buses) tr.push_back(b.name == "left_leg" ? static_cast<CanTransport*>(&left) : &right);
    ctl = std::make_unique<Controller>(cfg, tr, Calibration{}, std::map<std::string, PrismaticState>{});
  }
  void run(int n) {
    for (int i = 0; i < n; ++i) { left.step(0.005); right.step(0.005); ctl->tick(t); t += 5ms; }
  }
  CommandResult cmd(Command c) { auto f = ctl->request(c, {}); run(1); return f.get(); }
  RobotMode mode() { return ctl->snapshot().mode; }
  void act(const std::string& n, double v) { ctl->submitActions({n}, {v}); }
  void toActive() {       // calibrate here, enable, soft start, arm
    run(20);
    ASSERT_TRUE(cmd(Command::CalibrateZero).ok);
    ASSERT_TRUE(cmd(Command::Enable).ok);
    run(40);
    run(static_cast<int>((cfg.safety.soft_start_s + 0.5) * 200));
    ASSERT_EQ(mode(), RobotMode::Standby) << ctl->snapshot().last_event;
    ASSERT_TRUE(cmd(Command::Arm).ok);
  }
};
}  // namespace

TEST(Learning, RigWorks) {   // already done for you: run this first
  Rig r;
  r.toActive();
  EXPECT_EQ(r.mode(), RobotMode::Active);
}

TEST(Learning, ActionTimeoutGoesToDamp) {
  Rig r;
  r.toActive();
  for (int i = 0; i < 100; ++i) {           // the policy runs for 0.5 s at 50 Hz
    if (i % 4 == 0) r.act("right_knee_pitch", 0.0);
    r.run(1);
  }
  r.run(10);                                // 50 ms of silence: still fine (limit 100 ms)
  EXPECT_EQ(r.mode(), RobotMode::Active);
  r.run(20);                                // now 150 ms of silence
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  EXPECT_NE(r.ctl->snapshot().last_event.find("no action"), std::string::npos)
      << r.ctl->snapshot().last_event;
}

TEST(Learning, TimeoutCanHoldInstead) {
  Rig r;
  r.cfg.safety.on_action_timeout = TimeoutAction::Hold;
  r.make();
  r.toActive();
  r.act("right_knee_pitch", 0.0);
  r.run(40);                                // 200 ms of silence
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
}

TEST(Learning, BenchConfigClampsAFarTarget) {
  Rig r;
  r.toActive();
  for (int i = 0; i < 400; ++i) {
    if (i % 4 == 0) r.act("right_knee_pitch", 9.0);
    r.run(1);
  }
  const auto& knee = r.cfg.motors[r.cfg.findMotor("right_knee_pitch")].joint;
  double target = NAN;
  for (const auto& j : r.ctl->snapshot().joints)
    if (j.name == "right_knee_pitch") target = j.target;
  EXPECT_NEAR(target, knee.max, 1e-6);
}
