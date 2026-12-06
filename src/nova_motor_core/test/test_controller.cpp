// End-to-end tests of the controller against simulated RobStride motors (no hardware).
#include <functional>
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>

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

  explicit Rig(Calibration cal = {}, std::map<std::string, PrismaticState> ps = {},
               double revolute_x0 = 0.2) {
    cfg = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
    for (auto& b : cfg.buses) b.enabled = true;  // simulate both legs
    for (auto& m : cfg.motors) {
      m.has_raw_range = false;  // the real robot's ranges: own tests below
      m.enabled = true;         // whatever is switched off on the real robot today
      m.joint.default_pos = 0.0;  // simple pose for the generic tests (sim pose: own tests)
    }
    for (auto& a : cfg.ankles) a.pitch.default_pos = a.roll.default_pos = 0.0;
    cfg.safety.policy_targets = TargetMode::Limited;  // ramp tests; passthrough has its own tests
    for (const auto& m : cfg.motors) {
      FakeBus& bus = m.bus == "left_leg" ? left : right;
      double x0 = revolute_x0;
      if (m.role == MotorRole::Ankle) x0 = 1.57;
      if (m.role == MotorRole::Prismatic) x0 = 0.1;
      bus.add(m.id, m.model, x0);
    }
    make(std::move(cal), std::move(ps));
  }
  void make(Calibration cal, std::map<std::string, PrismaticState> ps) {
    // a (re)start of the node: old frames are gone and real time has passed
    left.clearRx();
    right.clearRx();
    t += 1s;
    std::vector<CanTransport*> tr;
    for (const auto& b : cfg.buses) tr.push_back(b.name == "left_leg" ? static_cast<CanTransport*>(&left) : &right);
    ctl = std::make_unique<Controller>(cfg, tr, std::move(cal), std::move(ps));
  }
  void run(int n) {
    for (int i = 0; i < n; ++i) {
      left.step(0.005);
      right.step(0.005);
      ctl->tick(t);
      t += 5ms;
    }
  }
  void runS(double s) { run(static_cast<int>(s * 200)); }
  CommandResult cmd(Command c, std::vector<std::string> names = {}) {
    auto f = ctl->request(c, std::move(names));
    run(1);
    return f.get();
  }
  RobotMode mode() { return ctl->snapshot().mode; }
  const JointSnapshot joint(const std::string& n) {
    for (const auto& j : ctl->snapshot().joints)
      if (j.name == n) return j;
    ADD_FAILURE() << "no joint " << n;
    return {};
  }
  const MotorSnapshot motor(const std::string& n) {
    for (const auto& m : ctl->snapshot().motors)
      if (m.name == n) return m;
    ADD_FAILURE() << "no motor " << n;
    return {};
  }
  void act(const std::string& n, double v) { ctl->submitActions({n}, {v}); }
  void toStandby() {
    run(20);
    auto r = cmd(Command::CalibrateZero);
    ASSERT_TRUE(r.ok) << r.message;
    run(5);
    r = cmd(Command::Enable);
    ASSERT_TRUE(r.ok) << r.message;
    run(40);
    ASSERT_EQ(mode(), RobotMode::SoftStart) << ctl->snapshot().last_event;
    runS(cfg.safety.soft_start_s + 0.2);
    ASSERT_EQ(mode(), RobotMode::Standby) << ctl->snapshot().last_event;
  }
};

}  // namespace

TEST(Config, ExampleConfigIsValid) {
  const RobotConfig c = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
  EXPECT_EQ(c.motors.size(), 16u);
  EXPECT_EQ(c.ankles.size(), 2u);
  EXPECT_EQ(c.observation_order.size(), 16u);
  EXPECT_EQ(c.motors[c.findMotor("right_upperleg_prismatic")].id, 12);
  EXPECT_EQ(c.motors[c.findMotor("right_upperleg_prismatic")].sign, 1);  // grows turning POSITIVE (bench 2026-11-23)
}

TEST(Config, RejectsBrokenFile) {
  const std::string p = "/tmp/nova_bad_config_test.yaml";
  {
    std::ofstream o(p);
    o << "robot: {rate_hz: 200, motor_native_positive: ccw, state_dir: /tmp, calibration_file: /tmp/c.yaml}\n"
         "buses: {a: {interface: can0, enabled: true}}\n"
         "safety: {}\n"
         "motors:\n"
         "  m1: {bus: a, id: 1, model: RS04, role: revolute, positive_direction: ccw, torque_limit: 500,"
         " joint: {min: -1, max: 1, default: 0, kp: 1, kd: 1, max_rate: 1, damping_kd: 1}}\n";
  }
  EXPECT_THROW(loadRobotConfig(p), std::runtime_error);  // torque_limit above RS04 peak
  std::remove(p.c_str());
}

TEST(Controller, RefusesToEnableUncalibrated) {
  Rig r;
  r.run(20);
  const auto res = r.cmd(Command::Enable);
  EXPECT_FALSE(res.ok);
  EXPECT_NE(res.message.find("not calibrated"), std::string::npos) << res.message;
  EXPECT_EQ(r.mode(), RobotMode::Disabled);
}

TEST(Controller, EnableWritesMotorParametersAndSoftStarts) {
  Rig r;
  r.toStandby();
  // motor-side settings really written and verified
  const auto& knee = r.right.motor(13);
  EXPECT_EQ(knee.run_mode, 0);
  EXPECT_EQ(knee.can_timeout, 4000u);  // 200 ms * 20000/s
  EXPECT_FLOAT_EQ(knee.limit_torque, 120.0f);  // RS04 cap used by the sim
  EXPECT_EQ(knee.mode, kModeRun);
  // calibrated at x=0.2 -> default 0 -> joint at 0, motor moved back to x=0.2
  EXPECT_NEAR(r.joint("right_knee_pitch").position, 0.0, 0.05);
  EXPECT_NEAR(knee.x, 0.2, 0.05);
}

TEST(Controller, RateLimitClampAndActionTimeout) {
  Rig r;
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  ASSERT_EQ(r.mode(), RobotMode::Active);
  // 0 -> 1.0 rad request: the target speeds up at max_accel up to max_rate (no step)
  const auto& kp = r.cfg.motors[r.cfg.findMotor("right_knee_pitch")].joint;
  for (int i = 0; i < 20; ++i) {
    r.act("right_knee_pitch", 1.0);
    r.run(1);
  }
  const double ta = kp.max_rate / kp.max_accel, T = 0.1;
  const double expect = T <= ta ? 0.5 * kp.max_accel * T * T
                                : 0.5 * kp.max_accel * ta * ta + kp.max_rate * (T - ta);
  EXPECT_NEAR(r.joint("right_knee_pitch").target, expect, 0.03);
  EXPECT_LT(r.joint("right_knee_pitch").target, 20 * kp.max_rate * 0.005);  // slower than a plain rate cap
  // out-of-range request is clamped to the joint range
  for (int i = 0; i < 200; ++i) {
    r.act("right_knee_pitch", 5.0);
    r.run(1);
  }
  EXPECT_NEAR(r.joint("right_knee_pitch").target, 2.09, 1e-9);
  // the policy stops -> DAMP after action_timeout_ms
  r.run(30);
  EXPECT_EQ(r.mode(), RobotMode::Damp);
}

TEST(Controller, StaleActionsAreNotAppliedOnArm) {
  Rig r;
  r.toStandby();
  r.act("right_knee_pitch", 1.5);  // sent while STANDBY -> ignored
  r.run(2);
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  r.run(10);
  EXPECT_NEAR(r.joint("right_knee_pitch").target, 0.0, 1e-9);
}

TEST(Controller, MotorFaultGoesToDampAndRevivesIntoDamping) {
  Rig r;
  r.toStandby();
  r.right.motor(13).faults = fault::kOvertemperature;
  r.run(3);
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  EXPECT_FALSE(r.motor("right_knee_pitch").enabled);
  r.right.motor(13).faults = 0;  // condition goes away; the revive clears the latched flag
  r.runS(2.5);
  EXPECT_TRUE(r.motor("right_knee_pitch").enabled);
  EXPECT_EQ(r.mode(), RobotMode::Damp);  // never back to stiff control by itself
  EXPECT_EQ(r.right.motor(13).kp, 0.0f);
}

TEST(Controller, PowerCutDisablesAndStaysDisabled) {
  Rig r;
  r.toStandby();
  for (uint8_t id = 1; id <= 8; ++id) r.left.motor(id).powered = false;
  for (uint8_t id = 9; id <= 16; ++id) r.right.motor(id).powered = false;
  r.run(30);
  EXPECT_EQ(r.mode(), RobotMode::Disabled);
  for (uint8_t id = 1; id <= 8; ++id) {
    r.left.motor(id).powered = true;
    r.left.motor(id).powerOn();
  }
  for (uint8_t id = 9; id <= 16; ++id) {
    r.right.motor(id).powered = true;
    r.right.motor(id).powerOn();
  }
  r.runS(3.0);
  EXPECT_EQ(r.mode(), RobotMode::Disabled);
  for (const auto& m : r.ctl->snapshot().motors) EXPECT_FALSE(m.enabled) << m.name;
  EXPECT_EQ(r.right.motor(13).mode, kModeReset);
}

TEST(Controller, SingleMotorLossGoesToDampNotRevived) {
  Rig r;
  r.toStandby();
  r.right.motor(11).powered = false;
  r.run(20);
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  r.right.motor(11).powered = true;
  r.right.motor(11).powerOn();
  r.runS(5.0);
  EXPECT_FALSE(r.motor("right_hip_yaw").enabled);  // lost motors are not auto-revived
}

TEST(Controller, RevoluteTurnIsResolvedFromPowerOnFrame) {
  // Joint at -0.5 rad: the motor reports 2pi-0.5 after power-on. The controller must see -0.5
  // and must NOT spin the joint a full turn when it soft-starts to 0.
  Calibration cal;
  RobotConfig tmp = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
  for (const auto& m : tmp.motors)
    if (m.role != MotorRole::Prismatic) cal.zero_offset[m.name] = 0.0;
  Rig r(cal, {}, -0.5);
  // ankle motors in this rig sit at 1.57 with zero 0 -> out of range; put them at 0
  for (uint8_t id : {7, 8}) { r.left.motor(id).x = 0; r.left.motor(id).powerOn(); }
  for (uint8_t id : {15, 16}) { r.right.motor(id).x = 0; r.right.motor(id).powerOn(); }
  r.run(20);
  EXPECT_NEAR(r.right.motor(9).reported(), 2 * M_PI - 0.5, 1e-3);
  EXPECT_NEAR(r.joint("right_hip_pitch").position, -0.5, 1e-3);
  ASSERT_TRUE(r.cmd(Command::Enable).ok);
  r.runS(1.5 * 0.5 / r.cfg.safety.soft_start_max_rate + 1.0);  // 0.5 rad at the soft start speed cap
  ASSERT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
  EXPECT_NEAR(r.right.motor(9).x, 0.0, 0.05);  // went to 0, not to 2pi
}

TEST(Controller, PrismaticZeroIgnoresSpeedNoiseButRefusesRealMotion) {
  Rig r;  // bench 2026-11-23: still, disabled RS00 read +-0.05..0.14 rad/s -> zero was refused
  const std::string P = "right_lowerleg_prismatic";
  r.right.motor(14).v_report_offset = 0.14;
  r.run(20);
  auto res = r.cmd(Command::PrismaticSetZero, {P});
  EXPECT_TRUE(res.ok) << res.message;
  r.right.motor(14).v_report_offset = 1.0;  // really turning (~1.3 mm/s)
  r.run(20);
  res = r.cmd(Command::PrismaticSetZero, {P});
  EXPECT_FALSE(res.ok);
  EXPECT_NE(res.message.find("is moving"), std::string::npos) << res.message;
}

TEST(Controller, PrismaticMultiTurnAndPersistence) {
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  // unhomed: targets ignored
  r.act(P, 10.0);
  r.runS(1.0);
  EXPECT_FALSE(r.joint(P).valid);
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  // 0 -> 80 mm = 10 motor turns, crosses the +-4pi feedback loop several times
  for (int i = 0; i < 200 * 25; ++i) {
    if (i % 4 == 0) r.act(P, 80.0);
    r.run(1);
  }
  EXPECT_NEAR(r.joint(P).position, 80.0, 0.2);
  EXPECT_GT(r.right.motor(12).x, -0.1 + 9.5 * 2 * M_PI);  // grew by turning POSITIVE (right leg, bench 2026-11-23)
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;

  // "reboot": save state, power-cycle the motors (frame resets to 0..2pi), new controller
  const auto snap = r.ctl->snapshot();
  ASSERT_TRUE(snap.prismatic.at(P).homed);
  Calibration cal;
  for (const auto& m : r.cfg.motors)
    if (m.role != MotorRole::Prismatic) cal.zero_offset[m.name] = 0.0;
  r.ctl->stopAllMotors();
  for (uint8_t id = 9; id <= 16; ++id) r.right.motor(id).powerOn();
  for (uint8_t id = 1; id <= 8; ++id) r.left.motor(id).powerOn();
  r.make(cal, snap.prismatic);
  r.run(20);
  EXPECT_TRUE(r.joint(P).valid);
  EXPECT_NEAR(r.joint(P).position, 80.0, 0.2);
}

TEST(Controller, PrismaticThreeTurnsSurvivesPowerOffAndSoftStartReturnsItToZero) {
  // JP's bench plan 2026-11-23: 24 mm = 3 turns, power off, restart -> must know it is at 24
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  for (int i = 0; i < 200 * 8; ++i) {
    if (i % 4 == 0) r.act(P, 24.0);
    r.run(1);
  }
  ASSERT_NEAR(r.joint(P).position, 24.0, 0.1);
  auto st = r.ctl->snapshot().prismatic;
  r.ctl->stopAllMotors();
  for (uint8_t id = 9; id <= 16; ++id) r.right.motor(id).powerOn();  // frame back to 0..2pi
  for (uint8_t id = 1; id <= 8; ++id) r.left.motor(id).powerOn();
  Calibration cal;
  for (const auto& m : r.cfg.motors)
    if (m.role != MotorRole::Prismatic) cal.zero_offset[m.name] = m.role == MotorRole::Ankle ? 1.57 : 0.2;
  r.make(cal, st);
  r.run(20);
  ASSERT_TRUE(r.joint(P).valid);
  EXPECT_NEAR(r.joint(P).position, 24.0, 0.1);  // 3 turns remembered, not 0
  ASSERT_TRUE(r.cmd(Command::Enable).ok) << r.ctl->snapshot().last_event;
  r.runS(12.0);                                 // soft start: the leadscrew goes home at its speed
  EXPECT_NE(r.mode(), RobotMode::Damp) << r.ctl->snapshot().last_event;
  EXPECT_NEAR(r.joint(P).position, 0.0, 0.1);
}

TEST(Controller, PrismaticStuckJustShortOfTargetCountsAsArrived) {
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  for (int i = 0; i < 200 * 4; ++i) {
    if (i % 4 == 0) r.act(P, 5.0);
    r.run(1);
  }
  ASSERT_NEAR(r.joint(P).position, 5.0, 0.1);
  // back to 0, but friction holds it 0.16 mm short (bench 2026-11-23)
  for (int i = 0; i < 200 * 6; ++i) {
    if (i % 4 == 0) r.act(P, 0.0);
    if (r.joint(P).position < 0.16) r.right.motor(12).stuck = true;
    r.run(1);
  }
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
  EXPECT_NEAR(r.joint(P).position, 0.16, 0.06);
  // a new target drives it again
  r.right.motor(12).stuck = false;
  for (int i = 0; i < 200 * 2; ++i) {
    if (i % 4 == 0) r.act(P, 2.0);
    r.run(1);
  }
  EXPECT_NEAR(r.joint(P).position, 2.0, 0.1);
}

TEST(Controller, JammedLeadscrewHoldsAndTheRobotKeepsRunning) {
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  r.right.motor(12).stuck = true;  // jammed: told to go 5 mm, does not move
  r.ctl->drainEvents();
  for (int i = 0; i < 200 * 3; ++i) {
    if (i % 4 == 0) r.act(P, 5.0);
    r.run(1);
  }
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;  // NOT damp
  bool warned = false;
  for (const auto& e : r.ctl->drainEvents()) warned |= e.find("jammed") != std::string::npos;
  EXPECT_TRUE(warned);
  EXPECT_NEAR(r.right.motor(12).v_cmd, 0.0f, 0.01);  // not pushing any more (0 after 16-bit encoding)
  // freed, and a clearly different target: it moves again
  r.right.motor(12).stuck = false;
  for (int i = 0; i < 200 * 3; ++i) {
    if (i % 4 == 0) r.act(P, 8.0);
    r.run(1);
  }
  EXPECT_NEAR(r.joint(P).position, 8.0, 0.1);
}

TEST(Controller, OverloadedLeadscrewIsSlowButNeverFaults) {
  // bench 2026-11-23: loaded upper screw moved at ~1 mm/s for a 15 mm/s request -> was DAMP
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  auto& mot = r.right.motor(12);
  r.ctl->drainEvents();
  bool warned = false;
  for (int i = 0; i < 200 * 12; ++i) {
    // a load that leaves only a little of the 2 Nm cap for moving (opposes extension)
    mot.ext_torque = -0.97 * mot.limit_torque * (r.cfg.motors[r.cfg.findMotor(P)].sign);
    if (i % 4 == 0) r.act(P, 10.0);
    r.run(1);
    for (const auto& e : r.ctl->drainEvents()) warned |= e.find("overloaded") != std::string::npos;
  }
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
  EXPECT_TRUE(warned);
  EXPECT_GT(r.joint(P).position, 2.0);  // it kept going, slowly
}

TEST(Controller, PolicyJumpIsFollowedWithLimitedSpeedAndAccelerationAndNoOvershoot) {
  // JP 2026-11-23: "policy lags, then publishes 0.1 and then 90 deg" must not be a step
  Rig r;
  // this test is about the TARGET ramp; with the sim's kd 18 the real joint lags a 5 rad/s ramp
  // by ~1.2 rad, which the lag fault would (rightly) catch
  for (auto& m : r.cfg.motors) m.joint.max_tracking_error = 0.0;
  r.make({}, {});
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  const std::string J = "right_hip_pitch";
  const auto& jp = r.cfg.motors[r.cfg.findMotor(J)].joint;
  for (int i = 0; i < 40; ++i) {  // steady policy at 0.1
    if (i % 4 == 0) { r.act(J, 0.1); for (const auto& n : {"right_hip_roll", "right_hip_yaw", "right_knee_pitch"}) r.act(n, 0.0); }
    r.run(1);
  }
  double last_t = r.joint(J).target, last_v = 0, peak_v = 0, peak_a = 0, highest = -9;
  r.ctl->drainEvents();
  for (int i = 0; i < 200 * 2; ++i) {
    if (i % 4 == 0) r.act(J, 1.5);  // the jump, then held there
    r.run(1);
    const double t = r.joint(J).target, v = (t - last_t) / 0.005;
    peak_v = std::max(peak_v, std::abs(v));
    peak_a = std::max(peak_a, std::abs(v - last_v) / 0.005);
    highest = std::max(highest, t);
    last_t = t;
    last_v = v;
  }
  EXPECT_EQ(r.mode(), RobotMode::Active) << r.ctl->snapshot().last_event;
  EXPECT_LE(peak_v, jp.max_rate * 1.001);
  EXPECT_LE(peak_a, jp.max_accel * 1.15);  // the last tick stops exactly on the goal
  EXPECT_LE(highest, 1.5 + 1e-9);                  // never past the request
  EXPECT_NEAR(r.joint(J).target, 1.5, 1e-9);
  bool warned = false;
  for (const auto& e : r.ctl->drainEvents()) warned |= e.find("target jumped") != std::string::npos;
  EXPECT_TRUE(warned);
}

TEST(Controller, PrismaticFollowsAMovingTargetWithoutLagAndStepsWithoutOvershoot) {
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  // policy-like: a target moving at 20 mm/s, sent at 50 Hz
  double worst = 0;
  for (int i = 0; i < 200 * 3; ++i) {  // starts 5 mm away: ~1 s to catch up, then measured
    const double t = 5.0 + 20.0 * i * 0.005;
    if (i % 4 == 0) r.act(P, t);
    r.run(1);
    if (i > 300) worst = std::max(worst, std::abs(t - r.joint(P).position));
  }
  EXPECT_LT(worst, 1.0) << "lag behind a 20 mm/s target";
  // a long step: no overshoot
  double highest = 0;
  for (int i = 0; i < 200 * 5; ++i) {
    if (i % 4 == 0) r.act(P, 70.0);
    r.run(1);
    highest = std::max(highest, r.joint(P).position);
  }
  EXPECT_NEAR(r.joint(P).position, 70.0, 0.1);
  EXPECT_LE(highest, 70.0 + 0.25);  // sim screw has no friction: the motor coasts ~0.2 mm while braking
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
}

TEST(Controller, PrismaticMovedWhileOffBecomesUnhomed) {
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  auto st = r.ctl->snapshot().prismatic;
  r.ctl->stopAllMotors();
  r.right.motor(12).x += 2.0;  // someone turned it by hand ~1/3 turn while unpowered
  r.right.motor(12).powerOn();
  r.make({}, st);
  r.run(20);
  EXPECT_FALSE(r.joint(P).valid);
}

TEST(Controller, PrismaticBogusFirstReadingAfterPowerCutIsRechecked) {
  // bench 2026-11-23: after an e-stop the first reading was 0, the real angle came 12 ms later
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  for (int i = 0; i < 200 * 3; ++i) {
    if (i % 4 == 0) r.act(P, 3.5);
    r.run(1);
  }
  ASSERT_NEAR(r.joint(P).position, 3.5, 0.2);
  auto st = r.ctl->snapshot().prismatic;
  r.ctl->stopAllMotors();
  for (uint8_t id = 9; id <= 16; ++id) r.right.motor(id).powerOn();
  r.right.motor(12).pos_report_override = 0.0;  // bogus
  r.make({}, st);
  r.run(20);
  EXPECT_FALSE(r.joint(P).valid);               // mismatch -> UNHOMED for now
  r.right.motor(12).pos_report_override = NAN;  // the real angle arrives: a jump
  r.run(20);
  EXPECT_TRUE(r.joint(P).valid) << r.ctl->snapshot().last_event;
  EXPECT_NEAR(r.joint(P).position, 3.5, 0.2);
}

namespace {
void powerCycle(Rig& r) {
  r.ctl->stopAllMotors();
  for (uint8_t id = 9; id <= 16; ++id) r.right.motor(id).powerOn();  // frame back to 0..2pi
  for (uint8_t id = 1; id <= 8; ++id) r.left.motor(id).powerOn();
}
const MotorConfig& motorCfg(const Rig& r, const std::string& name) {
  for (const auto& m : r.cfg.motors)
    if (m.name == name) return m;
  throw std::runtime_error(name);
}
}  // namespace

TEST(Controller, PrismaticSavedWhileMovingIsNotTrustedAtTheNextStart) {
  // JP 2026-12-06: a crash / power cut during a leadscrew move leaves a stale saved angle that may
  // be whole turns off -> the next start must not guess: UNHOMED.
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  ASSERT_TRUE(r.ctl->snapshot().prismatic.at(P).still);
  for (int i = 0; i < 200; ++i) {   // 1 s into a 40 mm move
    if (i % 4 == 0) r.act(P, 40.0);
    r.run(1);
  }
  const auto moving = r.ctl->snapshot().prismatic;
  ASSERT_FALSE(moving.at(P).still);           // the save file says "moving" during the move
  for (int i = 0; i < 200 * 6; ++i) {
    if (i % 4 == 0) r.act(P, 40.0);
    r.run(1);
  }
  ASSERT_NEAR(r.joint(P).position, 40.0, 0.2);
  EXPECT_TRUE(r.ctl->snapshot().prismatic.at(P).still);   // stopped: trusted again

  // restart from the state saved mid-move
  powerCycle(r);
  r.make({}, moving);
  r.run(20);
  EXPECT_FALSE(r.joint(P).valid);
  EXPECT_FALSE(r.ctl->snapshot().prismatic.at(P).homed);
}

TEST(Controller, PrismaticStateSavedStillAfterAMoveIsTrusted) {
  Rig r;
  r.toStandby();
  const std::string P = "right_lowerleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  for (int i = 0; i < 200 * 8; ++i) {
    if (i % 4 == 0) r.act(P, 30.0);
    r.run(1);
  }
  const auto st = r.ctl->snapshot().prismatic;
  ASSERT_TRUE(st.at(P).still);
  powerCycle(r);
  r.make({}, st);
  r.run(20);
  ASSERT_TRUE(r.joint(P).valid);
  EXPECT_NEAR(r.joint(P).position, 30.0, 0.2);
}

TEST(Controller, PrismaticPositionSetByHandPicksTheNearestTurn) {
  // tools/leadscrew_set.py: JP measures ~26 mm with a ruler; the screw is really at 24 mm. 2 mm =
  // 1.57 rad is too far for the normal 0.6 rad check, but it picks the right turn; the motor's
  // angle gives the exact position.
  Rig r;
  r.toStandby();
  const std::string P = "right_upperleg_prismatic";
  ASSERT_TRUE(r.cmd(Command::PrismaticSetZero, {P}).ok);
  for (int i = 0; i < 200 * 8; ++i) {
    if (i % 4 == 0) r.act(P, 24.0);
    r.run(1);
  }
  ASSERT_NEAR(r.joint(P).position, 24.0, 0.1);
  auto st = r.ctl->snapshot().prismatic;
  const auto& mc = motorCfg(r, P);
  for (const double typed : {26.0, 21.5}) {      // up to half a turn (4 mm) either way
    auto s = st;
    s.at(P).theta_abs = s.at(P).zero_theta + mc.sign * typed / mc.prismatic.lead_mm * 2 * M_PI;
    s.at(P).manual = true;
    s.at(P).still = true;
    powerCycle(r);
    r.make({}, s);
    r.run(20);
    ASSERT_TRUE(r.joint(P).valid) << typed;
    EXPECT_NEAR(r.joint(P).position, 24.0, 0.1) << typed;
    EXPECT_FALSE(r.ctl->snapshot().prismatic.at(P).manual);   // used once, then cleared
  }
  // the same 26 mm WITHOUT the manual flag: too far for the normal check -> UNHOMED
  auto s = st;
  s.at(P).theta_abs = s.at(P).zero_theta + mc.sign * 26.0 / mc.prismatic.lead_mm * 2 * M_PI;
  powerCycle(r);
  r.make({}, s);
  r.run(20);
  EXPECT_FALSE(r.joint(P).valid);
}

TEST(Config, PrismaticStateFileKeepsStillAndManualAndReadsOldFiles) {
  const std::string dir = ::testing::TempDir();
  const std::string path = dir + "/nova_pris_test.yaml";
  std::map<std::string, PrismaticState> s;
  s["a"] = PrismaticState{1.5, 0.5, true, false, true};
  std::string err;
  ASSERT_TRUE(savePrismaticStates(path, s, err)) << err;
  auto back = loadPrismaticStates(path);
  EXPECT_FALSE(back.at("a").still);
  EXPECT_TRUE(back.at("a").manual);
  {   // a file from before 2026-12-06 (no still / manual): trusted, not manual
    std::ofstream f(path);
    f << "prismatic:\n  a: {theta_abs: 1.5, zero_theta: 0.5, homed: true}\n";
  }
  back = loadPrismaticStates(path);
  EXPECT_TRUE(back.at("a").still);
  EXPECT_FALSE(back.at("a").manual);
}

TEST(Controller, StuckCanTxIsReportedWithTheFix) {
  // bench 2026-11-23: after an e-stop the CAN driver hung; the node only said "offline"
  Rig r;
  r.run(20);
  r.right.tx_jam = true;
  r.runS(1.5);
  const auto res = r.cmd(Command::Enable);
  EXPECT_FALSE(res.ok);
  EXPECT_NE(res.message.find("nothing sent on its bus"), std::string::npos) << res.message;
  EXPECT_NE(res.message.find("reboot the Pi"), std::string::npos) << res.message;
  bool warned = false;
  for (const auto& e : r.ctl->drainEvents()) warned |= e.find("CAN TX stuck") != std::string::npos;
  EXPECT_TRUE(warned);
  r.right.tx_jam = false;
  r.runS(1.0);
  bool again = false;
  for (const auto& e : r.ctl->drainEvents()) again |= e.find("sending again") != std::string::npos;
  EXPECT_TRUE(again);
}

// ---- CAN watchdog (bench 2026-12-02: "CAN TX stuck ... driver crashed?" when the real cause was
// an error-passive bus from an earlier run that a newly opened socket never heard about) ----
namespace {
int countEvents(Rig& r, const std::string& needle, std::vector<std::string>* all = nullptr) {
  int n = 0;
  for (const auto& e : r.ctl->drainEvents()) {
    if (all) all->push_back(e);
    n += e.find(needle) != std::string::npos;
  }
  return n;
}
}  // namespace

TEST(CanWatchdog, ClassifiesWhyABusIsStuck) {
  BusStats s;
  s.open = true;
  EXPECT_EQ(classifyStuck(s), StuckCause::None);
  s.tx_stuck_s = 2.0;
  EXPECT_EQ(classifyStuck(s), StuckCause::Unknown);  // kernel state not read
  s.ctrl_state = 2;                                   // error-passive
  EXPECT_EQ(classifyStuck(s), StuckCause::NoAck);
  s.ctrl_state = 1;                                   // warning
  EXPECT_EQ(classifyStuck(s), StuckCause::NoAck);
  s.ctrl_state = 3;
  EXPECT_EQ(classifyStuck(s), StuckCause::BusOff);
  s.ctrl_state = 0;                                   // active, no errors, nothing goes out
  EXPECT_EQ(classifyStuck(s), StuckCause::DriverHung);
  s.berr_tx = 120;
  EXPECT_EQ(classifyStuck(s), StuckCause::NoAck);
  s.ctrl_state = 4;
  EXPECT_EQ(classifyStuck(s), StuckCause::NotOpen);
  s.ctrl_state = 0;
  s.berr_tx = 0;
  s.bus_off = true;  // a stale error frame must not beat the kernel's current state
  EXPECT_EQ(classifyStuck(s), StuckCause::DriverHung);
  s.ctrl_state = -1;
  EXPECT_EQ(classifyStuck(s), StuckCause::BusOff);
  s.open = false;
  EXPECT_EQ(classifyStuck(s), StuckCause::NotOpen);
}

TEST(CanWatchdog, KernelStateReaderRejectsNonCanInterfaces) {
  int st = -1;
  uint16_t tx = 0, rx = 0;
  EXPECT_FALSE(readKernelCanState("lo", st, tx, rx));  // exists, but has no CAN state
  EXPECT_FALSE(readKernelCanState("nova_no_such_if", st, tx, rx));
}

TEST(CanWatchdog, FailedSendsOfAnyKindCountAsStuck) {
  // a reset gives ENETDOWN (tx_errors), not a full queue: must not look like "sending again"
  BusStats s;
  TxProgress p;
  const auto t0 = std::chrono::steady_clock::now();
  p.update(s, t0);
  for (int i = 1; i <= 10; ++i) {
    ++(i % 2 ? s.tx_dropped : s.tx_errors);
    p.update(s, t0 + std::chrono::milliseconds(100 * i));
  }
  EXPECT_NEAR(s.tx_stuck_s, 1.0, 1e-6);
}

TEST(CanWatchdog, NoAckSaysPowerAndResetsOnlyOnce) {
  Rig r;
  r.run(20);
  r.right.tx_jam = true;
  r.right.kernel_state = 2;
  r.right.kernel_berr_tx = 128;
  r.runS(1.5);
  std::vector<std::string> ev;
  EXPECT_EQ(countEvents(r, "no motor acknowledges", &ev), 1);
  r.runS(60.0);
  EXPECT_EQ(r.right.resets_requested, 1);  // one flush of stale frames, no reset loop
  EXPECT_EQ(countEvents(r, "ERROR"), 0);
}

TEST(CanWatchdog, HungDriverIsResetAndTheBusComesBack) {
  Rig r;
  r.run(20);
  r.right.tx_jam = true;
  r.right.kernel_state = 0;
  r.runS(1.5);
  EXPECT_EQ(countEvents(r, "driver hung"), 1);
  EXPECT_EQ(r.right.resets_requested, 0);  // gives the kernel 2 s first
  r.runS(1.5);
  EXPECT_EQ(r.right.resets_requested, 1);
  r.runS(1.0);
  EXPECT_EQ(countEvents(r, "sending again (after 1 watchdog reset(s))"), 1);
}

TEST(CanWatchdog, GivesUpAfterThreeResetsAndSaysReboot) {
  Rig r;
  r.run(20);
  r.right.tx_jam = true;
  r.right.kernel_state = 0;
  r.right.reset_fixes = false;
  r.runS(90.0);
  EXPECT_EQ(r.right.resets_requested, 3);
  EXPECT_EQ(countEvents(r, "still stuck after 3 watchdog resets - reboot the Pi"), 1);
}

TEST(CanWatchdog, MissingServiceIsReportedOnceNotSpammed) {
  Rig r;
  r.run(20);
  r.right.tx_jam = true;
  r.right.kernel_state = 0;
  r.right.reset_supported = false;
  r.runS(60.0);
  EXPECT_EQ(countEvents(r, "watchdog service not running"), 1);
}

TEST(Controller, AnotherProgramOnTheBusIsDetected) {
  Rig r;
  r.toStandby();
  // another host sends an MIT command to motor 13 (e.g. the old node started by accident)
  r.right.inject(makeMit(13, modelSpec(Model::RS04), 0, 0, 10, 1, 0));
  r.run(2);
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  const auto res = r.cmd(Command::Enable);
  EXPECT_FALSE(res.ok);
  EXPECT_NE(res.message.find("another program"), std::string::npos);
}

TEST(Controller, StatusExplainsProblems) {
  Rig r;
  r.run(20);
  EXPECT_EQ(r.motor("right_knee_pitch").status, "uncalibrated");
  r.right.motor(14).powered = false;
  r.runS(1.0);
  EXPECT_EQ(r.motor("right_lowerleg_prismatic").status, "offline");
}

// ------------------------------------------------------------------ over-speed + black box

TEST(Controller, OverspeedFaultsToDamp) {
  Rig r;
  r.toStandby();
  // something drags the knee much harder than its torque cap (wrong direction / runaway)
  r.right.motor(13).ext_torque = r.right.motor(13).limit_torque + 20.0;  // beats the cap: accelerates
  r.run(10);  // 50 ms
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  const std::string ev = r.ctl->snapshot().last_event;
  EXPECT_TRUE(ev.find("right_knee_pitch moving at") != std::string::npos ||
              ev.find("maximum measurable speed") != std::string::npos) << ev;
}

TEST(Controller, OverspeedBelowMotorLimit) {
  Rig r;
  r.cfg.safety.joint_velocity_limit = 3.0;  // tighter than any motor limit
  r.make({}, {});
  r.toStandby();
  r.ctl->drainEvents();
  r.right.motor(13).ext_torque = 60.0;
  r.run(40);  // 200 ms
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  int overspeed = 0, fault_events = 0;
  for (const auto& e : r.ctl->drainEvents()) {
    if (e.find("STANDBY -> DAMP: FAULT: right_knee_pitch moving at") != std::string::npos) ++overspeed;
    if (e.find("FAULT") != std::string::npos) ++fault_events;
  }
  EXPECT_EQ(overspeed, 1);
  EXPECT_LE(fault_events, 3);  // a persisting fault is not repeated every tick
}

TEST(Controller, SlowMotionIsNotOverspeed) {
  Rig r;
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  for (int i = 0; i < 100; ++i) {  // 0 -> 1.0 rad at the 5 rad/s target cap
    r.act("right_knee_pitch", 1.0);
    r.run(4);
  }
  EXPECT_EQ(r.mode(), RobotMode::Active) << r.ctl->snapshot().last_event;
}

TEST(Controller, ExternalFaultGoesToDamp) {
  Rig r;
  r.toStandby();
  r.ctl->externalFault("fall detected");
  r.run(1);
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  EXPECT_NE(r.ctl->snapshot().last_event.find("external: fall detected"), std::string::npos);
}

TEST(BlackBox, CapturesTheFirstFaultWithHistory) {
  Rig r;
  r.toStandby();
  auto& bb = r.ctl->blackbox();
  EXPECT_FALSE(bb.ready());
  r.right.motor(13).faults = 0x04;  // first cause
  r.run(2);
  ASSERT_EQ(r.mode(), RobotMode::Damp);
  r.right.motor(9).faults = 0x04;   // a later problem must not replace the first cause
  r.runS(r.cfg.safety.blackbox_post_s + 0.1);
  ASSERT_TRUE(bb.ready());
  BlackBoxDump d;
  ASSERT_TRUE(bb.take(d));
  EXPECT_NE(d.reason.find("right_knee_pitch"), std::string::npos) << d.reason;
  EXPECT_NE(d.reason.find("STANDBY->DAMP"), std::string::npos) << d.reason;
  // full ring: blackbox_seconds of history, ending blackbox_post_s after the trigger
  EXPECT_EQ(d.rows.size(), static_cast<size_t>(r.cfg.safety.blackbox_seconds * r.cfg.rate_hz));
  ASSERT_EQ(d.columns[0], "t");
  ASSERT_EQ(d.columns[1], "mode");
  EXPECT_NE(d.rows.front()[1], static_cast<double>(RobotMode::Damp));  // history before the fault
  EXPECT_EQ(d.rows.back()[1], static_cast<double>(RobotMode::Damp));
  EXPECT_NEAR(d.rows.back()[0] - d.trigger_time, r.cfg.safety.blackbox_post_s, 0.02);
  for (size_t i = 1; i < d.rows.size(); ++i) ASSERT_GT(d.rows[i][0], d.rows[i - 1][0]);
  // recording resumed after take()
  EXPECT_FALSE(bb.ready());

  std::string path, err;
  const std::string dir = "/tmp/nova_bb_test";
  ASSERT_TRUE(writeBlackboxCsv(dir, d, {"config: test"}, path, err)) << err;
  std::ifstream in(path);
  std::string first;
  std::getline(in, first);
  EXPECT_EQ(first, "# NOVA black box");
  std::filesystem::remove_all(dir);
}

TEST(BlackBox, OperatorDumpKeepsTheModeAndDisableDoesNotDump) {
  Rig r;
  r.toStandby();
  auto& bb = r.ctl->blackbox();
  ASSERT_TRUE(r.cmd(Command::Disable).ok);  // operator action: not a fault, no capture
  r.runS(r.cfg.safety.blackbox_post_s + 0.2);
  EXPECT_FALSE(bb.ready());
  ASSERT_TRUE(r.cmd(Command::DumpBlackbox).ok);
  r.runS(r.cfg.safety.blackbox_post_s + 0.1);
  EXPECT_EQ(r.mode(), RobotMode::Disabled);
  BlackBoxDump d;
  ASSERT_TRUE(bb.take(d));
  EXPECT_EQ(d.reason, "operator request");
}

// ------------------------------------------------------------------ measured_ranges_deg
namespace {
constexpr double kD = M_PI / 180.0;
void setRange(RobotConfig& c, const std::string& n, double lo_deg, double hi_deg) {
  auto& m = c.motors[c.findMotor(n)];
  if (m.role == MotorRole::Revolute) m.sign = 1;  // independent of the real robot's directions
  m.has_raw_range = true;
  m.raw_lo = lo_deg * kD;
  m.raw_hi = hi_deg * kD;
}
const JointParams& limitsOf(const Controller& c, const std::string& n) {
  return c.config().motors[c.config().findMotor(n)].joint;
}
Calibration calZeros(const RobotConfig& c, double revolute, double ankle) {
  Calibration cal;
  for (const auto& m : c.motors)
    if (m.role != MotorRole::Prismatic)
      cal.zero_offset[m.name] = m.role == MotorRole::Ankle ? ankle : revolute;
  return cal;
}
}  // namespace

TEST(MeasuredRanges, RealConfigLoadsAndConverts) {
  const auto c = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
  const auto& a = c.motors[c.findMotor("right_ankle_motor_right")];
  ASSERT_TRUE(a.has_raw_range);  // written [349, 221.1]: order must not matter
  EXPECT_LT(a.raw_lo, a.raw_hi);
  EXPECT_FALSE(c.motors[c.findMotor("left_knee_pitch")].has_raw_range);
  const auto& k = c.motors[c.findMotor("right_knee_pitch")];
  ASSERT_TRUE(k.has_raw_range);
  EXPECT_GT(k.raw_hi - k.raw_lo, 2 * c.range_margin);
}

TEST(MeasuredRanges, LimitsFollowZeroSignAndMargin) {
  Rig r;
  r.cfg.range_margin = 6 * kD;
  setRange(r.cfg, "right_knee_pitch", 110, 210);
  r.make(calZeros(r.cfg, 150 * kD, 1.57), {});
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").min, -34 * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").max, 54 * kD, 1e-9);
  // zero recorded one motor turn away: same physical limits
  r.make(calZeros(r.cfg, 150 * kD - 2 * M_PI, 1.57), {});
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").min, -34 * kD, 1e-9);
  // reversed motor direction mirrors them
  r.cfg.motors[r.cfg.findMotor("right_knee_pitch")].sign *= -1;
  r.make(calZeros(r.cfg, 150 * kD, 1.57), {});
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").min, -54 * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").max, 34 * kD, 1e-9);
  // a zero on the mechanical end: the default pose is pulled inside the allowed range
  r.cfg.motors[r.cfg.findMotor("right_knee_pitch")].sign *= -1;
  r.make(calZeros(r.cfg, 110 * kD, 1.57), {});
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").min, 6 * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").default_pos, 6 * kD, 1e-9);
  // other joints keep the config limits
  EXPECT_NEAR(limitsOf(*r.ctl, "left_knee_pitch").min, r.cfg.motors[r.cfg.findMotor("left_knee_pitch")].joint.min, 1e-9);
}

TEST(MeasuredRanges, MeasuredHardwareRangeWinsOverConfig) {
  // JP 2026-11-23: limits come from the hardware, not from the sim's config values
  Rig r;
  r.cfg.range_margin = 0;
  setRange(r.cfg, "right_hip_yaw", 45, 315);  // wider than the config's +-0.79
  setRange(r.cfg, "right_hip_roll", 160, 270);
  r.make(calZeros(r.cfg, 180 * kD, 1.57), {});
  const double ys = r.cfg.motors[r.cfg.findMotor("right_hip_yaw")].sign;
  const double rs = r.cfg.motors[r.cfg.findMotor("right_hip_roll")].sign;
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_yaw").min, -135 * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_yaw").max, 135 * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_roll").min, (rs > 0 ? -20 : -90) * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_roll").max, (rs > 0 ? 90 : 20) * kD, 1e-9);
  (void)ys;
  // an unmeasured joint keeps the config limits
  EXPECT_NEAR(limitsOf(*r.ctl, "left_hip_yaw").max, r.cfg.motors[r.cfg.findMotor("left_hip_yaw")].joint.max, 1e-9);
}

TEST(MeasuredRanges, AnkleKeepsItsOwnLargerMarginAwayFromTheSingularity) {
  // JP 2026-12-05: the measured ankle ends are close to the linkage toggle -> more clearance
  const auto ankleLimits = [](double ankle_margin_deg) {
    Rig r;
    r.cfg.range_margin = 6 * kD;
    r.cfg.ankle_range_margin = ankle_margin_deg * kD;
    setRange(r.cfg, "right_knee_pitch", 110, 210);
    setRange(r.cfg, "right_ankle_motor_left", 30, 150);
    setRange(r.cfg, "right_ankle_motor_right", 30, 150);
    r.make(calZeros(r.cfg, 150 * kD, 90 * kD), {});
    JointParams pitch;
    for (const auto& a : r.ctl->config().ankles)
      if (a.name == "right_ankle") pitch = a.pitch;
    return std::make_pair(pitch, limitsOf(*r.ctl, "right_knee_pitch"));
  };
  const auto [p6, k6] = ankleLimits(6);
  const auto [p16, k16] = ankleLimits(16);
  // the knee does not care about the ankle margin
  EXPECT_NEAR(k6.min, k16.min, 1e-12);
  EXPECT_NEAR(k6.max, k16.max, 1e-12);
  // the ankle box gets smaller (or stays, if the config box already fits)
  EXPECT_LE(p16.max, p6.max + 1e-12);
  EXPECT_GE(p16.min, p6.min - 1e-12);
  EXPECT_LT(p16.max - p16.min, p6.max - p6.min);
}

TEST(MeasuredRanges, AnkleMarginDefaultsToTheGeneralMargin) {
  const auto c = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
  EXPECT_GE(c.ankle_range_margin, 0.0);
  EXPECT_GE(c.ankle_range_margin, c.range_margin);  // the real config: ankle at least as careful
}

TEST(MeasuredRanges, ZeroOutsideTheRangeRefusesToEnable) {
  Rig r;
  setRange(r.cfg, "right_knee_pitch", 110, 210);
  r.make(calZeros(r.cfg, 0.2, 1.57), {});
  r.run(20);
  const auto res = r.cmd(Command::Enable);
  EXPECT_FALSE(res.ok);
  EXPECT_NE(res.message.find("right_knee_pitch: joint zero"), std::string::npos) << res.message;
  EXPECT_EQ(r.right.motor(13).mode, kModeReset);
}

TEST(MeasuredRanges, RecalibrationKeepsThePhysicalStopAndTheTargetIsClampedToIt) {
  Rig r;
  r.cfg.range_margin = 6 * kD;
  // simulated knee sits at 0.2 rad = 11.46 deg
  setRange(r.cfg, "right_knee_pitch", -30, 60);
  r.make({}, {});
  r.toStandby();  // calibrates at the current pose, then enables
  EXPECT_NEAR(limitsOf(*r.ctl, "right_knee_pitch").max, 54 * kD - 0.2, 1e-3);
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  for (int i = 0; i < 300; ++i) {
    r.act("right_knee_pitch", 2.0);
    r.run(1);
  }
  EXPECT_EQ(r.mode(), RobotMode::Active);
  EXPECT_NEAR(r.right.motor(13).x, 54 * kD, 0.05);  // raw: 6 deg before the measured end
}

TEST(MeasuredRanges, OutsideLimitsButInsideMeasuredRangeComesBackSlowlyWithoutAJump) {
  // JP 2026-11-23: leg left in an odd pose by hand -> enable must bring it back slowly
  Rig r;
  r.cfg.range_margin = 6 * kD;
  setRange(r.cfg, "right_knee_pitch", -60, 60);  // limits around zero 0: +-54 deg
  r.make(calZeros(r.cfg, 0.0, 1.57), {});
  r.right.motor(13).x = 58 * kD;                 // 4 deg past the limit, inside the physical stops
  r.run(20);
  const double sgn = r.cfg.motors[r.cfg.findMotor("right_knee_pitch")].sign;
  ASSERT_TRUE(r.joint("right_knee_pitch").valid);
  EXPECT_NEAR(r.joint("right_knee_pitch").position, sgn * 58 * kD, 1e-3);
  ASSERT_TRUE(r.cmd(Command::Enable).ok) << r.ctl->snapshot().last_event;
  r.run(40);
  ASSERT_EQ(r.mode(), RobotMode::SoftStart) << r.ctl->snapshot().last_event;
  const double rate = r.cfg.safety.soft_start_max_rate;
  double last = r.joint("right_knee_pitch").target, first = last, fastest = 0;
  EXPECT_NEAR(first, sgn * 58 * kD, 0.01);       // starts where it is: no jump to the limit
  int ticks = 0;
  while (r.mode() == RobotMode::SoftStart && ticks < 200 * 40) {
    r.run(1);
    ++ticks;
    const double t = r.joint("right_knee_pitch").target;
    fastest = std::max(fastest, std::abs(t - last) / 0.005);
    last = t;
  }
  EXPECT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
  EXPECT_LE(fastest, rate * 1.02);
  EXPECT_GE(ticks / 200.0, 1.5 * 58 * kD / rate - 0.5);  // ~15 s, not the 3 s minimum
  EXPECT_NEAR(r.joint("right_knee_pitch").position, 0.0, 0.03);
}

TEST(MeasuredRanges, OutsideTheMeasuredRangeIsStillRefused) {
  Rig r;
  r.cfg.range_margin = 6 * kD;
  setRange(r.cfg, "right_knee_pitch", -60, 60);
  r.make(calZeros(r.cfg, 0.0, 1.57), {});
  r.right.motor(13).x = 90 * kD;  // 30 deg past the physical stop: wrong zero / range / direction
  r.run(20);
  const auto res = r.cmd(Command::Enable);
  EXPECT_FALSE(res.ok);
  EXPECT_NE(res.message.find("measured_ranges_deg"), std::string::npos) << res.message;
}

TEST(MeasuredRanges, AnkleLimitsArePerMotor) {
  // JP 2026-12-05: pitch and roll share both motors -> the limit is per MOTOR. The pitch/roll
  // joint limits = how far each axis reaches alone (never past the config); poses are clamped
  // motor by motor (next test).
  Rig r;
  r.cfg.range_margin = 0;
  r.cfg.ankle_range_margin = 0;
  const double z = 1.57;
  const auto base = r.cfg.ankles[1];
  ASSERT_EQ(base.name, "right_ankle");
  // plenty of room: the config's limits
  for (auto n : {"right_ankle_motor_left", "right_ankle_motor_right"}) setRange(r.cfg, n, -60, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  EXPECT_DOUBLE_EQ(r.ctl->config().ankles[1].pitch.max, base.pitch.max);
  EXPECT_DOUBLE_EQ(r.ctl->config().ankles[1].roll.min, base.roll.min);
  // motor_left (sign +1) can go only 40 deg below flat: limits only what needs it
  setRange(r.cfg, "right_ankle_motor_left", z / kD - 40, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  const auto& a = r.ctl->config().ankles[1];
  const double lp = base.linear.a_pitch, lr = base.linear.a_roll;  // 2.51, -2.28
  EXPECT_NEAR(a.pitch.min, -40 * kD / lp, 0.002);         // pitch alone: motor_left = lp * pitch
  EXPECT_NEAR(a.roll.max, -40 * kD / lr, 0.002);          // roll alone: motor_left = lr * roll
  EXPECT_DOUBLE_EQ(a.pitch.max, base.pitch.max);          // the other directions: unchanged
  EXPECT_DOUBLE_EQ(a.roll.min, base.roll.min);
  // flat itself not inside the range (margin larger than the room): refuses to enable
  r.cfg.ankle_range_margin = 6 * kD;
  setRange(r.cfg, "right_ankle_motor_left", z / kD - 2, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  r.run(20);
  EXPECT_FALSE(r.cmd(Command::Enable).ok);
}

TEST(MeasuredRanges, AnkleTargetIsClampedPerMotorAndStaysActive) {
  Rig r;
  r.cfg.range_margin = 0;
  r.cfg.ankle_range_margin = 0;
  const double z = 1.57;
  for (auto n : {"right_ankle_motor_left", "right_ankle_motor_right"}) setRange(r.cfg, n, -60, 240);
  setRange(r.cfg, "right_ankle_motor_left", z / kD - 40, 240);
  // bench speed (the config's 5 rad/s on this light, lightly damped test motor overshoots the
  // clamp by ~9 deg: then the motor-range fault below catches it, which is what it is for)
  for (auto* jp : {&r.cfg.ankles[1].pitch, &r.cfg.ankles[1].roll}) jp->max_rate = 0.5;
  r.make(calZeros(r.cfg, 0.2, z), {});
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  const auto& lin = r.cfg.ankles[1].linear;
  // each joint inside its own limit, but together they need motor_left at about -95 deg
  const double p = -0.27, rr = 0.30;
  ASSERT_LT(lin.a_pitch * p + lin.a_roll * rr, -70 * kD);
  for (int i = 0; i < 1600; ++i) {
    r.ctl->submitActions({"right_ankle_pitch", "right_ankle_roll"}, {p, rr});
    r.run(1);
  }
  ASSERT_EQ(r.mode(), RobotMode::Active) << r.ctl->snapshot().last_event;
  EXPECT_GT(r.right.motor(15).x, z - 40 * kD - 1 * kD);   // the motor stopped at its limit
  EXPECT_LT(r.right.motor(15).x, z - 40 * kD + 1 * kD);   // ... and went there (not stuck at 0)
  // the reported targets are the pose the clamped motors give (no fake tracking error)
  const double tp = r.joint("right_ankle_pitch").target, tr = r.joint("right_ankle_roll").target;
  EXPECT_NEAR(lin.a_pitch * tp + lin.a_roll * tr, -40 * kD, 0.5 * kD);
  EXPECT_NEAR(r.joint("right_ankle_pitch").position, tp, 1 * kD);
  EXPECT_NEAR(r.joint("right_ankle_roll").position, tr, 1 * kD);
}

TEST(MeasuredRanges, AnkleMotorPastItsRangeFaults) {
  Rig r;
  r.cfg.range_margin = 0;
  r.cfg.ankle_range_margin = 0;
  const double z = 1.57;
  for (auto n : {"right_ankle_motor_left", "right_ankle_motor_right"}) setRange(r.cfg, n, -60, 240);
  setRange(r.cfg, "right_ankle_motor_left", z / kD - 40, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  r.toStandby();
  // pushed (by hand / a fall) to pitch -15, roll +15 deg: each joint inside its limit, but
  // motor_left about -72 deg, far past -40 - hard margin
  const auto& lin = r.cfg.ankles[1].linear;
  const double p = -15 * kD, rr = 15 * kD;
  const auto& ml = r.cfg.motors[r.cfg.findMotor("right_ankle_motor_left")];
  const auto& mr = r.cfg.motors[r.cfg.findMotor("right_ankle_motor_right")];
  // pushed slowly (a hand, not a jump: a jump looks like a motor reboot), motors held back
  r.right.motor(15).stuck = r.right.motor(16).stuck = true;
  for (int i = 1; i <= 400 && r.mode() == RobotMode::Standby; ++i) {
    const double f = i / 400.0;
    r.right.motor(15).x = z + ml.sign * f * (lin.a_pitch * p + lin.a_roll * rr);
    r.right.motor(16).x = z + mr.sign * f * (lin.b_pitch * p + lin.b_roll * rr);
    r.run(1);
  }
  EXPECT_EQ(r.mode(), RobotMode::Damp);
  EXPECT_NE(r.ctl->snapshot().last_event.find("outside its range"), std::string::npos)
      << r.ctl->snapshot().last_event;
}

// Exactly today's robot: left leg unplugged, ankle and leadscrew motors switched off.
TEST(PartialRobot, OneLegWithAnkleAndLeadscrewsOffRunsAndOthersAreNeverPowered) {
  Rig r;
  for (auto& b : r.cfg.buses)
    if (b.name == "left_leg") b.enabled = false;
  for (auto& m : r.cfg.motors)
    if (m.role != MotorRole::Revolute) m.enabled = false;
  r.make(calZeros(r.cfg, 0.2, 1.57), {});
  r.run(20);
  auto res = r.cmd(Command::Enable);
  ASSERT_TRUE(res.ok) << res.message;
  r.runS(r.cfg.safety.soft_start_s + 0.5);
  ASSERT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  for (int i = 0; i < 100; ++i) {
    r.act("right_knee_pitch", -0.3);
    r.run(1);
  }
  EXPECT_EQ(r.mode(), RobotMode::Active) << r.ctl->snapshot().last_event;
  EXPECT_NEAR(r.joint("right_knee_pitch").position, -0.3, 0.05);
  for (int id : {12, 14, 15, 16}) EXPECT_EQ(r.right.motor(id).mode, kModeReset) << id;
  for (int id = 1; id <= 8; ++id) EXPECT_EQ(r.left.motor(id).mode, kModeReset) << id;
  for (int id : {9, 10, 11, 13}) EXPECT_EQ(r.right.motor(id).mode, kModeRun) << id;
}

TEST(Passthrough, PolicyTargetGoesStraightToThePdLikeTheSim) {
  // IsaacLab spec 2026-11-23: q* = default + 0.25 a, NOT clamped, NOT ramped (hip roll q* reaches
  // ~2 rad outside the range; the sim saturates torque instead)
  Rig r;
  r.cfg.safety.policy_targets = TargetMode::Passthrough;
  r.make({}, {});
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  const std::string J = "right_hip_roll";
  const double hi = limitsOf(*r.ctl, J).max;
  r.act(J, 0.3);
  r.run(1);
  EXPECT_NEAR(r.joint(J).target, 0.3, 1e-9);    // applied in ONE tick: no ramp
  r.act(J, hi + 1.5);                           // far outside the range
  r.run(1);
  EXPECT_GT(r.joint(J).target, hi + 0.5);       // not clamped while the joint is well inside
  double highest = -9;
  for (int i = 0; i < 200 * 2; ++i) {
    if (i % 4 == 0) {
      r.act(J, hi + 1.5);
      for (const auto& n : {"right_hip_pitch", "right_hip_yaw", "right_knee_pitch"}) r.act(n, 0.0);
    }
    r.run(1);
    highest = std::max(highest, r.joint(J).position);
  }
  // soft stop: driven hard towards the limit, it stops AT the limit, no fault (no tracking fault
  // although target - position was > 1 rad)
  EXPECT_EQ(r.mode(), RobotMode::Active) << r.ctl->snapshot().last_event;
  EXPECT_LE(highest, hi + 0.05);
  EXPECT_NEAR(r.joint(J).target, hi, 0.02) << "pos " << r.joint(J).position << " vel " << r.joint(J).velocity << " ev " << r.ctl->snapshot().last_event;
}

TEST(Passthrough, BenchConfigsStillClampAndRamp) {
  Rig r;  // Rig = limited (what move.py / slow_test generate)
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  r.act("right_hip_roll", 3.0);
  r.run(1);
  EXPECT_LT(std::abs(r.joint("right_hip_roll").target), 0.01);  // ramped, starts slowly
}

namespace {
// Policy drives a joint hard past its limit; returns how far past the limit the joint went (1.0 if
// it faulted out of range) and whether the limit brake fired.
std::pair<double, bool> overrunPastLimit(double brake_decel, const std::string& J = "right_hip_yaw",
                                         int id = 11, double inertia = 0.6,
                                         const std::function<void(Rig&)>& setup = nullptr) {
  Rig r;
  r.cfg.safety.policy_targets = TargetMode::Passthrough;
  r.cfg.safety.limit_brake_decel = brake_decel;
  for (auto& m : r.cfg.motors) {  // the mechanism with a plain decel (plant J is set per test,
    m.joint.brake_decel = 0.0;    // the yaml's measured J would not match it)
    m.joint.inertia = m.joint.gravity = 0.0;
  }
  if (setup) setup(r);
  r.make({}, {});
  r.right.motor(id).inertia = inertia;
  r.toStandby();
  EXPECT_TRUE(r.cmd(Command::Arm).ok);
  const double hi = limitsOf(*r.ctl, J).max;
  double highest = -9;
  bool braked = false;
  for (int i = 0; i < 200 * 3; ++i) {
    if (i % 4 == 0) {
      for (const auto& n : {"right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee_pitch"})
        r.act(n, n == J ? hi + 3.0 : 0.0);
    }
    r.run(1);
    highest = std::max(highest, r.joint(J).position);
    for (const auto& e : r.ctl->drainEvents()) braked |= e.find("limit brake") != std::string::npos;
  }
  if (r.mode() != RobotMode::Active) highest = std::max(highest, hi + 1.0);  // faulted out of range
  return {highest - hi, braked};
}
}  // namespace

TEST(LimitBrake, FastApproachStopsBeforeTheHardStopInsteadOfCoastingIntoIt) {
  const auto [without, fired0] = overrunPastLimit(0.0);   // brake off
  const auto [with, fired1] = overrunPastLimit(30.0);     // default
  EXPECT_FALSE(fired0);
  EXPECT_TRUE(fired1);
  // the measured range keeps a 6 deg (0.105 rad) margin before the real hard stop
  EXPECT_GT(without, 0.105) << "test is not meaningful: it did not even reach the hard stop without the brake";
  EXPECT_LT(with, 0.035) << "overran the limit by " << with << " rad with the brake";
}

TEST(LimitBrake, EveryHipJointLightOrHeavyStopsWithoutRinging) {
  // light = a bare motor on the bench (the fake's default 0.02 kg*m^2), heavy = with the leg
  for (const auto& [J, id] : std::vector<std::pair<std::string, int>>{
           {"right_hip_pitch", 9}, {"right_hip_roll", 10}, {"right_hip_yaw", 11}})
    for (double inertia : {0.02, 0.6}) {
      const auto [over, fired] = overrunPastLimit(30.0, J, id, inertia);
      EXPECT_LT(over, 0.05) << J << " inertia " << inertia;  // hard stop is 0.105 past the limit
    }
}

TEST(LimitBrake, PlansWithTheRunningTorqueCapNotTheFullOne) {
  // JP 2026-12-02: hip pitch at the strong bench cap (40 N*m) can only brake at ~0.5*(40-14)/0.73
  EXPECT_NEAR(effectiveBrakeDecel(70, 120, 120, 0.73, 14.0), 70.0, 1e-9);           // full cap: ceiling
  EXPECT_NEAR(effectiveBrakeDecel(70, 40, 120, 0.73, 14.0), 0.5 * 26 / 0.73, 1e-9);  // strong bench
  EXPECT_NEAR(effectiveBrakeDecel(30, 20, 60, 0.74, 16.5), 5.0, 1e-9);   // cap ~ gravity: the floor
  EXPECT_NEAR(effectiveBrakeDecel(30, 40, 120, 0.0, 0.0), 10.0, 1e-9);   // J unknown: scaled by cap
  EXPECT_NEAR(effectiveBrakeDecel(30, 200, 120, 0.0, 0.0), 30.0, 1e-9);  // never above the ceiling
}

TEST(LimitBrake, RealHipPitchAtTheStrongBenchCapStopsBeforeTheHardStop) {
  // the measured leg (J 0.73 worst case, 14 N*m gravity) driven at the strong bench cap
  auto strong = [](Rig& r) {
    for (auto& m : r.cfg.motors)
      if (m.name == "right_hip_pitch") {  // as in nova_robot.yaml (measured 2026-12-02)
        m.torque_limit = 40.0;
        m.joint.brake_decel = 70.0;
        m.joint.inertia = 0.73;
        m.joint.gravity = 14.0;
      }
  };
  auto with_gravity = [&](double decel) {
    return overrunPastLimit(decel, "right_hip_pitch", 9, 0.73, [&](Rig& r) {
      strong(r);
      r.right.motor(9).gravity = 14.0;
      r.right.motor(9).gravity_zero = -1.0;  // pulls TOWARDS the upper limit: the hard case
    });
  };
  const auto [without, f0] = with_gravity(0.0);
  const auto [with, f1] = with_gravity(30.0);
  EXPECT_GT(without, 0.105) << "not meaningful: no hard-stop hit without the brake";
  EXPECT_LT(with, 0.05) << "overran by " << with << " rad";
  EXPECT_TRUE(f1);
}

TEST(LimitBrake, NormalMotionAwayFromLimitsIsUntouched) {
  Rig r;
  r.cfg.safety.policy_targets = TargetMode::Passthrough;
  r.make({}, {});
  r.right.motor(11).inertia = 0.6;
  r.toStandby();
  ASSERT_TRUE(r.cmd(Command::Arm).ok);
  const std::string J = "right_hip_yaw";
  const auto lim = limitsOf(*r.ctl, J);
  const double mid = 0.5 * (lim.min + lim.max), amp = 0.2 * (lim.max - lim.min);
  bool braked = false;
  double fastest = 0;
  for (int i = 0; i < 200 * 4; ++i) {
    if (i % 4 == 0) {
      r.act(J, mid + amp * std::sin(2 * M_PI * 0.5 * i * 0.005));  // 0.5 Hz, brisk, well inside
      for (const auto& n : {"right_hip_pitch", "right_hip_roll", "right_knee_pitch"}) r.act(n, 0.0);
    }
    r.run(1);
    fastest = std::max(fastest, std::abs(r.joint(J).velocity));
    for (const auto& e : r.ctl->drainEvents()) braked |= e.find("limit brake") != std::string::npos;
  }
  EXPECT_GT(fastest, 0.8);   // it really moved
  EXPECT_FALSE(braked);
  EXPECT_EQ(r.mode(), RobotMode::Active);
}

TEST(LimitBrake, RejectsNegativeDeceleration) {
  RobotConfig c = loadRobotConfig(NOVA_EXAMPLE_CONFIG);  // valid as is
  const std::string p = "/tmp/nova_brake_cfg_test.yaml";
  {
    std::ofstream o(p);
    o << "robot: {rate_hz: 200, motor_native_positive: ccw, state_dir: /tmp, calibration_file: /tmp/c.yaml}\n"
         "buses: {a: {interface: can0, enabled: true}}\n"
         "safety: {limit_brake_decel: -1}\n"
         "motors:\n"
         "  m1: {bus: a, id: 1, model: RS04, role: revolute, positive_direction: ccw, torque_limit: 50,"
         " joint: {min: -1, max: 1, default: 0, kp: 1, kd: 1, max_rate: 1, damping_kd: 1}}\n";
  }
  EXPECT_THROW(loadRobotConfig(p), std::runtime_error);
  std::remove(p.c_str());
  (void)c;
}

// ---------------------------------------------------------------- one library, many limbs
TEST(Limbs, UpperBodyExampleConfigLoads) {
  const RobotConfig c = loadRobotConfig(NOVA_UPPER_EXAMPLE_CONFIG);
  EXPECT_EQ(c.name, "upper_body");
  EXPECT_EQ(c.motors.size(), 12u);
  EXPECT_EQ(c.observation_order.size(), 12u);
  int prismatic = 0;
  for (const auto& m : c.motors) prismatic += m.role == MotorRole::Prismatic;
  EXPECT_EQ(prismatic, 4);           // arm leadscrews use the same prismatic code as the legs
  EXPECT_TRUE(c.full_strength);      // needs allow_full_strength:=true, like the leg
}

TEST(Limbs, ArmIdsNeverOverlapTheLegIds) {
  // safety: an arm config started on the leg's Pi by mistake must not be able to drive a leg motor
  const RobotConfig legs = loadRobotConfig(NOVA_EXAMPLE_CONFIG);
  const RobotConfig arms = loadRobotConfig(NOVA_UPPER_EXAMPLE_CONFIG);
  std::set<int> leg_ids;
  for (const auto& m : legs.motors) leg_ids.insert(m.id);
  for (const auto& m : arms.motors) EXPECT_EQ(leg_ids.count(m.id), 0u) << m.name << " id " << int(m.id);
}

TEST(Limbs, LowerBodyIsTheDefaultName) {
  EXPECT_EQ(loadRobotConfig(NOVA_EXAMPLE_CONFIG).name, "lower_body");
}

TEST(Limbs, ArmLeadscrewsMoveLikeTheLegOnes) {
  // the whole arm config driven by the real controller against simulated motors
  RobotConfig cfg = loadRobotConfig(NOVA_UPPER_EXAMPLE_CONFIG);
  cfg.safety.policy_targets = TargetMode::Limited;
  FakeBus l{"can1"}, r{"can0"};
  std::map<std::string, PrismaticState> ps;
  Calibration cal;
  for (const auto& m : cfg.motors) {
    FakeBus& b = m.bus == "left_arm" ? l : r;
    b.add(m.id, m.model, 0.1);
    if (m.role == MotorRole::Prismatic) ps[m.name] = PrismaticState{0.1, 0.1, true};
    else cal.zero_offset[m.name] = 0.1;
  }
  std::vector<CanTransport*> tr;
  for (const auto& b : cfg.buses) tr.push_back(b.name == "left_arm" ? static_cast<CanTransport*>(&l) : &r);
  Controller ctl(cfg, tr, cal, ps);
  TimePoint t = TimePoint{} + 1000s;
  auto run = [&](int n) {
    for (int i = 0; i < n; ++i) {
      l.step(0.005);
      r.step(0.005);
      ctl.tick(t);
      t += 5ms;
    }
  };
  run(20);
  auto f = ctl.request(Command::Enable, {});
  run(1);
  ASSERT_TRUE(f.get().ok);
  run(200 * 5);
  ASSERT_EQ(ctl.snapshot().mode, RobotMode::Standby) << ctl.snapshot().last_event;
  f = ctl.request(Command::Arm, {});
  run(1);
  ASSERT_TRUE(f.get().ok);
  std::string evs;
  for (int i = 0; i < 200 * 4; ++i) {
    if (i % 4 == 0) {   // like a policy: every joint, every step (50 Hz)
      std::vector<std::string> n;
      std::vector<double> v;
      for (const auto& m : cfg.motors) {
        n.push_back(m.name);
        v.push_back(m.name == "right_forearm_prismatic" ? 10.0
                    : m.role == MotorRole::Prismatic ? 0.0 : m.joint.default_pos);
      }
      ctl.submitActions(n, v);
    }
    run(1);
    for (const auto& e : ctl.drainEvents()) evs += e + " | ";
  }
  double mm = NAN;
  for (const auto& j : ctl.snapshot().joints)
    if (j.name == "right_forearm_prismatic") mm = j.position;
  EXPECT_NEAR(mm, 10.0, 0.5) << evs;
}

TEST(SimPlant, HardStopHoldsAJointPushedIntoIt) {
  FakeBus b{"can0"};
  b.add(1, Model::RS04, 0.0);
  auto& s = b.motor(1);
  s.wall_hi = 0.2;
  s.ext_torque = 30.0;  // something pushes it hard toward +
  for (int i = 0; i < 2000; ++i) b.step(0.0005);
  EXPECT_LT(s.x, 0.2 + 30.0 / s.wall_k + 0.01);   // stops at the wall (spring compression)
  EXPECT_GT(s.wall_hits, 0.0);
}
