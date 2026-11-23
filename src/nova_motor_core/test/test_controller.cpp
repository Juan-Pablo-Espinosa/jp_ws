// End-to-end tests of the controller against simulated RobStride motors (no hardware).
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>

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
    }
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
  EXPECT_EQ(c.motors[c.findMotor("right_upperleg_prismatic")].sign, -1);  // grows turning negative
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
  EXPECT_FLOAT_EQ(knee.limit_torque, 40.0f);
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
  // 0 -> 1.0 rad request: target may move only max_rate (5 rad/s) * 5 ms per tick
  for (int i = 0; i < 20; ++i) {
    r.act("right_knee_pitch", 1.0);
    r.run(1);
  }
  EXPECT_NEAR(r.joint("right_knee_pitch").target, 20 * 5.0 * 0.005, 0.03);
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
  r.runS(4.0);
  ASSERT_EQ(r.mode(), RobotMode::Standby) << r.ctl->snapshot().last_event;
  EXPECT_NEAR(r.right.motor(9).x, 0.0, 0.05);  // went to 0, not to 2pi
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
  EXPECT_LT(r.right.motor(12).x, 0.1 - 9.5 * 2 * M_PI);  // grew by turning NEGATIVE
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
  // something drags the knee much harder than its 40 N*m torque cap (wrong direction / runaway)
  r.right.motor(13).ext_torque = 60.0;  // 20 N*m more than the cap: accelerates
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

TEST(MeasuredRanges, TighterOfConfigAndMeasuredWins) {
  Rig r;
  r.cfg.range_margin = 0;
  setRange(r.cfg, "right_hip_yaw", 45, 315);  // wider than the config's +-0.79
  setRange(r.cfg, "right_hip_roll", 160, 270);
  r.make(calZeros(r.cfg, 180 * kD, 1.57), {});
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_yaw").min, -0.79, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_yaw").max, 0.79, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_roll").min, -20 * kD, 1e-9);
  EXPECT_NEAR(limitsOf(*r.ctl, "right_hip_roll").max, 0.79, 1e-9);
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

TEST(MeasuredRanges, AnkleLimitsShrinkToFitBothMotorsAndNeverGrow) {
  Rig r;
  r.cfg.range_margin = 0;
  const double z = 1.57;
  const auto base = r.cfg.ankles[1];
  ASSERT_EQ(base.name, "right_ankle");
  // plenty of room: unchanged
  for (auto n : {"right_ankle_motor_left", "right_ankle_motor_right"}) setRange(r.cfg, n, -60, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  EXPECT_DOUBLE_EQ(r.ctl->config().ankles[1].pitch.max, base.pitch.max);
  // 40 deg on one side of one motor only: shrunk
  setRange(r.cfg, "right_ankle_motor_left", z / kD - 40, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  const auto& a = r.ctl->config().ankles[1];
  EXPECT_LT(a.pitch.max, base.pitch.max);
  EXPECT_LE(2.16 * -a.pitch.min + 2.13 * -a.roll.min, 40 * kD + 1e-9);
  // no room at all: refuses
  setRange(r.cfg, "right_ankle_motor_left", z / kD - 2, 240);
  r.make(calZeros(r.cfg, 0.2, z), {});
  r.run(20);
  EXPECT_FALSE(r.cmd(Command::Enable).ok);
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
