#include "nova_motor_core/config.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace nova {

double effectiveBrakeDecel(double configured, double cap, double cap_full, double inertia, double gravity) {
  constexpr double kMin = 5.0;
  double d;
  if (inertia > 0.0)
    d = 0.5 * (cap - gravity) / inertia;  // half of what the cap can do against gravity: margin
  else
    d = cap_full > 0.0 ? configured * std::min(1.0, cap / cap_full) : configured;
  return std::min(configured, std::max(kMin, d));
}


namespace {

[[noreturn]] void fail(const std::string& where, const std::string& why) {
  throw std::runtime_error("config error in " + where + ": " + why);
}

std::string expandHome(const std::string& p) {
  if (!p.empty() && p[0] == '~') {
    const char* home = std::getenv("HOME");
    return std::string(home ? home : "") + p.substr(1);
  }
  return p;
}

template <typename T>
T req(const YAML::Node& n, const std::string& key, const std::string& where) {
  if (!n || !n.IsMap()) fail(where, "expected a mapping");
  const YAML::Node v = n[key];
  if (!v || v.IsNull()) fail(where, "missing required key '" + key + "'");
  try {
    return v.as<T>();
  } catch (const std::exception&) {
    fail(where, "key '" + key + "' has the wrong type");
  }
}

template <typename T>
T opt(const YAML::Node& n, const std::string& key, const T& def, const std::string& where) {
  if (!n || !n.IsMap()) return def;
  const YAML::Node v = n[key];
  if (!v || v.IsNull()) return def;
  try {
    return v.as<T>();
  } catch (const std::exception&) {
    fail(where, "key '" + key + "' has the wrong type");
  }
}

double finite(double v, const std::string& where, const std::string& key) {
  if (!std::isfinite(v)) fail(where, key + " must be a finite number");
  return v;
}

JointParams loadJoint(const YAML::Node& n, const std::string& where) {
  JointParams j;
  j.min = finite(req<double>(n, "min", where), where, "min");
  j.max = finite(req<double>(n, "max", where), where, "max");
  j.default_pos = finite(req<double>(n, "default", where), where, "default");
  j.kp = finite(req<double>(n, "kp", where), where, "kp");
  j.kd = finite(req<double>(n, "kd", where), where, "kd");
  j.max_rate = finite(req<double>(n, "max_rate", where), where, "max_rate");
  j.max_accel = opt<double>(n, "max_accel", j.max_accel, where);
  j.damping_kd = finite(req<double>(n, "damping_kd", where), where, "damping_kd");
  j.max_tracking_error = opt<double>(n, "max_tracking_error", 0.0, where);
  j.brake_decel = opt<double>(n, "brake_decel", 0.0, where);
  if (!std::isfinite(j.brake_decel) || j.brake_decel < 0) fail(where, "brake_decel must be >= 0");
  j.inertia = opt<double>(n, "inertia", 0.0, where);
  j.gravity = opt<double>(n, "gravity", 0.0, where);
  if (!std::isfinite(j.inertia) || j.inertia < 0) fail(where, "inertia must be >= 0 (kg*m^2, 0 = unknown)");
  if (!std::isfinite(j.gravity) || j.gravity < 0) fail(where, "gravity must be >= 0 (N*m)");
  if (!(j.min < j.max)) fail(where, "min must be < max");
  if (j.max - j.min >= 2.0 * M_PI - 0.7)
    fail(where, "range must be smaller than ~2pi-0.7 rad so the motor turn can be resolved");
  if (j.default_pos < j.min || j.default_pos > j.max) fail(where, "default must be inside [min,max]");
  if (j.kp < 0 || j.kd < 0 || j.damping_kd < 0) fail(where, "kp, kd, damping_kd must be >= 0");
  if (j.max_rate <= 0) fail(where, "max_rate must be > 0");
  if (!(j.max_accel > 0)) fail(where, "max_accel must be > 0");
  if (j.max_tracking_error < 0) fail(where, "max_tracking_error must be >= 0");
  return j;
}

PrismaticParams loadPrismatic(const YAML::Node& n, const std::string& where) {
  PrismaticParams p;
  p.lead_mm = req<double>(n, "lead_mm", where);
  p.min_mm = req<double>(n, "min_mm", where);
  p.max_mm = req<double>(n, "max_mm", where);
  p.max_speed_mm_s = req<double>(n, "max_speed_mm_s", where);
  p.target_margin_mm = opt<double>(n, "target_margin_mm", p.target_margin_mm, where);
  p.default_mm = opt<double>(n, "default_mm", p.min_mm, where);
  p.settle_mm = opt<double>(n, "settle_mm", p.settle_mm, where);
  p.max_accel_mm_s2 = opt<double>(n, "max_accel_mm_s2", p.max_accel_mm_s2, where);
  p.max_lead_mm = opt<double>(n, "max_lead_mm", p.max_lead_mm, where);
  p.jam_speed_mm_s = opt<double>(n, "jam_speed_mm_s", p.jam_speed_mm_s, where);
  p.hard_limit_margin_mm = opt<double>(n, "hard_limit_margin_mm", p.hard_limit_margin_mm, where);
  p.slow_zone_mm = opt<double>(n, "slow_zone_mm", p.slow_zone_mm, where);
  p.slow_speed_mm_s = opt<double>(n, "slow_speed_mm_s", p.slow_speed_mm_s, where);
  p.position_gain = opt<double>(n, "position_gain", p.position_gain, where);
  p.kd = opt<double>(n, "kd", p.kd, where);
  p.deadband_mm = opt<double>(n, "deadband_mm", p.deadband_mm, where);
  p.stall_timeout_s = opt<double>(n, "stall_timeout_s", p.stall_timeout_s, where);
  if (p.lead_mm <= 0) fail(where, "lead_mm must be > 0");
  if (!(p.min_mm < p.max_mm)) fail(where, "min_mm must be < max_mm");
  if (p.max_speed_mm_s <= 0 || p.slow_speed_mm_s <= 0) fail(where, "speeds must be > 0");
  if (p.position_gain <= 0 || p.kd <= 0) fail(where, "position_gain and kd must be > 0");
  if (p.target_margin_mm < 0 || 2 * p.target_margin_mm >= p.max_mm - p.min_mm)
    fail(where, "target_margin_mm must be >= 0 and leave some travel");
  if (p.default_mm < p.min_mm || p.default_mm > p.max_mm) fail(where, "default_mm must be within [min_mm, max_mm]");
  if (!(p.max_accel_mm_s2 > 0)) fail(where, "max_accel_mm_s2 must be > 0");
  if (!(p.max_lead_mm > 0)) fail(where, "max_lead_mm must be > 0");
  if (!(p.jam_speed_mm_s > 0)) fail(where, "jam_speed_mm_s must be > 0");
  if (p.settle_mm < p.deadband_mm || p.settle_mm > 2.0) fail(where, "settle_mm must be within [deadband_mm, 2]");
  return p;
}

int signFromDirection(const std::string& dir, const std::string& native, const std::string& where) {
  if (dir != "cw" && dir != "ccw") fail(where, "positive_direction must be 'cw' or 'ccw'");
  return dir == native ? 1 : -1;
}

}  // namespace

int RobotConfig::findMotor(const std::string& name) const {
  for (size_t i = 0; i < motors.size(); ++i)
    if (motors[i].name == name) return static_cast<int>(i);
  return -1;
}

int RobotConfig::findBus(const std::string& name) const {
  for (size_t i = 0; i < buses.size(); ++i)
    if (buses[i].name == name) return static_cast<int>(i);
  return -1;
}

RobotConfig loadRobotConfig(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    throw std::runtime_error("cannot read config file '" + path + "': " + e.what());
  }
  RobotConfig c;
  c.source_file = path;
  {
    std::ifstream in(path, std::ios::binary);
    uint64_t h = 1469598103934665603ULL;  // FNV-1a 64
    char ch;
    while (in.get(ch)) {
      h ^= static_cast<unsigned char>(ch);
      h *= 1099511628211ULL;
    }
    char buf[20];
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
    c.config_hash = buf;
  }

  // ---- robot
  const YAML::Node robot = root["robot"];
  c.rate_hz = req<double>(robot, "rate_hz", "robot");
  c.full_strength = opt<bool>(robot, "full_strength", false, "robot");
  c.name = opt<std::string>(robot, "name", c.name, "robot");
  if (c.rate_hz < 50 || c.rate_hz > 1000) fail("robot", "rate_hz must be within 50..1000");
  c.motor_native_positive = req<std::string>(robot, "motor_native_positive", "robot");
  if (c.motor_native_positive != "cw" && c.motor_native_positive != "ccw")
    fail("robot", "motor_native_positive must be 'cw' or 'ccw'");
  c.state_dir = expandHome(req<std::string>(robot, "state_dir", "robot"));
  c.calibration_file = expandHome(req<std::string>(robot, "calibration_file", "robot"));
  const YAML::Node rt = robot["rt"];
  c.rt.priority = opt<int>(rt, "priority", c.rt.priority, "robot.rt");
  c.rt.cpu = opt<int>(rt, "cpu", c.rt.cpu, "robot.rt");
  c.rt.lock_memory = opt<bool>(rt, "lock_memory", c.rt.lock_memory, "robot.rt");

  // ---- buses
  const YAML::Node buses = root["buses"];
  if (!buses || !buses.IsMap() || buses.size() == 0) fail("buses", "at least one bus required");
  std::set<std::string> ifaces;
  for (const auto& kv : buses) {
    BusConfig b;
    b.name = kv.first.as<std::string>();
    const std::string w = "buses." + b.name;
    b.interface = req<std::string>(kv.second, "interface", w);
    b.enabled = req<bool>(kv.second, "enabled", w);
    if (!ifaces.insert(b.interface).second) fail(w, "interface used by two buses");
    c.buses.push_back(b);
  }

  // ---- safety (every key optional, defaults documented in SafetyConfig)
  const YAML::Node s = root["safety"];
  if (!s) fail("safety", "section missing (copy it from the example config)");
  auto& sf = c.safety;
  sf.action_timeout_ms = opt<double>(s, "action_timeout_ms", sf.action_timeout_ms, "safety");
  const std::string ota = opt<std::string>(s, "on_action_timeout", "damp", "safety");
  if (ota == "damp") sf.on_action_timeout = TimeoutAction::Damp;
  else if (ota == "hold") sf.on_action_timeout = TimeoutAction::Hold;
  else fail("safety", "on_action_timeout must be 'damp' or 'hold'");
  const std::string pt = opt<std::string>(s, "policy_targets", "limited", "safety");
  if (pt == "passthrough") sf.policy_targets = TargetMode::Passthrough;
  else if (pt == "limited") sf.policy_targets = TargetMode::Limited;
  else fail("safety", "policy_targets must be 'passthrough' or 'limited'");
  sf.soft_stop_zone = opt<double>(s, "soft_stop_zone", sf.soft_stop_zone, "safety");
  if (!(sf.soft_stop_zone > 0.0) || sf.soft_stop_zone > 0.5) fail("safety", "soft_stop_zone must be within (0, 0.5] rad");
  sf.motor_can_timeout_ms = opt<double>(s, "motor_can_timeout_ms", sf.motor_can_timeout_ms, "safety");
  sf.feedback_lost_ms = opt<double>(s, "feedback_lost_ms", sf.feedback_lost_ms, "safety");
  sf.offline_after_ms = opt<double>(s, "offline_after_ms", sf.offline_after_ms, "safety");
  sf.disabled_poll_hz = opt<double>(s, "disabled_poll_hz", sf.disabled_poll_hz, "safety");
  sf.enable_reply_timeout_ms =
      opt<double>(s, "enable_reply_timeout_ms", sf.enable_reply_timeout_ms, "safety");
  sf.enable_retries = opt<int>(s, "enable_retries", sf.enable_retries, "safety");
  sf.soft_start_s = opt<double>(s, "soft_start_s", sf.soft_start_s, "safety");
  sf.soft_start_max_rate = opt<double>(s, "soft_start_max_rate", sf.soft_start_max_rate, "safety");
  sf.action_jump_warn = opt<double>(s, "action_jump_warn", sf.action_jump_warn, "safety");
  sf.limit_brake_decel = opt<double>(s, "limit_brake_decel", sf.limit_brake_decel, "safety");
  if (!std::isfinite(sf.limit_brake_decel) || sf.limit_brake_decel < 0)
    fail("safety", "limit_brake_decel must be >= 0 (0 = off)");
  sf.temperature_warn_c = opt<double>(s, "temperature_warn_c", sf.temperature_warn_c, "safety");
  sf.temperature_fault_c = opt<double>(s, "temperature_fault_c", sf.temperature_fault_c, "safety");
  sf.position_hard_margin =
      opt<double>(s, "position_hard_margin", sf.position_hard_margin, "safety");
  sf.branch_slack = opt<double>(s, "branch_slack", sf.branch_slack, "safety");
  sf.auto_revive = opt<bool>(s, "auto_revive", sf.auto_revive, "safety");
  sf.revive_period_s = opt<double>(s, "revive_period_s", sf.revive_period_s, "safety");
  sf.max_revive_attempts = opt<int>(s, "max_revive_attempts", sf.max_revive_attempts, "safety");
  sf.estop_disable_after_s =
      opt<double>(s, "estop_disable_after_s", sf.estop_disable_after_s, "safety");
  sf.joint_velocity_limit =
      opt<double>(s, "joint_velocity_limit", sf.joint_velocity_limit, "safety");
  sf.blackbox_seconds = opt<double>(s, "blackbox_seconds", sf.blackbox_seconds, "safety");
  sf.blackbox_post_s = opt<double>(s, "blackbox_post_s", sf.blackbox_post_s, "safety");
  if (const YAML::Node f = s["fall"]) {
    auto& fc = sf.fall;
    fc.enabled = opt<bool>(f, "enabled", fc.enabled, "safety.fall");
    fc.max_tilt_deg = opt<double>(f, "max_tilt_deg", fc.max_tilt_deg, "safety.fall");
    fc.hold_s = opt<double>(f, "hold_s", fc.hold_s, "safety.fall");
    fc.rearm_s = opt<double>(f, "rearm_s", fc.rearm_s, "safety.fall");
    if (!(fc.max_tilt_deg >= 20.0 && fc.max_tilt_deg <= 85.0))
      fail("safety.fall", "max_tilt_deg must be within 20..85");
    if (!(fc.hold_s >= 0.0 && fc.hold_s <= 0.5)) fail("safety.fall", "hold_s must be within 0..0.5 s");
    if (!(fc.rearm_s >= 0.1 && fc.rearm_s <= 10.0)) fail("safety.fall", "rearm_s must be within 0.1..10 s");
  }
  if (sf.joint_velocity_limit < 0) fail("safety", "joint_velocity_limit must be >= 0 (0 = off)");
  if (sf.blackbox_seconds < 0.5 || sf.blackbox_seconds > 60)
    fail("safety", "blackbox_seconds must be within 0.5..60");
  if (sf.blackbox_post_s < 0 || sf.blackbox_post_s >= sf.blackbox_seconds)
    fail("safety", "blackbox_post_s must be within [0, blackbox_seconds)");
  if (sf.action_timeout_ms <= 0) fail("safety", "action_timeout_ms must be > 0");
  if (sf.motor_can_timeout_ms < 20 || sf.motor_can_timeout_ms > 5000)
    fail("safety", "motor_can_timeout_ms must be within 20..5000 (0 would disable the motor watchdog)");
  if (sf.feedback_lost_ms < 3 * 1000.0 / c.rate_hz)
    fail("safety", "feedback_lost_ms must be at least 3 control periods");
  if (sf.disabled_poll_hz <= 0 || sf.disabled_poll_hz > c.rate_hz)
    fail("safety", "disabled_poll_hz must be within (0, rate_hz]");
  if (sf.enable_retries < 1) fail("safety", "enable_retries must be >= 1");
  if (sf.soft_start_s < 0.5) fail("safety", "soft_start_s must be >= 0.5");
  if (sf.soft_start_max_rate <= 0 || sf.soft_start_max_rate > 2.0)
    fail("safety", "soft_start_max_rate must be within (0, 2] rad/s");
  if (sf.temperature_fault_c <= sf.temperature_warn_c)
    fail("safety", "temperature_fault_c must be > temperature_warn_c");

  // ---- motors
  const YAML::Node motors = root["motors"];
  if (!motors || !motors.IsMap() || motors.size() == 0) fail("motors", "no motors defined");
  std::set<std::pair<int, int>> bus_ids;
  for (const auto& kv : motors) {
    MotorConfig m;
    m.name = kv.first.as<std::string>();
    const std::string w = "motors." + m.name;
    const YAML::Node n = kv.second;
    m.bus = req<std::string>(n, "bus", w);
    m.bus_index = c.findBus(m.bus);
    if (m.bus_index < 0) fail(w, "unknown bus '" + m.bus + "'");
    const int id = req<int>(n, "id", w);
    if (id < 1 || id > 127) fail(w, "id must be 1..127");
    m.id = static_cast<uint8_t>(id);
    if (!bus_ids.insert({m.bus_index, id}).second) fail(w, "duplicate CAN id on bus " + m.bus);
    if (!parseModel(req<std::string>(n, "model", w), m.model)) fail(w, "unknown model");
    const std::string role = req<std::string>(n, "role", w);
    if (role == "revolute") m.role = MotorRole::Revolute;
    else if (role == "prismatic") m.role = MotorRole::Prismatic;
    else if (role == "ankle") m.role = MotorRole::Ankle;
    else fail(w, "role must be revolute | prismatic | ankle");
    m.positive_direction = req<std::string>(n, "positive_direction", w);
    m.sign = signFromDirection(m.positive_direction, c.motor_native_positive, w);
    m.enabled = opt<bool>(n, "enabled", true, w);
    m.torque_limit = req<double>(n, "torque_limit", w);
    const ModelSpec& spec = modelSpec(m.model);
    if (m.torque_limit <= 0 || m.torque_limit > spec.t_max)
      fail(w, "torque_limit must be in (0, " + std::to_string(spec.t_max) + "] for " + spec.name);

    if (m.role == MotorRole::Revolute) {
      m.joint = loadJoint(n["joint"], w + ".joint");
      if (m.joint.kp > spec.kp_max || m.joint.kd > spec.kd_max || m.joint.damping_kd > spec.kd_max)
        fail(w, "kp/kd exceed the " + std::string(spec.name) + " range (kp<=" +
                    std::to_string(spec.kp_max) + ", kd<=" + std::to_string(spec.kd_max) + ")");
      if (std::abs(m.joint.min) > 2 * M_PI || std::abs(m.joint.max) > 2 * M_PI)
        fail(w, "joint range must be within +-2pi");
    } else if (m.role == MotorRole::Prismatic) {
      m.prismatic = loadPrismatic(n["prismatic"], w + ".prismatic");
      if (m.prismatic.kd > spec.kd_max) fail(w, "prismatic.kd exceeds model kd range");
      const double v_motor = m.prismatic.max_speed_mm_s / m.prismatic.lead_mm * 2 * M_PI;
      if (v_motor > spec.v_max) fail(w, "max_speed_mm_s exceeds motor velocity range");
    }
    c.motors.push_back(m);
  }

  // ---- measured ranges (degrees, raw motor angle as shown by tools/read_leg.py)
  const YAML::Node ranges = root["measured_ranges_deg"];
  if (ranges) {
    const std::string w = "measured_ranges_deg";
    if (!ranges.IsMap()) fail(w, "expected a mapping motor: [end, other end]");
    constexpr double kDeg = M_PI / 180.0;
    const double margin = finite(opt<double>(ranges, "margin", 6.0, w), w, "margin");
    if (margin < 0 || margin > 30) fail(w, "margin must be within 0..30 degrees");
    c.range_margin = margin * kDeg;
    const double ankle_margin = finite(opt<double>(ranges, "ankle_margin", margin, w), w, "ankle_margin");
    if (ankle_margin < 0 || ankle_margin > 30) fail(w, "ankle_margin must be within 0..30 degrees");
    c.ankle_range_margin = ankle_margin * kDeg;
    for (const auto& kv : ranges) {
      const auto name = kv.first.as<std::string>();
      if (name == "margin" || name == "ankle_margin") continue;
      const int mi = c.findMotor(name);
      if (mi < 0) fail(w, "unknown motor '" + name + "'");
      auto& m = c.motors[mi];
      if (!kv.second || kv.second.IsNull()) continue;  // not measured yet
      if (m.role == MotorRole::Prismatic) fail(w, name + " is prismatic: use min_mm / max_mm");
      std::vector<double> v;
      try {
        v = kv.second.as<std::vector<double>>();
      } catch (const std::exception&) {
        fail(w, name + " must be [end, other end] in degrees, or null");
      }
      if (v.size() != 2) fail(w, name + " must have exactly two numbers");
      for (double x : v)
        if (!std::isfinite(x) || std::abs(x) > 720) fail(w, name + ": angles must be within +-720 deg");
      m.raw_lo = std::min(v[0], v[1]) * kDeg;
      m.raw_hi = std::max(v[0], v[1]) * kDeg;
      if (m.raw_hi - m.raw_lo > 2.0 * M_PI - 0.7)
        fail(w, name + ": range must be smaller than ~320 deg so the motor turn can be resolved");
      const double mg = m.role == MotorRole::Ankle ? c.ankle_range_margin : c.range_margin;
      if (m.raw_hi - m.raw_lo - 2 * mg < 5 * kDeg)
        fail(w, name + ": less than 5 deg left after removing the margin at both ends");
      m.has_raw_range = true;
    }
  }

  // ---- ankles
  const YAML::Node ankles = root["ankles"];
  std::set<int> used;
  if (ankles && ankles.IsMap()) {
    for (const auto& kv : ankles) {
      AnkleConfig a;
      a.name = kv.first.as<std::string>();
      const std::string w = "ankles." + a.name;
      const YAML::Node n = kv.second;
      a.pitch_joint = req<std::string>(n, "pitch_joint", w);
      a.roll_joint = req<std::string>(n, "roll_joint", w);
      a.motor_a = c.findMotor(req<std::string>(n, "motor_left", w));
      a.motor_b = c.findMotor(req<std::string>(n, "motor_right", w));
      if (a.motor_a < 0 || a.motor_b < 0) fail(w, "motor_left / motor_right not found in motors");
      if (a.motor_a == a.motor_b) fail(w, "motor_left and motor_right must differ");
      for (int mi : {a.motor_a, a.motor_b}) {
        if (c.motors[mi].role != MotorRole::Ankle) fail(w, c.motors[mi].name + " must have role: ankle");
        if (!used.insert(mi).second) fail(w, c.motors[mi].name + " used by two ankles");
        c.motors[mi].ankle_index = static_cast<int>(c.ankles.size());
      }
      if (c.motors[a.motor_a].enabled != c.motors[a.motor_b].enabled)
        fail(w, "both ankle motors must be enabled or both disabled");
      a.pitch = loadJoint(n["pitch"], w + ".pitch");
      a.roll = loadJoint(n["roll"], w + ".roll");
      const std::string model = req<std::string>(n, "model", w);
      if (model == "linear") a.use_linkage = false;
      else if (model == "linkage") a.use_linkage = true;
      else fail(w, "model must be 'linear' or 'linkage'");
      const std::string gm = opt<std::string>(n, "gain_match", "mean", w);
      if (gm == "pitch") a.gain_match = GainMatch::Pitch;
      else if (gm == "roll") a.gain_match = GainMatch::Roll;
      else if (gm == "mean") a.gain_match = GainMatch::Mean;
      else fail(w, "gain_match must be pitch | roll | mean");
      const YAML::Node lin = n["linear"];
      if (!lin) fail(w, "linear section required (also used for sanity checks)");
      a.linear.a_pitch = req<double>(lin, "left_pitch", w + ".linear");
      a.linear.a_roll = req<double>(lin, "left_roll", w + ".linear");
      a.linear.b_pitch = req<double>(lin, "right_pitch", w + ".linear");
      a.linear.b_roll = req<double>(lin, "right_roll", w + ".linear");
      const double det = a.linear.a_pitch * a.linear.b_roll - a.linear.a_roll * a.linear.b_pitch;
      if (std::abs(det) < 0.1) fail(w + ".linear", "matrix is (nearly) singular");
      const YAML::Node lk = n["linkage"];
      if (a.use_linkage && !lk) fail(w, "model: linkage needs a linkage section");
      if (lk) {
        auto& L = a.linkage;
        const std::string wl = w + ".linkage";
        L.crank_mm = req<double>(lk, "crank_mm", wl);
        L.rod_mm = req<double>(lk, "rod_mm", wl);
        L.follower_mm = req<double>(lk, "follower_mm", wl);
        L.ground_mm = req<double>(lk, "ground_mm", wl);
        L.lateral_foot_mm = req<double>(lk, "lateral_foot_mm", wl);
        L.lateral_crank_mm = opt<double>(lk, "lateral_crank_mm", L.lateral_foot_mm, wl);
        L.crank_neutral_deg = req<double>(lk, "crank_neutral_deg", wl);
        L.ground_tilt_deg = opt<double>(lk, "ground_tilt_deg", 0.0, wl);
        const std::string asm_ = req<std::string>(lk, "assembly", wl);
        if (asm_ == "crossed") L.crossed = true;
        else if (asm_ == "open") L.crossed = false;
        else fail(wl, "assembly must be crossed | open");
        const std::string order = opt<std::string>(lk, "order", "roll_then_pitch", wl);
        if (order == "roll_then_pitch") L.roll_then_pitch = true;
        else if (order == "pitch_then_roll") L.roll_then_pitch = false;
        else fail(wl, "order must be roll_then_pitch | pitch_then_roll");
        L.crank_sign_a = opt<int>(lk, "crank_sign_left", 1, wl);
        L.crank_sign_b = opt<int>(lk, "crank_sign_right", 1, wl);
        if (std::abs(L.crank_sign_a) != 1 || std::abs(L.crank_sign_b) != 1)
          fail(wl, "crank signs must be +1 or -1");
      }
      c.ankles.push_back(a);
    }
  }
  for (size_t i = 0; i < c.motors.size(); ++i)
    if (c.motors[i].role == MotorRole::Ankle && c.motors[i].ankle_index < 0)
      fail("motors." + c.motors[i].name, "role ankle but not used by any ankle");

  // ---- unique joint names
  std::set<std::string> joints;
  for (const auto& m : c.motors) {
    if (m.role != MotorRole::Ankle && !joints.insert(m.name).second) fail("joints", "duplicate " + m.name);
  }
  for (const auto& a : c.ankles) {
    if (!joints.insert(a.pitch_joint).second) fail("joints", "duplicate " + a.pitch_joint);
    if (!joints.insert(a.roll_joint).second) fail("joints", "duplicate " + a.roll_joint);
  }

  // ---- observation order
  const YAML::Node order = root["observation_order"];
  if (order && order.IsSequence()) {
    std::set<std::string> seen;
    for (const auto& n : order) {
      const auto name = n.as<std::string>();
      if (!joints.count(name)) fail("observation_order", "unknown joint '" + name + "'");
      if (!seen.insert(name).second) fail("observation_order", "duplicate '" + name + "'");
      c.observation_order.push_back(name);
    }
    for (const auto& j : joints)
      if (!seen.count(j)) fail("observation_order", "joint '" + j + "' missing (list every joint)");
  }
  return c;
}

// ---------------------------------------------------------------- files

bool atomicWriteFile(const std::string& path, const std::string& content, std::string& err) {
  const std::string tmp = path + ".tmp";
  const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) {
    err = "cannot open " + tmp;
    return false;
  }
  size_t off = 0;
  while (off < content.size()) {
    const ssize_t n = ::write(fd, content.data() + off, content.size() - off);
    if (n <= 0) {
      ::close(fd);
      err = "write failed for " + tmp;
      return false;
    }
    off += static_cast<size_t>(n);
  }
  if (::fsync(fd) != 0) {
    ::close(fd);
    err = "fsync failed for " + tmp;
    return false;
  }
  ::close(fd);
  if (::rename(tmp.c_str(), path.c_str()) != 0) {
    err = "rename failed for " + path;
    return false;
  }
  // fsync the directory so the rename itself survives a power cut
  const auto slash = path.find_last_of('/');
  const std::string dir = slash == std::string::npos ? "." : path.substr(0, slash);
  const int dfd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if (dfd >= 0) {
    ::fsync(dfd);
    ::close(dfd);
  }
  return true;
}

std::optional<double> Calibration::get(const std::string& motor) const {
  const auto it = zero_offset.find(motor);
  return it == zero_offset.end() ? std::nullopt : it->second;
}

Calibration loadCalibration(const std::string& path) {
  Calibration c;
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile&) {
    return c;  // no file yet: nothing calibrated
  } catch (const std::exception& e) {
    throw std::runtime_error("cannot parse calibration file '" + path + "': " + e.what());
  }
  const YAML::Node z = root["zero_offsets"];
  if (z && z.IsMap()) {
    for (const auto& kv : z) {
      const auto name = kv.first.as<std::string>();
      if (!kv.second || kv.second.IsNull()) {
        c.zero_offset[name] = std::nullopt;
      } else {
        const double v = kv.second.as<double>();
        if (!std::isfinite(v) || std::abs(v) > 4 * M_PI)
          throw std::runtime_error("calibration: bad value for " + name);
        c.zero_offset[name] = v;
      }
    }
  }
  return c;
}

bool saveCalibration(const std::string& path, const Calibration& c, std::string& err) {
  std::ostringstream o;
  o << "# NOVA joint zero calibration. Written by: ros2 service call /nova/control/calibrate_zero\n"
    << "# Value = raw motor angle (rad, motor frame) at joint zero / flat-foot ankle neutral.\n"
    << "# null = NOT calibrated -> that joint cannot be enabled.\n"
    << "zero_offsets:\n";
  o << std::setprecision(9);
  for (const auto& [name, v] : c.zero_offset) {
    o << "  " << name << ": ";
    if (v) o << *v;
    else o << "null";
    o << "\n";
  }
  return atomicWriteFile(path, o.str(), err);
}

std::map<std::string, PrismaticState> loadPrismaticStates(const std::string& path) {
  std::map<std::string, PrismaticState> out;
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile&) {
    return out;
  } catch (const std::exception& e) {
    // A corrupt file must not crash the robot; every prismatic simply becomes un-homed.
    std::fprintf(stderr, "[nova] prismatic state file '%s' unreadable (%s): all prismatics UNHOMED\n",
                 path.c_str(), e.what());
    return out;
  }
  const YAML::Node p = root["prismatic"];
  if (!p || !p.IsMap()) return out;
  for (const auto& kv : p) {
    try {
      PrismaticState s;
      s.theta_abs = kv.second["theta_abs"].as<double>();
      s.zero_theta = kv.second["zero_theta"].as<double>();
      s.homed = kv.second["homed"].as<bool>();
      if (kv.second["still"]) s.still = kv.second["still"].as<bool>();
      if (kv.second["manual"]) s.manual = kv.second["manual"].as<bool>();
      if (std::isfinite(s.theta_abs) && std::isfinite(s.zero_theta)) out[kv.first.as<std::string>()] = s;
    } catch (const std::exception&) {
    }
  }
  return out;
}

bool savePrismaticStates(const std::string& path, const std::map<std::string, PrismaticState>& s,
                         std::string& err) {
  std::ostringstream o;
  o << "# NOVA prismatic (leadscrew) positions. Written automatically - do not edit while running.\n"
    << "# theta_abs: multi-turn motor angle [rad]; zero_theta: angle at 0 mm.\n"
    << "# still: false = saved while moving (not trusted at the next start); manual: set by hand.\n"
    << "prismatic:\n";
  o << std::setprecision(10);
  for (const auto& [name, st] : s) {
    o << "  " << name << ": {theta_abs: " << st.theta_abs << ", zero_theta: " << st.zero_theta
      << ", homed: " << (st.homed ? "true" : "false") << ", still: " << (st.still ? "true" : "false")
      << ", manual: " << (st.manual ? "true" : "false") << "}\n";
  }
  return atomicWriteFile(path, o.str(), err);
}

}  // namespace nova
