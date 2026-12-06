#include "nova_motor_core/controller.hpp"

#include <algorithm>
#include <cstdio>
#include <sstream>
#include <stdexcept>

namespace nova {

namespace {
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kWrapPeriod = 8.0 * M_PI;  // feedback loops inside -4pi..4pi (manual 4.2.3)

double ms(TimePoint a, TimePoint b) {
  return std::chrono::duration<double, std::milli>(a - b).count();
}
double clampd(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }

// Passthrough targets may lie far outside the joint range (the sim saturates torque there). Inside
// the range that is kept exactly; as the joint itself gets within `zone` of a limit, the part of
// the target beyond that limit fades out, so at the limit nothing pushes further into the
// hardware stop (and beyond it the target pulls back).
double softStop(double q_star, double q, double lo, double hi, double zone) {
  if (!std::isfinite(q)) return clampd(q_star, lo, hi);
  if (q_star > hi) return hi + (q_star - hi) * clampd((hi - q) / zone, 0.0, 1.0);
  if (q_star < lo) return lo + (q_star - lo) * clampd((q - lo) / zone, 0.0, 1.0);
  return q_star;
}

// Speed of a target that arrives as separate updates (policy at 50 Hz): change / time between
// changes. A change faster than vmax is a JUMP, not a motion (-> 0, so it gets ramped). No
// change for 50 ms -> the target stands still.
double goalVelocity(double goal, TimePoint now, double vmax, double& last, TimePoint& t, double& v) {
  using namespace std::chrono;
  if (!std::isfinite(last)) {
    last = goal;
    t = now;
    v = 0.0;
  } else if (goal != last) {
    const double dt = duration<double>(now - t).count();
    const double vi = dt > 1e-3 ? (goal - last) / dt : 0.0;
    v = (dt < 0.1 && std::abs(vi) <= vmax) ? vi : 0.0;
    last = goal;
    t = now;
  } else if (duration<double>(now - t).count() > 0.05) {
    v = 0.0;
  }
  return v;
}

// Moves pos (with speed vel) toward goal. goal_v = how fast the goal itself is moving (estimated
// from the policy's successive targets), so a smoothly moving target is followed WITHOUT lag.
// Speed <= vmax and acceleration <= amax while it catches up or brakes, and it never goes past
// the goal: a policy that jumps from 0.1 to 1.5 rad gets a smooth start, a cruise at vmax and a
// smooth stop at 1.5 instead of a step.
void rampStep(double goal, double goal_v, double vmax, double amax, double dt, double& pos, double& vel) {
  const double err = goal - pos;
  const double adt = amax * dt;
  // fastest speed from which it can still stop at the goal in whole ticks of dt
  const double brake = -0.5 * adt + std::sqrt(0.25 * adt * adt + 2.0 * amax * std::abs(err));
  const double vdes = clampd(goal_v + std::copysign(brake, err), -vmax, vmax);
  vel += clampd(vdes - vel, -adt, adt);
  const double next = pos + vel * dt;
  if ((goal - pos) * (goal - next) <= 0.0) {  // reaches the goal this tick: stay on it
    pos = goal;
    vel = clampd(goal_v, -vmax, vmax);
  } else {
    pos = next;
  }
}
// Limit brake. Moving toward a limit at speed v, a joint needs v^2 / (2 decel) to stop. Two parts:
//   1. the limit its TARGET may reach moves in by that braking distance (soft stop at hi_eff), so
//      the PD stops pulling toward the limit in time;
//   2. faster than the braking curve allows (v > sqrt(2 decel d) + 0.1, d = distance left): the
//      MOTOR brakes - MIT velocity target = the allowed speed, kd raised to tau_cap / (1 rad/s)
//      (at most kBrakeKdMax).
//      Done inside the motor's own fast loop, so it is stable even for a light joint (a Pi-side
//      position "wall" updated every 5 ms rings on a bare motor).
// At rest nothing changes, so holding and slow moves are untouched.
// Upper bound for the braking kd: a light joint (bare motor) with a very high kd rings even in the
// motor's fast loop (checked in a model at 2 kHz down to 0.02 kg*m^2).
constexpr double kBrakeKdMax = 40.0;
struct BrakeCmd {
  double target;
  double v_cmd = 0.0;
  double kd = 0.0;
  bool damping = false;  // part 2 active
};
BrakeCmd limitBrake(double target, double q, double v, double lo, double hi, double decel, double zone,
                    double tau_cap, double kd, double kd_max) {
  BrakeCmd b{target, 0.0, kd, false};
  if (!(decel > 0) || !std::isfinite(q) || !std::isfinite(v) || !std::isfinite(target) || v == 0.0) return b;
  const double s = v > 0 ? 1.0 : -1.0;
  const double d_stop = v * v / (2.0 * decel);
  if (s > 0 && target > hi - d_stop) b.target = softStop(target, q, lo, hi - d_stop, zone);
  if (s < 0 && target < lo + d_stop) b.target = softStop(target, q, lo + d_stop, hi, zone);
  const double left = s > 0 ? hi - q : q - lo;
  const double v_allowed = std::sqrt(2.0 * decel * std::max(left, 0.0));
  if (std::abs(v) > v_allowed + 0.1) {
    b.damping = true;
    b.v_cmd = s * v_allowed;
    b.kd = std::max(kd, std::min({tau_cap / 1.0, kd_max, kBrakeKdMax}));
  }
  return b;
}

std::string fmt(double v, int prec = 3) {
  char b[64];
  std::snprintf(b, sizeof(b), "%.*f", prec, v);
  return b;
}
}  // namespace

const char* modeName(RobotMode m) {
  switch (m) {
    case RobotMode::Disabled: return "DISABLED";
    case RobotMode::Enabling: return "ENABLING";
    case RobotMode::SoftStart: return "SOFT_START";
    case RobotMode::Standby: return "STANDBY";
    case RobotMode::Active: return "ACTIVE";
    case RobotMode::Damp: return "DAMP";
  }
  return "?";
}

// =====================================================================================
// construction
// =====================================================================================
Controller::Controller(const RobotConfig& cfg, std::vector<CanTransport*> transports,
                       Calibration cal, std::map<std::string, PrismaticState> pstates)
    : cfg_(cfg), base_cfg_(cfg), buses_(std::move(transports)), cal_(std::move(cal)), dt_(1.0 / cfg.rate_hz) {
  if (buses_.size() != cfg_.buses.size())
    throw std::runtime_error("controller: need one transport slot per configured bus");

  motors_.resize(cfg_.motors.size());
  for (size_t i = 0; i < cfg_.motors.size(); ++i) {
    auto& m = motors_[i];
    m.cfg = &cfg_.motors[i];
    m.spec = &modelSpec(m.cfg->model);
    const auto& bus = cfg_.buses[m.cfg->bus_index];
    m.bus = bus.enabled ? buses_[m.cfg->bus_index] : nullptr;
    m.active = bus.enabled && m.cfg->enabled && m.bus != nullptr;
    m.zero = cal_.get(m.cfg->name);
    m.poll_phase = static_cast<int>(i);
    motor_by_bus_id_[{m.cfg->bus_index, m.cfg->id}] = static_cast<int>(i);
  }

  // ---- joints in config order
  std::vector<JointRt> js;
  for (size_t i = 0; i < cfg_.motors.size(); ++i) {
    const auto& mc = cfg_.motors[i];
    if (mc.role == MotorRole::Revolute) {
      JointRt j;
      j.name = mc.name;
      j.kind = JointKind::Revolute;
      j.motor = static_cast<int>(i);
      j.jp = &mc.joint;
      js.push_back(j);
    } else if (mc.role == MotorRole::Prismatic) {
      JointRt j;
      j.name = mc.name;
      j.kind = JointKind::Prismatic;
      j.motor = static_cast<int>(i);
      js.push_back(j);
    }
  }
  for (size_t a = 0; a < cfg_.ankles.size(); ++a) {
    const auto& ac = cfg_.ankles[a];
    JointRt p, r;
    p.name = ac.pitch_joint;
    p.kind = JointKind::AnklePitch;
    p.ankle = static_cast<int>(a);
    p.jp = &ac.pitch;
    r.name = ac.roll_joint;
    r.kind = JointKind::AnkleRoll;
    r.ankle = static_cast<int>(a);
    r.jp = &ac.roll;
    js.push_back(p);
    js.push_back(r);
  }
  if (!cfg_.observation_order.empty()) {
    for (const auto& n : cfg_.observation_order)
      for (const auto& j : js)
        if (j.name == n) joints_.push_back(j);
  } else {
    joints_ = js;
  }
  for (size_t j = 0; j < joints_.size(); ++j) joint_by_name_[joints_[j].name] = static_cast<int>(j);

  // ---- ankles
  ankles_.resize(cfg_.ankles.size());
  for (size_t a = 0; a < cfg_.ankles.size(); ++a) {
    auto& ar = ankles_[a];
    ar.cfg = &cfg_.ankles[a];
    ar.kin = std::make_unique<AnkleKinematics>(*ar.cfg);
    ar.j_pitch = joint_by_name_.at(ar.cfg->pitch_joint);
    ar.j_roll = joint_by_name_.at(ar.cfg->roll_joint);
    ar.kp_motor = ar.kin->motorGain(ar.cfg->pitch.kp, ar.cfg->roll.kp);
    ar.kd_motor = ar.kin->motorGain(ar.cfg->pitch.kd, ar.cfg->roll.kd);
    ar.damp_kd_motor = ar.kin->motorGain(ar.cfg->pitch.damping_kd, ar.cfg->roll.damping_kd);
    for (int mi : {ar.cfg->motor_a, ar.cfg->motor_b}) {
      const auto& sp = modelSpec(cfg_.motors[mi].model);
      if (ar.kp_motor > sp.kp_max || ar.kd_motor > sp.kd_max || ar.damp_kd_motor > sp.kd_max)
        throw std::runtime_error("ankle " + ar.cfg->name + ": derived motor gains (kp=" +
                                 fmt(ar.kp_motor) + ", kd=" + fmt(ar.kd_motor) +
                                 ") exceed the motor model range");
    }
  }

  // ---- prismatic
  for (size_t j = 0; j < joints_.size(); ++j) {
    if (joints_[j].kind != JointKind::Prismatic) continue;
    PrisRt p;
    p.joint = static_cast<int>(j);
    p.motor = joints_[j].motor;
    const auto it = pstates.find(joints_[j].name);
    if (it != pstates.end()) p.st = it->second;
    p.last_bump_theta = p.st.theta_abs;
    pris_.push_back(p);
  }

  applyMeasuredRanges();

  inbox_pos_.assign(joints_.size(), NAN);
  inbox_has_.assign(joints_.size(), 0);

  // ---- black box columns: mode, estop, then per joint and per motor signals
  std::vector<std::string> cols = {"mode", "estop"};
  for (const auto& j : joints_)
    for (const char* f : {"pos", "vel", "eff", "target", "requested"}) cols.push_back(j.name + "." + f);
  for (const auto& m : motors_)
    for (const char* f : {"raw", "vel", "torque", "temp", "mode", "faults", "online", "drive", "kp", "cmd"})
      cols.push_back(m.cfg->name + "." + f);
  bb_.init(cols, static_cast<size_t>(cfg_.safety.blackbox_seconds * cfg_.rate_hz),
           static_cast<size_t>(cfg_.safety.blackbox_post_s * cfg_.rate_hz));
}

void Controller::externalFault(const std::string& reason) {
  std::lock_guard<std::mutex> lk(inbox_mtx_);
  if (inbox_faults_.size() < 16) inbox_faults_.push_back(reason);
}

void Controller::record(TimePoint now) {
  float* r = bb_.row();
  if (!r) return;
  size_t c = 0;
  r[c++] = static_cast<float>(mode_);
  r[c++] = estop_ ? 1.0f : 0.0f;
  for (const auto& j : joints_) {
    double tgt = j.target;
    if (j.kind == JointKind::Prismatic)
      for (const auto& p : pris_)
        if (&joints_[p.joint] == &j) tgt = p.target_mm;
    r[c++] = static_cast<float>(j.valid ? j.pos : NAN);
    r[c++] = static_cast<float>(j.valid ? j.vel : NAN);
    r[c++] = static_cast<float>(j.valid ? j.eff : NAN);
    r[c++] = static_cast<float>(tgt);
    r[c++] = static_cast<float>(j.requested);
  }
  for (const auto& m : motors_) {
    r[c++] = m.has_fb ? m.fb.position : NAN;
    r[c++] = m.has_fb ? m.fb.velocity : NAN;
    r[c++] = m.has_fb ? m.fb.torque : NAN;
    r[c++] = m.has_fb ? m.fb.temperature : NAN;
    r[c++] = m.fb.mode;
    r[c++] = m.fb.faults;
    r[c++] = m.online ? 1.0f : 0.0f;
    r[c++] = static_cast<float>(static_cast<int>(m.drive));
    r[c++] = m.send_mit ? m.c_kp : NAN;
    r[c++] = m.send_mit ? (m.c_kp > 0 ? m.c_pos : m.c_vel) : NAN;  // position or velocity command
  }
  bb_.commit(std::chrono::duration<double>(now - t0_).count());
}

int Controller::jointIndex(const std::string& name) const {
  const auto it = joint_by_name_.find(name);
  return it == joint_by_name_.end() ? -1 : it->second;
}

std::vector<std::string> Controller::startupReport() const {
  std::vector<std::string> out;
  for (const auto& b : cfg_.buses)
    out.push_back("bus " + b.name + " -> " + b.interface + (b.enabled ? "" : "  (DISABLED in config)"));
  for (const auto& m : motors_) {
    const auto& c = *m.cfg;
    std::string role = c.role == MotorRole::Revolute ? "revolute"
                       : c.role == MotorRole::Prismatic ? "prismatic" : "ankle";
    std::string line = c.name + ": " + c.bus + "/id " + std::to_string(c.id) + " " + m.spec->name +
                       " " + role + " +dir=" + c.positive_direction + " (sign " +
                       std::to_string(c.sign) + ") torque_limit=" + fmt(c.torque_limit, 1);
    if (c.role != MotorRole::Prismatic)
      line += m.zero ? " zero=" + fmt(*m.zero, 4) : " zero=UNCALIBRATED";
    if (!m.active) line += "  [inactive]";
    out.push_back(line);
    if (!m.range_error.empty()) out.push_back("  !! " + m.range_error);
  }
  for (const auto& j : joints_) {
    if (!j.jp) continue;
    std::string src = "from the config";
    if (j.kind == JointKind::Revolute && motors_[j.motor].cfg->has_raw_range)
      src = !motors_[j.motor].zero ? "measured_ranges_deg waits for calibration"
            : !motors_[j.motor].range_error.empty() ? "NOT USABLE: zero outside measured_ranges_deg"
                                                    : "measured_ranges_deg = the hardware";
    if ((j.kind == JointKind::AnklePitch || j.kind == JointKind::AnkleRoll) && ankles_[j.ankle].mlim)
      src = "how far this axis reaches alone: per-motor limits from measured_ranges_deg";
    out.push_back(j.name + ": limits [" + fmt(j.jp->min) + ", " + fmt(j.jp->max) + "] rad = [" +
                  fmt(j.jp->min * 180.0 / M_PI, 1) + ", " + fmt(j.jp->max * 180.0 / M_PI, 1) + "] deg (" +
                  src + "), default " + fmt(j.jp->default_pos));
    if (j.kind == JointKind::Revolute && cfg_.safety.limit_brake_decel > 0)
      out.push_back("  limit brake plans with " + fmt(brakeDecel(j), 1) + " rad/s^2 (" +
                    (j.jp->inertia > 0 ? "measured J " + fmt(j.jp->inertia, 3) + ", gravity " +
                                             fmt(j.jp->gravity, 1) + " N*m"
                                       : std::string("J unknown: scaled by the torque cap")) +
                    ", cap " + fmt(motors_[j.motor].cfg->torque_limit, 1) + " N*m)");
  }
  for (const auto& a : ankles_) {
    out.push_back(a.kin->describe());
    double gp, gr;
    a.kin->effectiveJointGains(a.kp_motor, gp, gr);
    out.push_back("  motor kp=" + fmt(a.kp_motor) + " kd=" + fmt(a.kd_motor) +
                  " -> joint kp pitch=" + fmt(gp) + " roll=" + fmt(gr) + " (requested " +
                  fmt(a.cfg->pitch.kp) + " / " + fmt(a.cfg->roll.kp) + ")");
    if (a.mlim)
      out.push_back("  per-motor limits (deg from flat, measured range minus " +
                    fmt((cfg_.ankle_range_margin >= 0 ? cfg_.ankle_range_margin : cfg_.range_margin) * 180.0 / M_PI, 1) +
                    " deg): motor_left " + fmt(a.mlo[0] * 180.0 / M_PI, 1) + " .. " + fmt(a.mhi[0] * 180.0 / M_PI, 1) +
                    ", motor_right " + fmt(a.mlo[1] * 180.0 / M_PI, 1) + " .. " + fmt(a.mhi[1] * 180.0 / M_PI, 1) +
                    "; pitch/roll limits = reach of each axis alone, combined poses clamped per motor");
  }
  for (const auto& p : pris_) {
    out.push_back(joints_[p.joint].name + ": persisted " +
                  (p.st.homed ? "HOMED theta_abs=" + fmt(p.st.theta_abs, 4) : std::string("UNHOMED")));
  }
  return out;
}

// =====================================================================================
// thread-safe API
// =====================================================================================
ActionResult Controller::submitActions(const std::vector<std::string>& names,
                                       const std::vector<double>& pos) {
  ActionResult r;
  std::lock_guard<std::mutex> lk(inbox_mtx_);
  for (size_t i = 0; i < names.size(); ++i) {
    const int j = jointIndex(names[i]);
    if (j < 0) {
      ++r.unknown;
      continue;
    }
    if (i >= pos.size() || !std::isfinite(pos[i])) {
      ++r.non_finite;
      continue;
    }
    inbox_pos_[j] = pos[i];
    inbox_has_[j] = 1;
    ++r.accepted;
  }
  return r;
}

std::future<CommandResult> Controller::request(Command c, std::vector<std::string> names) {
  auto req = std::make_unique<PendingRequest>();
  req->cmd = c;
  req->names = std::move(names);
  auto fut = req->done.get_future();
  std::lock_guard<std::mutex> lk(inbox_mtx_);
  inbox_req_.push_back(std::move(req));
  return fut;
}

Snapshot Controller::snapshot() const {
  std::lock_guard<std::mutex> lk(snap_mtx_);
  return snap_;
}

std::vector<std::string> Controller::drainEvents() {
  std::lock_guard<std::mutex> lk(ev_mtx_);
  std::vector<std::string> out;
  out.swap(events_);
  return out;
}

void Controller::event(const std::string& e) {
  last_event_ = e;
  std::lock_guard<std::mutex> lk(ev_mtx_);
  if (events_.size() < 500) events_.push_back(e);
}

// =====================================================================================
// CAN watchdog
// =====================================================================================
namespace {
// When a reset is worth asking for (seconds stuck) and how often. NoAck: the motors are unpowered;
// a reset cannot fix that, but ONE reset flushes the stale frames waiting in the TX queue (they
// would go out the moment the motors get power) and covers a driver that hung while passive.
constexpr double kResetAfterHungS = 2.0, kResetAfterBusOffS = 3.0, kResetAfterNoAckS = 10.0;
constexpr double kResetIntervalS = 20.0;
constexpr int kMaxResets = 3;
}  // namespace

double Controller::brakeDecel(const JointRt& j) const {
  const auto& m = motors_[j.motor];
  const double configured = j.jp->brake_decel > 0 ? j.jp->brake_decel : cfg_.safety.limit_brake_decel;
  return effectiveBrakeDecel(configured, m.cfg->torque_limit, m.spec->t_max, j.jp->inertia, j.jp->gravity);
}

void Controller::watchBuses(TimePoint now) {
  if (bus_watch_.size() < buses_.size()) bus_watch_.resize(buses_.size());
  for (size_t b = 0; b < buses_.size(); ++b) {
    if (!buses_[b] || !cfg_.buses[b].enabled) continue;
    auto& w = bus_watch_[b];
    const auto& st = buses_[b]->stats();
    const std::string& name = buses_[b]->name();
    if (st.tx_stuck_s == 0.0) {
      if (w.reported)
        event("CAN " + name + " is sending again" +
              (w.resets ? " (after " + std::to_string(w.resets) + " watchdog reset(s))" : std::string()));
      const TimePoint last = w.last_reset;  // keep: a bus that hangs again right away must not
      w = BusWatch{};                       // be reset in a tight loop
      w.last_reset = last;
      continue;
    }
    if (st.tx_stuck_s <= 1.0) continue;
    const StuckCause cause = classifyStuck(st);
    if (!w.reported || cause != w.cause) {
      event("WARNING: CAN TX stuck (" + std::string(stuckCauseName(cause)) + ") - " + busStuckHint(name, st));
      w.reported = true;
      w.cause = cause;
    }
    if (w.gave_up) continue;
    double after = kResetAfterNoAckS;
    int max_resets = 1;
    if (cause == StuckCause::DriverHung) after = kResetAfterHungS, max_resets = kMaxResets;
    else if (cause == StuckCause::BusOff) after = kResetAfterBusOffS, max_resets = kMaxResets;
    else if (cause == StuckCause::None || cause == StuckCause::NotOpen) continue;  // reopen handles it
    const bool waited = w.last_reset == TimePoint{} ||
                        now - w.last_reset >= std::chrono::duration<double>(kResetIntervalS);
    if (st.tx_stuck_s < after || w.resets >= max_resets) {
      if (w.resets >= kMaxResets && waited) {
        w.gave_up = true;
        event("ERROR: CAN " + name + " still stuck after " + std::to_string(w.resets) +
              " watchdog resets - reboot the Pi (motors are limp: their CAN timeout)");
      }
      continue;
    }
    if (!waited) continue;  // also rate-limits retries when the service is missing
    w.last_reset = now;
    if (buses_[b]->requestReset()) {
      ++w.resets;
      event("CAN watchdog: re-initialising " + name + " (" + stuckCauseName(cause) + ", attempt " +
            std::to_string(w.resets) + ")");
    } else if (!w.told_no_service) {
      w.told_no_service = true;
      event("WARNING: CAN watchdog service not running, cannot reset " + name +
            " - install it: sudo src/nova_control/systemd/install_services.sh (until then: reboot)");
    }
  }
}

// =====================================================================================
// tick
// =====================================================================================
void Controller::tick(TimePoint now) {
  ++tick_;
  drain(now);
  watchBuses(now);
  updateLinks(now);
  processRequests(now);
  resolveFrames();
  updateJoints();
  safetyChecks(now);
  runMode(now);
  computeCommands(now);
  sendFrames(now);
  bookkeepPrismatic(now);
  record(now);
  publishSnapshot(now);
}

void Controller::drain(TimePoint now) {
  for (size_t b = 0; b < buses_.size(); ++b) {
    if (!buses_[b] || !cfg_.buses[b].enabled) continue;
    buses_[b]->service(now);
    CanFrame f;
    for (int n = 0; n < 512 && buses_[b]->recv(f); ++n) onFrame(static_cast<int>(b), f, now);
  }
}

void Controller::onFrame(int bus, const CanFrame& f, TimePoint now) {
  if (!f.extended) return;
  const uint8_t type = frameType(f);
  // We never receive our own transmissions, so a host->motor command on the bus means ANOTHER
  // program is driving motors (old node, motor studio, ...). Two controllers = unsafe.
  if (type == kMitControl || type == kEnable || type == kStop || type == kSetZero ||
      type == kParamWrite || (type == kParamRead && (f.id & 0xFF) != kHostId)) {
    if (!foreign_seen_ || ms(now, *foreign_seen_) > 1000.0)
      event("WARNING: another program is sending motor commands on bus " + cfg_.buses[bus].name +
            " (stop gr0x-motor / my-robot / motor_studio)");
    foreign_seen_ = now;
    return;
  }
  const auto it = motor_by_bus_id_.find({bus, frameMotorId(f)});
  if (it == motor_by_bus_id_.end()) return;
  MotorRt& m = motors_[it->second];
  if (!m.active) return;

  if (type == kFeedback) {
    const auto fb = decodeFeedback(f, *m.spec);
    if (!fb) return;
    // A motor that rebooted (e-stop / brown-out) comes back with a NEW position frame
    // (power-on range 0..2pi). Any silence longer than a few poll periods is therefore treated
    // as a possible reboot: start a fresh continuous angle and re-resolve the turn count.
    // (Prismatic joints re-resolve from the remembered multi-turn angle, so nothing is lost.)
    const double gap_ms = std::max(cfg_.safety.feedback_lost_ms,
                                   3.0 * 1000.0 / cfg_.safety.disabled_poll_hz);
    const bool gap = !m.has_fb || ms(now, m.fb_time) > gap_ms;
    if (!m.cont_init || gap) {
      m.cont = fb->position;
      m.cont_init = true;
      m.frame_valid = false;
      m.frame_error.clear();
    } else {
      double d = fb->position - m.last_raw;
      d -= kWrapPeriod * std::round(d / kWrapPeriod);
      // A jump the motor cannot physically make in the elapsed time means its position frame
      // changed (reboot): re-resolve instead of integrating a fake motion of whole turns.
      const double elapsed_s = std::max(ms(now, m.fb_time), 5.0) / 1000.0;
      const double plausible = 1.5 * m.spec->v_max * elapsed_s + 0.2;
      if (std::abs(d) > plausible) {
        m.cont = fb->position;
        m.frame_valid = false;
        m.frame_error.clear();
        event(m.cfg->name + ": position jumped by " + fmt(d) + " rad (motor reboot?) - re-resolving");
      } else {
        m.cont += d;
      }
    }
    m.last_raw = fb->position;
    m.fb = *fb;
    m.has_fb = true;
    m.fb_time = now;
    if (m.drive == Drive::Enabling && m.step_sent && m.step < m.steps.size()) {
      const auto& st = m.steps[m.step];
      if (st.expect == ReplyKind::Feedback) {
        if (!st.expect_run || fb->mode == kModeRun) m.reply_ok = true;
      }
    }
  } else if (type == kParamRead) {
    const auto r = decodeParamReply(f);
    if (!r) return;
    if (m.drive == Drive::Enabling && m.step_sent && m.step < m.steps.size()) {
      const auto& st = m.steps[m.step];
      if (st.expect == ReplyKind::Param && st.param == r->index) {
        bool good = r->ok;
        if (good) {
          if (st.check_float) good = std::abs(r->asFloat() - st.expect_float) < 1e-3f;
          else if (st.param == param::kRunMode) good = r->asU8() == static_cast<uint8_t>(st.expect_raw);
          else good = r->raw == st.expect_raw;
        }
        if (good) m.reply_ok = true;
        else m.reply_bad = true;
      }
    }
  } else if (type == kFaultReport) {
    const auto r = decodeFaultReport(f);
    if (r) m.fault_report = r->faults;
  }
}

void Controller::updateLinks(TimePoint now) {
  for (auto& m : motors_) {
    if (!m.active) continue;
    const double limit =
        m.drive == Drive::On ? cfg_.safety.feedback_lost_ms : cfg_.safety.offline_after_ms;
    m.online = m.has_fb && ms(now, m.fb_time) <= limit;
  }
}

// =====================================================================================
// requests
// =====================================================================================
void Controller::processRequests(TimePoint now) {
  std::vector<std::unique_ptr<PendingRequest>> reqs;
  std::vector<std::string> ext;
  std::vector<double> pos;
  std::vector<char> has;
  {
    std::lock_guard<std::mutex> lk(inbox_mtx_);
    reqs.swap(inbox_req_);
    ext.swap(inbox_faults_);
    pos = inbox_pos_;
    has = inbox_has_;
    std::fill(inbox_has_.begin(), inbox_has_.end(), 0);
  }
  for (auto& r : reqs) {
    CommandResult res = handle(r->cmd, r->names, now);
    r->done.set_value(std::move(res));
  }
  for (const auto& e : ext) faultToDamp("external: " + e, now);
  bool revolute_action = false;
  for (size_t j = 0; j < joints_.size(); ++j) {
    if (!has[j]) continue;
    auto& jt = joints_[j];
    if (jt.kind == JointKind::Prismatic) {
      if (mode_ == RobotMode::Standby || mode_ == RobotMode::Active) jt.requested = pos[j];
    } else if (mode_ == RobotMode::Active) {
      jt.requested = pos[j];
      revolute_action = true;
    }
  }
  if (revolute_action) last_action_ = now;
}

bool Controller::motorUsable(const MotorRt& m, std::string& why) const {
  if (!m.online) {
    why = "offline (no feedback - powered? right bus/id?)";
    if (m.bus && m.bus->stats().tx_stuck_s > 1.0)
      why = "offline: nothing sent on its bus for " + fmt(m.bus->stats().tx_stuck_s, 0) + " s - " +
            busStuckHint(m.bus->name(), m.bus->stats());
    return false;
  }
  if (m.cfg->role != MotorRole::Prismatic && !m.zero) {
    why = "not calibrated (run calibrate_zero or set it in the calibration file)";
    return false;
  }
  if (!m.range_error.empty()) {
    why = m.range_error;
    return false;
  }
  if (!m.frame_valid) {
    why = m.frame_error.empty() ? "position not resolved yet" : m.frame_error;
    return false;
  }
  return true;
}

CommandResult Controller::handle(Command c, const std::vector<std::string>& names, TimePoint now) {
  CommandResult res;
  switch (c) {
    case Command::Enable: {
      if (estop_) {
        res.message = "software e-stop latched: call clear_estop first";
        return res;
      }
      if (mode_ != RobotMode::Disabled && mode_ != RobotMode::Damp) {
        res.message = std::string("cannot enable from ") + modeName(mode_);
        return res;
      }
      if (foreign_seen_ && ms(now, *foreign_seen_) < 2000.0) {
        res.message = "another program is commanding motors on the CAN bus - stop it first";
        return res;
      }
      std::string problems;
      int n_active = 0;
      for (const auto& m : motors_) {
        if (!m.active) continue;
        ++n_active;
        std::string why;
        if (m.drive != Drive::On && !motorUsable(m, why)) problems += "\n  " + m.cfg->name + ": " + why;
      }
      if (n_active == 0) {
        res.message = "no active motors (check buses.*.enabled and motors.*.enabled)";
        return res;
      }
      if (!problems.empty()) {
        res.message = "refusing to enable:" + problems;
        return res;
      }
      int n = 0;
      for (auto& m : motors_) {
        if (!m.active) continue;
        m.lost = false;
        m.revive_attempts = 0;
        if (m.drive != Drive::On) {
          m.faulted = false;
          m.fault_reason.clear();
          startEnable(m);
          ++n;
        }
      }
      setMode(RobotMode::Enabling, "operator enable", now);
      res.ok = true;
      res.message = "enabling " + std::to_string(n) + " motor(s)";
      return res;
    }
    case Command::Arm: {
      if (mode_ != RobotMode::Standby) {
        res.message = std::string("arm only from STANDBY (now ") + modeName(mode_) + ")";
        return res;
      }
      for (auto& j : joints_)
        if (j.kind != JointKind::Prismatic) j.requested = NAN;  // never apply stale actions
      last_action_ = now;
      setMode(RobotMode::Active, "operator arm", now);
      res.ok = true;
      res.message = "ACTIVE: following /nova/actions";
      return res;
    }
    case Command::Disarm: {
      if (mode_ != RobotMode::Active) {
        res.message = "not ACTIVE";
        return res;
      }
      setMode(RobotMode::Standby, "operator disarm", now);
      res.ok = true;
      res.message = "STANDBY: holding current targets";
      return res;
    }
    case Command::Damp: {
      if (mode_ == RobotMode::Disabled) {
        res.message = "motors are disabled";
        return res;
      }
      setMode(RobotMode::Damp, "operator damp", now);
      res.ok = true;
      res.message = "DAMP";
      return res;
    }
    case Command::Disable: {
      setMode(RobotMode::Disabled, "operator disable", now);
      res.ok = true;
      res.message = "DISABLED";
      return res;
    }
    case Command::Estop: {
      estop_ = true;
      estop_since_ = now;
      if (mode_ != RobotMode::Disabled) setMode(RobotMode::Damp, "SOFTWARE E-STOP", now);
      res.ok = true;
      res.message = "e-stop latched";
      return res;
    }
    case Command::ClearEstop: {
      estop_ = false;
      res.ok = true;
      res.message = "e-stop cleared (motors stay as they are; enable again if needed)";
      return res;
    }
    case Command::ClearFaults: {
      if (mode_ != RobotMode::Disabled && mode_ != RobotMode::Damp) {
        res.message = "clear_faults only in DISABLED or DAMP";
        return res;
      }
      for (auto& m : motors_) {
        if (!m.active) continue;
        m.faulted = false;
        m.lost = false;
        m.revive_attempts = 0;
        m.fault_reason.clear();
        m.fault_report = 0;
        if (m.drive == Drive::Off) m.pending_clear = true;
      }
      res.ok = true;
      res.message = "fault flags cleared";
      return res;
    }
    case Command::CalibrateZero: {
      if (mode_ != RobotMode::Disabled) {
        res.message = "calibrate_zero only in DISABLED (motors limp, hold the pose by hand/jig)";
        return res;
      }
      std::vector<int> motors_to_cal;
      std::vector<std::string> list = names;
      if (list.empty())
        for (const auto& j : joints_)
          if (j.kind != JointKind::Prismatic) list.push_back(j.name);
      for (const auto& n : list) {
        const int j = jointIndex(n);
        if (j < 0) {
          res.message = "unknown joint '" + n + "'";
          return res;
        }
        const auto& jt = joints_[j];
        if (jt.kind == JointKind::Prismatic) {
          res.message = n + " is prismatic: use prismatic_set_zero";
          return res;
        }
        std::vector<int> ms_ = jt.kind == JointKind::Revolute
                                   ? std::vector<int>{jt.motor}
                                   : std::vector<int>{ankles_[jt.ankle].cfg->motor_a,
                                                      ankles_[jt.ankle].cfg->motor_b};
        for (int mi : ms_) {
          if (!motors_[mi].active) continue;  // inactive (e.g. other leg unplugged): skip
          if (!motors_[mi].online || !motors_[mi].cont_init) {
            res.message = motors_[mi].cfg->name + " is offline: cannot calibrate";
            return res;
          }
          if (std::find(motors_to_cal.begin(), motors_to_cal.end(), mi) == motors_to_cal.end())
            motors_to_cal.push_back(mi);
        }
      }
      if (motors_to_cal.empty()) {
        res.message = "nothing to calibrate (all listed motors inactive)";
        return res;
      }
      std::string msg = "calibrated:";
      for (int mi : motors_to_cal) {
        auto& m = motors_[mi];
        m.zero = m.cont;
        cal_.zero_offset[m.cfg->name] = m.cont;
        m.frame_valid = false;
        m.frame_error.clear();
        msg += " " + m.cfg->name + "=" + fmt(m.cont, 4);
      }
      applyMeasuredRanges();
      event(msg);
      res.ok = true;
      res.message = msg;
      res.new_calibration = cal_;
      return res;
    }
    case Command::PrismaticSetZero: {
      std::vector<PrisRt*> sel;
      for (auto& p : pris_) {
        const auto& jn = joints_[p.joint].name;
        if (names.empty() || std::find(names.begin(), names.end(), jn) != names.end()) sel.push_back(&p);
      }
      for (const auto& n : names) {
        const int j = jointIndex(n);
        if (j < 0 || joints_[j].kind != JointKind::Prismatic) {
          res.message = "'" + n + "' is not a prismatic joint";
          return res;
        }
      }
      std::vector<PrisRt*> todo;
      for (auto* p : sel) {
        auto& m = motors_[p->motor];
        if (!m.active) continue;
        if (!m.online || !m.cont_init) {
          res.message = m.cfg->name + " is offline";
          return res;
        }
        // The leadscrew is not back-drivable: it only moves when we drive it (v_cmd). The speed
        // reading is a sanity check only; a still, disabled RS00 reads up to ~0.15 rad/s of
        // noise (seen on the bench), so the threshold sits well above that. 0.5 rad/s = 0.64 mm/s.
        if (std::abs(m.fb.velocity) > 0.5 || std::abs(p->v_cmd_mm_s) > 0) {
          res.message = m.cfg->name + " is moving (" + fmt(m.fb.velocity, 2) + " rad/s)";
          return res;
        }
        todo.push_back(p);
      }
      if (todo.empty()) {
        res.message = "no active prismatic joints selected";
        return res;
      }
      std::string msg = "prismatic zero set:";
      for (auto* p : todo) {
        auto& m = motors_[p->motor];
        if (!m.frame_valid) {
          m.frame_offset = 0.0;
          m.frame_valid = true;
        }
        p->st.theta_abs = m.theta();
        p->st.zero_theta = m.theta();
        p->st.homed = true;
        p->st.still = true;
        p->st.manual = false;
        p->recheck_theta = NAN;
        p->settled = false;
        p->ref_mm = NAN;
        p->ref_v = 0.0;
        p->jammed = false;
        p->target_mm = 0.0;
        joints_[p->joint].requested = NAN;
        bumpPrismatic(*p, now);
        msg += " " + m.cfg->name;
      }
      event(msg);
      res.ok = true;
      res.message = msg;
      return res;
    }
    case Command::DumpBlackbox: {
      bb_.trigger("operator request", std::chrono::duration<double>(now - t0_).count());
      res.ok = true;
      res.message = "black box capture requested (written after blackbox_post_s)";
      return res;
    }
  }
  res.message = "unknown command";
  return res;
}

// =====================================================================================
// measured mechanical ranges -> joint limits
// =====================================================================================
// measured_ranges_deg is written in RAW motor angle, so it describes the physical stops. Joint
// limits depend on the joint zero, so they are derived here from range + calibration, and again
// after every calibration: moving the zero never moves the physical limits.
void Controller::applyMeasuredRanges() {
  // range relative to the zero, in joint-positive motor direction, margin removed. Ankle motors
  // keep their own (larger) margin: the ends of their range are near the linkage singularity.
  const auto relative = [&](const MotorRt& m, double& lo, double& hi, std::string& err) {
    const auto& mc = *m.cfg;
    const double margin = (mc.role == MotorRole::Ankle && cfg_.ankle_range_margin >= 0)
                              ? cfg_.ankle_range_margin
                              : cfg_.range_margin;
    const double centre = 0.5 * (mc.raw_lo + mc.raw_hi);
    // the same physical zero can be recorded on another motor turn
    const double z = centre + std::remainder(*m.zero - centre, kTwoPi);
    if (z < mc.raw_lo || z > mc.raw_hi) {
      err = "joint zero (" + fmt(*m.zero * 180.0 / M_PI, 1) + " deg) is outside its measured range [" +
            fmt(mc.raw_lo * 180.0 / M_PI, 1) + ", " + fmt(mc.raw_hi * 180.0 / M_PI, 1) +
            "] deg: recalibrate or fix measured_ranges_deg";
      return false;
    }
    lo = mc.raw_lo + margin - z;
    hi = mc.raw_hi - margin - z;
    if (mc.sign < 0) {
      const double t = lo;
      lo = -hi;
      hi = -t;
    }
    return true;
  };

  for (size_t i = 0; i < motors_.size(); ++i) {
    auto& m = motors_[i];
    m.range_error.clear();
    if (m.cfg->role != MotorRole::Revolute) continue;
    auto& jp = cfg_.motors[i].joint;
    jp = base_cfg_.motors[i].joint;
    double lo, hi;
    if (!m.cfg->has_raw_range || !m.zero || !relative(m, lo, hi, m.range_error)) continue;
    // The MEASURED range (the real hardware stops, minus the margin) is the limit; the config
    // min/max only apply to joints that were never measured (JP 2026-11-23: limits must come from
    // the hardware, not from the sim - hip roll / yaw were capped at the sim's +-0.79 rad).
    if (hi - lo < 0.05) {
      m.range_error = "measured range minus margin is empty: check measured_ranges_deg and the margin";
      continue;
    }
    jp.min = lo;
    jp.max = hi;
    jp.default_pos = clampd(jp.default_pos, lo, hi);
  }

  // Ankles: the real limit is per MOTOR (pitch and roll share both motors). Each motor keeps its
  // measured range minus the ankle margin: every ankle target is clamped motor by motor in
  // computeCommands. The pitch / roll joint limits become how far each axis reaches with the other
  // at 0 (inside the config's box): what one joint alone can do. (Was: the whole box shrunk until
  // all four corners fit, which left the sim's default pitch on the limit.)
  for (size_t a = 0; a < ankles_.size(); ++a) {
    auto& ac = cfg_.ankles[a];
    const auto& base = base_cfg_.ankles[a];
    auto& ar = ankles_[a];
    ac.pitch = base.pitch;
    ac.roll = base.roll;
    ar.mlim = false;
    MotorRt* mm[2] = {&motors_[ac.motor_a], &motors_[ac.motor_b]};
    double lo[2] = {-1e9, -1e9}, hi[2] = {1e9, 1e9};
    bool any = false, bad = false;
    for (int k = 0; k < 2; ++k) {
      if (!mm[k]->cfg->has_raw_range || !mm[k]->zero) continue;
      any = true;
      if (!relative(*mm[k], lo[k], hi[k], mm[k]->range_error)) bad = true;
    }
    if (!any || bad) continue;
    const auto fits = [&](double p, double r) {
      double m0, m1;
      return ar.kin->inverse(p, r, m0, m1) && m0 >= lo[0] && m0 <= hi[0] && m1 >= lo[1] && m1 <= hi[1];
    };
    if (!fits(0.0, 0.0)) {
      for (auto* m : mm)
        m->range_error = "ankle neutral is too close to the end of a measured motor range: "
                         "recalibrate with the foot flat or fix measured_ranges_deg";
      continue;
    }
    // how far one axis reaches (other axis 0), never past the config's limit
    const auto reach = [&](bool pitch, double limit) {
      constexpr int kSteps = 2000;
      double best = 0.0;
      for (int i = 1; i <= kSteps; ++i) {
        const double v = limit * i / kSteps;
        if (!(pitch ? fits(v, 0.0) : fits(0.0, v))) break;
        best = v;
      }
      return best;
    };
    ac.pitch.min = reach(true, base.pitch.min);
    ac.pitch.max = reach(true, base.pitch.max);
    ac.roll.min = reach(false, base.roll.min);
    ac.roll.max = reach(false, base.roll.max);
    for (int k = 0; k < 2; ++k) {
      ar.mlo[k] = lo[k];
      ar.mhi[k] = hi[k];
    }
    ar.mlim = true;
    ac.pitch.default_pos = clampd(ac.pitch.default_pos, ac.pitch.min, ac.pitch.max);
    ac.roll.default_pos = clampd(ac.roll.default_pos, ac.roll.min, ac.roll.max);
    // the default POSE (both together) must fit too: pull it toward flat until it does
    for (int i = 0; i < 100 && !fits(ac.pitch.default_pos, ac.roll.default_pos); ++i) {
      ac.pitch.default_pos *= 0.95;
      ac.roll.default_pos *= 0.95;
    }
  }
}

// =====================================================================================
// position frames
// =====================================================================================
void Controller::resolveFrames() {
  const double slack = cfg_.safety.branch_slack;
  // revolute + prismatic
  for (auto& m : motors_) {
    if (!m.active || !m.online || !m.cont_init || m.frame_valid) continue;
    if (m.cfg->role == MotorRole::Revolute) {
      if (!m.zero) continue;
      const auto& jp = m.cfg->joint;
      const double centre = 0.5 * (jp.min + jp.max);
      bool found = false;
      double best_k = 0, best_d = 1e9;
      for (int k = -4; k <= 4; ++k) {
        const double j = m.cfg->sign * (m.cont + kTwoPi * k - *m.zero);
        if (j < jp.min - slack || j > jp.max + slack) continue;
        if (std::abs(j - centre) < best_d) {
          best_d = std::abs(j - centre);
          best_k = k;
          found = true;
        }
      }
      // Not near its limits: if it is inside the MEASURED mechanical range (the physical stops),
      // the turn is still unambiguous (range < 2pi). Accept it; the soft start brings it back
      // slowly from where it is (JP 2026-11-23: start from any pose the leg can physically be in).
      bool outside_limits = false;
      if (!found && m.cfg->has_raw_range) {
        for (int k = -4; k <= 4; ++k) {
          const double raw = m.cont + kTwoPi * k;
          if (raw < m.cfg->raw_lo - slack || raw > m.cfg->raw_hi + slack) continue;
          best_k = k;
          found = outside_limits = true;
          break;
        }
      }
      if (found) {
        m.frame_offset = kTwoPi * best_k;
        m.frame_valid = true;
        m.frame_error.clear();
        if (outside_limits) {
          const double j = m.cfg->sign * (m.cont + kTwoPi * best_k - *m.zero);
          event(m.cfg->name + ": at " + fmt(j * 180.0 / M_PI, 1) + " deg, outside its limits [" +
                fmt(jp.min * 180.0 / M_PI, 1) + ", " + fmt(jp.max * 180.0 / M_PI, 1) +
                "] deg but inside its measured range: the soft start will bring it back slowly");
        }
      } else if (m.frame_error.empty()) {
        const double j = m.cfg->sign * (std::remainder(m.cont - *m.zero, kTwoPi));
        m.frame_error = "joint position " + fmt(j) + " rad is outside [" + fmt(jp.min) + ", " +
                        fmt(jp.max) + "] (+-" + fmt(slack) + "): wrong zero/direction or joint out of range" +
                        (m.cfg->has_raw_range ? " (also outside measured_ranges_deg)" : "");
        event(m.cfg->name + ": " + m.frame_error);
      }
    } else if (m.cfg->role == MotorRole::Prismatic) {
      PrisRt* p = nullptr;
      for (auto& pr : pris_)
        if (&motors_[pr.motor] == &m) p = &pr;
      if (!p) continue;
      if (p->st.homed && p->st.manual) {
        // typed by hand (tools/leadscrew_set.py): the nearest turn wins, whatever the offset
        const double k = std::round((p->st.theta_abs - m.cont) / kTwoPi);
        const double theta = m.cont + kTwoPi * k;
        const double mm_per_rad = m.cfg->prismatic.lead_mm / kTwoPi * m.cfg->sign;
        event(m.cfg->name + ": position set by hand (" + fmt((p->st.theta_abs - p->st.zero_theta) * mm_per_rad, 2) +
              " mm): the motor's angle puts it at " + fmt((theta - p->st.zero_theta) * mm_per_rad, 2) + " mm -> HOMED");
        p->st.theta_abs = theta;
        p->st.manual = false;
        p->st.still = true;
        p->recheck_theta = NAN;
        m.frame_offset = kTwoPi * k;
        bumpPrismatic(*p, Clock::now());
      } else if (p->st.homed && !p->st.still) {
        event(m.cfg->name + ": its position was last saved while it MOVED (crash or power cut?): the turn "
              "count cannot be trusted -> UNHOMED. Node stopped: tools/leadscrew_set.py " + m.cfg->name +
              " <mm>, or retract it and run prismatic_set_zero");
        p->st.homed = false;
        p->recheck_theta = NAN;
        m.frame_offset = 0.0;
        bumpPrismatic(*p, Clock::now());   // the file says UNHOMED too
      } else if (p->st.homed) {
        const double k = std::round((p->st.theta_abs - m.cont) / kTwoPi);
        const double theta = m.cont + kTwoPi * k;
        if (std::abs(theta - p->st.theta_abs) > 0.6) {
          event(m.cfg->name + ": motor angle does not match the remembered position (off by " +
                fmt(theta - p->st.theta_abs) + " rad) -> UNHOMED, run prismatic_set_zero");
          p->st.homed = false;
          p->recheck_theta = p->st.theta_abs;
          m.frame_offset = 0.0;
        } else {
          m.frame_offset = kTwoPi * k;
        }
      } else if (std::isfinite(p->recheck_theta)) {
        // the frame changed again since the failed check: maybe THIS reading is the real one
        const double k = std::round((p->recheck_theta - m.cont) / kTwoPi);
        const double theta = m.cont + kTwoPi * k;
        if (std::abs(theta - p->recheck_theta) <= 0.6) {
          event(m.cfg->name + ": motor angle matches the remembered position after all (off by " +
                fmt(theta - p->recheck_theta) + " rad) -> HOMED again");
          p->st.homed = true;
          p->st.theta_abs = theta;
          p->recheck_theta = NAN;
          m.frame_offset = kTwoPi * k;
          bumpPrismatic(*p, Clock::now());
        } else {
          m.frame_offset = 0.0;
        }
      } else {
        m.frame_offset = 0.0;
      }
      m.frame_valid = true;
    }
  }
  // ankles: both motors together
  for (auto& a : ankles_) {
    auto& ma = motors_[a.cfg->motor_a];
    auto& mb = motors_[a.cfg->motor_b];
    if (!ma.active || !mb.active) continue;
    if (ma.frame_valid && mb.frame_valid) continue;
    if (!ma.online || !mb.online || !ma.cont_init || !mb.cont_init || !ma.zero || !mb.zero) continue;
    double rel[2];
    double off[2];
    MotorRt* mm[2] = {&ma, &mb};
    for (int i = 0; i < 2; ++i) {
      const double d = mm[i]->cont - *mm[i]->zero;
      const double k = -std::round(d / kTwoPi);
      off[i] = kTwoPi * k;
      rel[i] = mm[i]->cfg->sign * (d + off[i]);
    }
    double p, r;
    const auto& pc = a.cfg->pitch;
    const auto& rc = a.cfg->roll;
    if (a.kin->forward(rel[0], rel[1], 0, 0, p, r) && p >= pc.min - slack && p <= pc.max + slack &&
        r >= rc.min - slack && r <= rc.max + slack) {
      for (int i = 0; i < 2; ++i) {
        mm[i]->frame_offset = off[i];
        mm[i]->frame_valid = true;
        mm[i]->frame_error.clear();
      }
      a.seed_p = p;
      a.seed_r = r;
    } else if (ma.frame_error.empty()) {
      const std::string e = "ankle pose (pitch " + fmt(p) + ", roll " + fmt(r) +
                             ") outside its range: wrong zero/direction/ankle matrix?";
      ma.frame_error = mb.frame_error = e;
      event(a.cfg->name + ": " + e);
    }
  }
}

void Controller::updateJoints() {
  for (auto& j : joints_) {
    j.valid = false;
    if (j.kind == JointKind::Revolute) {
      const auto& m = motors_[j.motor];
      if (m.active && m.online && m.frame_valid && m.zero) {
        j.pos = m.cfg->sign * (m.theta() - *m.zero);
        j.vel = m.cfg->sign * m.fb.velocity;
        j.eff = m.cfg->sign * m.fb.torque;
        j.valid = true;
      }
    } else if (j.kind == JointKind::Prismatic) {
      for (auto& p : pris_) {
        if (p.joint != &j - &joints_[0]) continue;
        const auto& m = motors_[p.motor];
        const auto& pp = m.cfg->prismatic;
        if (m.active && m.frame_valid && m.online && p.st.homed) {
          p.mm = m.cfg->sign * (m.theta() - p.st.zero_theta) / kTwoPi * pp.lead_mm;
          p.mm_s = m.cfg->sign * m.fb.velocity / kTwoPi * pp.lead_mm;
          j.pos = p.mm;
          j.vel = p.mm_s;
          j.eff = m.cfg->sign * m.fb.torque;
          j.valid = true;
        } else {
          p.mm = p.mm_s = NAN;
        }
      }
    }
  }
  for (auto& a : ankles_) {
    auto& jp = joints_[a.j_pitch];
    auto& jr = joints_[a.j_roll];
    const auto& ma = motors_[a.cfg->motor_a];
    const auto& mb = motors_[a.cfg->motor_b];
    if (!(ma.active && mb.active && ma.online && mb.online && ma.frame_valid && mb.frame_valid &&
          ma.zero && mb.zero))
      continue;
    const double ra = ma.cfg->sign * (ma.theta() - *ma.zero);
    const double rb = mb.cfg->sign * (mb.theta() - *mb.zero);
    double p, r;
    if (!a.kin->forward(ra, rb, a.seed_p, a.seed_r, p, r)) continue;
    a.seed_p = p;
    a.seed_r = r;
    const Jac2 J = a.kin->jacobian(p, r);
    Jac2 inv;
    if (!J.invert(inv)) continue;
    const double va = ma.cfg->sign * ma.fb.velocity, vb = mb.cfg->sign * mb.fb.velocity;
    const double ta = ma.cfg->sign * ma.fb.torque, tb = mb.cfg->sign * mb.fb.torque;
    jp.pos = p;
    jr.pos = r;
    jp.vel = inv.m[0][0] * va + inv.m[0][1] * vb;
    jr.vel = inv.m[1][0] * va + inv.m[1][1] * vb;
    jp.eff = J.m[0][0] * ta + J.m[1][0] * tb;  // tau_q = J^T tau_m
    jr.eff = J.m[0][1] * ta + J.m[1][1] * tb;
    jp.valid = jr.valid = true;
  }
}

// =====================================================================================
// safety
// =====================================================================================
void Controller::faultToDamp(const std::string& why, TimePoint now) {
  if (mode_ == RobotMode::Enabling || mode_ == RobotMode::SoftStart ||
      mode_ == RobotMode::Standby || mode_ == RobotMode::Active)
    setMode(RobotMode::Damp, "FAULT: " + why, now);
  else if (why != last_fault_ || ms(now, last_fault_time_) > 1000.0) {
    // already damping/disabled: the same persisting fault is reported at most once a second
    event("FAULT: " + why);
    last_fault_ = why;
    last_fault_time_ = now;
  }
}

void Controller::safetyChecks(TimePoint now) {
  const auto& sf = cfg_.safety;
  std::string fault;
  int n_on_or_enabling = 0, n_lost = 0;

  for (auto& m : motors_) {
    if (!m.active) continue;
    if (m.drive == Drive::On || m.drive == Drive::Enabling) ++n_on_or_enabling;
    if (m.drive != Drive::On) continue;
    const std::string& n = m.cfg->name;
    if (!m.online) {
      m.drive = Drive::Off;
      m.lost = true;
      m.fault_reason = "no feedback for >" + fmt(sf.feedback_lost_ms, 0) + " ms";
      ++n_lost;
      if (fault.empty()) fault = n + " lost (" + m.fault_reason + ")";
      continue;
    }
    if (m.fb.faults) {
      m.drive = Drive::Off;
      m.faulted = true;
      m.pending_clear = false;
      m.fault_reason = "motor fault: " + faultString(m.fb.faults);
      if (fault.empty()) fault = n + " " + m.fault_reason;
      continue;
    }
    if (m.fb.mode != kModeRun) {
      m.drive = Drive::Off;
      m.faulted = true;
      m.fault_reason = "motor left Run mode (reset / brown-out / CAN timeout)";
      if (fault.empty()) fault = n + " " + m.fault_reason;
      continue;
    }
    // The feedback velocity saturates at the model's v_max: a reading pinned there means the
    // real speed is unknown and at least that high (runaway). Applies even if
    // joint_velocity_limit >= v_max, where the joint-space check could never trigger.
    if (sf.joint_velocity_limit > 0 && std::abs(m.fb.velocity) >= 0.98f * m.spec->v_max) {
      if (++m.vel_sat_ticks >= 3 && fault.empty())
        fault = n + " at its maximum measurable speed (" + fmt(m.fb.velocity, 1) + " rad/s)";
    } else {
      m.vel_sat_ticks = 0;
    }
    if (m.fb.temperature > sf.temperature_fault_c) {
      if (fault.empty()) fault = n + " over temperature " + fmt(m.fb.temperature, 1) + " C";
    } else if (m.fb.temperature > sf.temperature_warn_c && !m.temp_warned) {
      m.temp_warned = true;
      event("WARN " + n + " temperature " + fmt(m.fb.temperature, 1) + " C");
    } else if (m.fb.temperature < sf.temperature_warn_c - 5) {
      m.temp_warned = false;
    }
  }

  // Every motor that was under our control is gone at the same time: power cut / hardware
  // e-stop. Go to DISABLED and do NOTHING until an operator asks again.
  if (mode_ != RobotMode::Disabled && n_on_or_enabling > 0 && n_lost > 0) {
    bool any_left = false;
    for (const auto& m : motors_)
      if (m.active && m.drive != Drive::Off) any_left = true;
    if (!any_left) {
      setMode(RobotMode::Disabled, "ALL motors lost (power cut / hardware e-stop?) - waiting for operator", now);
      return;
    }
  }

  if (fault.empty() && foreign_seen_ && ms(now, *foreign_seen_) < 100.0 && anyEnabledMotor())
    fault = "another program is commanding motors on the CAN bus";

  const bool tracking = mode_ == RobotMode::Standby || mode_ == RobotMode::Active;
  const bool holding = tracking || mode_ == RobotMode::SoftStart;
  if (holding && fault.empty()) {
    const int track_ticks = static_cast<int>(0.25 * cfg_.rate_hz);
    for (auto& j : joints_) {
      if (j.kind == JointKind::Prismatic) continue;
      if (j.kind == JointKind::Revolute && !motors_[j.motor].active) continue;
      if (j.kind != JointKind::Revolute) {
        const auto& a = ankles_[j.ankle];
        if (!motors_[a.cfg->motor_a].active) continue;
      }
      if (!j.valid) {
        fault = j.name + " has no valid position";
        break;
      }
      const double hm = sf.position_hard_margin;
      double lo = j.jp->min, hi = j.jp->max;
      if (mode_ == RobotMode::SoftStart && std::isfinite(j.ss_from)) {
        lo = std::min(lo, j.ss_from);  // it started out there and is on its way back
        hi = std::max(hi, j.ss_from);
      }
      if (j.pos < lo - hm || j.pos > hi + hm) {
        fault = j.name + " at " + fmt(j.pos) + " rad is outside its range";
        break;
      }
      if (sf.joint_velocity_limit > 0 && std::abs(j.vel) > sf.joint_velocity_limit) {
        if (++j.overspeed_ticks >= 3) {
          fault = j.name + " moving at " + fmt(j.vel, 2) + " rad/s (limit " +
                  fmt(sf.joint_velocity_limit, 1) + ")";
          break;
        }
      } else {
        j.overspeed_ticks = 0;
      }
      // passthrough: a large target-position gap is NORMAL (the policy saturates torque on
      // purpose), so the tracking check only runs for ramped targets
      const bool passthrough_now = sf.policy_targets == TargetMode::Passthrough &&
                                   mode_ == RobotMode::Active && j.kind == JointKind::Revolute;
      if (tracking && !passthrough_now && j.jp->max_tracking_error > 0 && std::isfinite(j.target)) {
        if (std::abs(j.target - j.pos) > j.jp->max_tracking_error) {
          if (++j.track_err_ticks > track_ticks) {
            fault = j.name + " tracking error " + fmt(j.target - j.pos) + " rad";
            break;
          }
        } else {
          j.track_err_ticks = 0;
        }
      }
    }
    // ankle motors: the range limit is per motor, so check each motor too
    for (const auto& a : ankles_) {
      if (!fault.empty()) break;
      if (!a.mlim) continue;  // this ankle has no measured range (e.g. the left one today)
      const MotorRt* mm[2] = {&motors_[a.cfg->motor_a], &motors_[a.cfg->motor_b]};
      for (int k = 0; k < 2 && fault.empty(); ++k) {
        const auto& m = *mm[k];
        if (!m.active || !m.online || !m.frame_valid || !m.zero) continue;
        const double rel = m.cfg->sign * (m.theta() - *m.zero);
        if (rel < a.mlo[k] - sf.position_hard_margin || rel > a.mhi[k] + sf.position_hard_margin)
          fault = m.cfg->name + " at " + fmt(rel * 180.0 / M_PI, 1) +
                  " deg from flat is outside its range (ankle linkage near its singular pose?)";
      }
    }
    for (auto& p : pris_) {
      if (!fault.empty()) break;
      const auto& m = motors_[p.motor];
      if (!m.active || !p.st.homed || !std::isfinite(p.mm)) continue;
      const auto& pp = m.cfg->prismatic;
      if (p.mm < pp.min_mm - pp.hard_limit_margin_mm || p.mm > pp.max_mm + pp.hard_limit_margin_mm) {
        fault = m.cfg->name + " at " + fmt(p.mm, 2) + " mm is outside its travel";
        break;
      }
    }
  }

  if (!fault.empty()) faultToDamp(fault, now);

  if (estop_ && mode_ == RobotMode::Damp &&
      ms(now, estop_since_) > sf.estop_disable_after_s * 1000.0)
    setMode(RobotMode::Disabled, "software e-stop: damping time over", now);
}

// =====================================================================================
// modes
// =====================================================================================
void Controller::setMode(RobotMode m, const std::string& why, TimePoint now) {
  if (m == mode_) return;
  const RobotMode old = mode_;
  for (auto& j : joints_) {  // a new mode starts the target ramp from rest
    j.tvel = 0.0;
    j.prev_req = NAN;
    j.gv_last = NAN;
    j.gv = 0.0;
  }
  if (m == RobotMode::Disabled) {
    for (auto& mt : motors_) {
      if (mt.drive != Drive::Off && mt.bus) mt.bus->send(makeStop(mt.cfg->id, false));
      mt.drive = Drive::Off;
    }
  }
  if (m == RobotMode::Disabled || m == RobotMode::Damp || m == RobotMode::Enabling) {
    for (auto& j : joints_) {
      j.target = NAN;
      j.requested = NAN;
      j.track_err_ticks = 0;
      j.overspeed_ticks = 0;
    }
    for (auto& p : pris_) {
      p.target_mm = NAN;
      p.v_cmd_mm_s = 0;
      p.stall_ticks = 0;
    }
    for (auto& a : ankles_) a.cmd_valid = false;
  }
  if (m == RobotMode::Standby && old == RobotMode::Active) {
    for (auto& j : joints_)
      if (j.kind != JointKind::Prismatic) j.requested = NAN;
  }
  const bool was_enabled = old == RobotMode::Enabling || old == RobotMode::SoftStart ||
                           old == RobotMode::Standby || old == RobotMode::Active;
  if ((m == RobotMode::Damp || m == RobotMode::Disabled) && was_enabled &&
      why.rfind("operator", 0) != 0) {
    const std::string r = std::string(modeName(old)) + "->" + modeName(m) + ": " + why;
    bb_.trigger(r.c_str(), std::chrono::duration<double>(now - t0_).count());
  }
  mode_ = m;
  mode_since_ = now;
  event(std::string(modeName(old)) + " -> " + modeName(m) + ": " + why);
}

void Controller::stopAllMotors() {
  for (auto& m : motors_) {
    if (!m.active || !m.bus) continue;
    m.bus->send(makeStop(m.cfg->id, false));
    m.drive = Drive::Off;
  }
  mode_ = RobotMode::Disabled;
}

bool Controller::anyEnabledMotor() const {
  for (const auto& m : motors_)
    if (m.drive != Drive::Off) return true;
  return false;
}

void Controller::startEnable(MotorRt& m) {
  const uint8_t id = m.cfg->id;
  const uint32_t ticks = static_cast<uint32_t>(std::lround(cfg_.safety.motor_can_timeout_ms * 20.0));
  const float tl = static_cast<float>(m.cfg->torque_limit);
  m.steps.clear();
  auto fbStep = [](const CanFrame& f, bool run = false) {
    EnableStep s;
    s.frame = f;
    s.expect = ReplyKind::Feedback;
    s.expect_run = run;
    return s;
  };
  auto rdStep = [id](uint16_t idx, uint32_t raw, bool is_float, float fv) {
    EnableStep s;
    s.frame = makeReadParam(id, idx);
    s.expect = ReplyKind::Param;
    s.param = idx;
    s.expect_raw = raw;
    s.check_float = is_float;
    s.expect_float = fv;
    return s;
  };
  m.steps.push_back(fbStep(makeStop(id, true)));                                 // clear faults
  m.steps.push_back(fbStep(makeWriteU8(id, param::kRunMode, 0)));               // MIT mode
  m.steps.push_back(fbStep(makeWriteU32(id, param::kCanTimeout, ticks)));       // motor watchdog
  m.steps.push_back(fbStep(makeWriteFloat(id, param::kLimitTorque, tl)));       // real torque cap
  m.steps.push_back(rdStep(param::kRunMode, 0, false, 0));                      // verify
  m.steps.push_back(rdStep(param::kCanTimeout, ticks, false, 0));
  m.steps.push_back(rdStep(param::kLimitTorque, 0, true, tl));
  m.steps.push_back(fbStep(makeEnable(id), true));                              // Run mode
  m.step = 0;
  m.attempt = 0;
  m.step_sent = false;
  m.reply_ok = m.reply_bad = false;
  m.drive = Drive::Enabling;
}

void Controller::stepEnable(MotorRt& m, TimePoint now) {
  static const char* kStepNames[] = {"clear fault", "set MIT mode",      "set CAN timeout",
                                     "set torque limit", "verify run mode", "verify CAN timeout",
                                     "verify torque limit", "enable"};
  if (m.step_sent) {
    if (m.reply_ok) {
      ++m.step;
      m.attempt = 0;
      m.step_sent = false;
      if (m.step >= m.steps.size()) {
        m.drive = Drive::On;
        m.faulted = false;
        m.fault_reason.clear();
        return;
      }
    } else if (m.reply_bad || ms(now, m.step_time) > cfg_.safety.enable_reply_timeout_ms) {
      m.step_sent = false;
      if (++m.attempt >= cfg_.safety.enable_retries) {
        m.drive = Drive::Off;
        m.faulted = true;
        m.fault_reason = std::string("enable failed at step '") +
                         (m.step < 8 ? kStepNames[m.step] : "?") + "'" +
                         (m.reply_bad ? " (motor returned a wrong value)" : " (no reply)");
        event(m.cfg->name + ": " + m.fault_reason);
        if (m.bus) m.bus->send(makeStop(m.cfg->id, false));
        return;
      }
    } else {
      return;  // still waiting
    }
  }
  if (m.drive == Drive::Enabling && m.bus) {
    m.reply_ok = m.reply_bad = false;
    m.bus->send(m.steps[m.step].frame);
    m.step_sent = true;
    m.step_time = now;
  }
}

bool Controller::jointActive(const JointRt& j) const {
  if (j.kind == JointKind::Revolute || j.kind == JointKind::Prismatic) return motors_[j.motor].active;
  const auto& a = *ankles_[j.ankle].cfg;
  return motors_[a.motor_a].active && motors_[a.motor_b].active;
}

void Controller::runMode(TimePoint now) {
  const auto& sf = cfg_.safety;
  switch (mode_) {
    case RobotMode::Enabling: {
      bool all_on = true;
      std::string failed;
      for (const auto& m : motors_) {
        if (!m.active) continue;
        if (m.drive != Drive::On) all_on = false;
        if (m.drive == Drive::Off) failed += " " + m.cfg->name;
      }
      if (!failed.empty()) {
        faultToDamp("enable failed for" + failed, now);
        return;
      }
      if (!all_on) return;
      for (auto& j : joints_) {
        if (j.kind == JointKind::Prismatic) continue;
        if (!jointActive(j)) {  // unplugged leg / motor switched off in the config
          j.ss_from = j.target = NAN;
          continue;
        }
        if (!j.valid) {
          faultToDamp(j.name + " has no valid position after enable", now);
          return;
        }
        // start EXACTLY where the joint is (clamping here made the first target jump)
        j.ss_from = j.pos;
        j.target = j.ss_from;
      }
      {
        // smoothstep peaks at 1.5x the average speed: no joint faster than soft_start_max_rate
        double far = 0.0;
        std::string far_name;
        for (const auto& j : joints_) {
          if (j.kind == JointKind::Prismatic || !jointActive(j) || !std::isfinite(j.ss_from)) continue;
          const double d = std::abs(j.jp->default_pos - j.ss_from);
          if (d > far) {
            far = d;
            far_name = j.name;
          }
        }
        soft_start_dur_s_ = std::max(sf.soft_start_s, 1.5 * far / sf.soft_start_max_rate);
        // homed leadscrews go to their default length during the soft start, at their own speed
        // limits (JP 2026-11-23); an unhomed one holds still
        for (auto& p : pris_) {
          const auto& pp = motors_[p.motor].cfg->prismatic;
          p.target_mm = p.st.homed ? clampd(pp.default_mm, pp.min_mm + pp.target_margin_mm,
                                            pp.max_mm - pp.target_margin_mm)
                                   : NAN;
        }
        setMode(RobotMode::SoftStart, "all motors enabled; soft start " + fmt(soft_start_dur_s_, 1) +
                                          " s (largest move " + fmt(far * 180.0 / M_PI, 1) + " deg" +
                                          (far_name.empty() ? std::string() : ", " + far_name) + ")",
                now);
      }
      return;
    }
    case RobotMode::SoftStart: {
      const double s = clampd(ms(now, mode_since_) / (soft_start_dur_s_ * 1000.0), 0.0, 1.0);
      const double a = s * s * (3.0 - 2.0 * s);
      for (auto& j : joints_) {
        if (j.kind == JointKind::Prismatic || !jointActive(j)) continue;
        j.target = j.ss_from + (j.jp->default_pos - j.ss_from) * a;
      }
      if (s >= 1.0) setMode(RobotMode::Standby, "soft start complete", now);
      return;
    }
    case RobotMode::Active: {
      if (ms(now, last_action_) > sf.action_timeout_ms) {
        if (sf.on_action_timeout == TimeoutAction::Damp) {
          faultToDamp("no action for " + fmt(sf.action_timeout_ms, 0) + " ms (policy stopped?)", now);
          return;
        }
        setMode(RobotMode::Standby, "no action for " + fmt(sf.action_timeout_ms, 0) + " ms: holding", now);
        return;
      }
      // Ankles: bring the requested POSE inside both motors' limits first, so the ramp below
      // slows down into the limit instead of being stopped dead by the motor clamp.
      std::vector<double> ankle_req(2 * ankles_.size(), NAN);
      for (size_t a = 0; a < ankles_.size(); ++a) {
        const auto& ar = ankles_[a];
        double p = joints_[ar.j_pitch].requested, r = joints_[ar.j_roll].requested;
        if (!std::isfinite(p) || !std::isfinite(r)) continue;
        p = clampd(p, ar.cfg->pitch.min, ar.cfg->pitch.max);
        r = clampd(r, ar.cfg->roll.min, ar.cfg->roll.max);
        double ma, mb;
        if (ar.mlim && ar.kin->inverse(p, r, ma, mb)) {
          const double ca = clampd(ma, ar.mlo[0], ar.mhi[0]), cb = clampd(mb, ar.mlo[1], ar.mhi[1]);
          double pp, rr;
          if ((ca != ma || cb != mb) && ar.kin->forward(ca, cb, p, r, pp, rr)) {
            p = pp;
            r = rr;
          }
        }
        ankle_req[2 * a] = p;
        ankle_req[2 * a + 1] = r;
      }
      // ...and ramp pitch and roll TOGETHER (both arrive at the same time = a straight line in
      // pitch/roll): the allowed region is convex, so a straight line between two allowed poses
      // never leaves it. Independent ramps bend the path out of it, into the motor clamp.
      std::vector<double> ankle_scale(2 * ankles_.size(), 1.0);
      for (size_t a = 0; a < ankles_.size(); ++a) {
        const auto& jp = joints_[ankles_[a].j_pitch];
        const auto& jr = joints_[ankles_[a].j_roll];
        if (!std::isfinite(ankle_req[2 * a]) || !std::isfinite(jp.target) || !std::isfinite(jr.target)) continue;
        const double dp = std::abs(ankle_req[2 * a] - jp.target), dr = std::abs(ankle_req[2 * a + 1] - jr.target);
        const double d = std::max(dp, dr);
        if (d < 1e-6) continue;
        ankle_scale[2 * a] = std::max(dp / d, 0.02);
        ankle_scale[2 * a + 1] = std::max(dr / d, 0.02);
      }
      for (auto& j : joints_) {
        if (j.kind == JointKind::Prismatic || !jointActive(j) || !std::isfinite(j.requested)) continue;
        if (sf.policy_targets == TargetMode::Passthrough && j.kind == JointKind::Revolute) {
          // like the training: q* every tick, unclamped (soft stop at the limits only)
          if (std::isfinite(j.prev_req) && std::abs(j.requested - j.prev_req) > sf.action_jump_warn &&
              ms(now, j.last_jump_warn) > 1000.0) {
            j.last_jump_warn = now;
            event("WARNING: " + j.name + " target jumped " + fmt(j.requested - j.prev_req, 2) +
                  " rad in one action (policy lag?)");
          }
          j.prev_req = j.requested;
          j.target = softStop(j.requested, j.pos, j.jp->min, j.jp->max, sf.soft_stop_zone);
          j.tvel = 0.0;
          continue;
        }
        double req = clampd(j.requested, j.jp->min, j.jp->max);
        double rate_scale = 1.0;
        if (j.kind != JointKind::Revolute) {
          const size_t k = 2 * j.ankle + (j.kind == JointKind::AnkleRoll ? 1 : 0);
          if (std::isfinite(ankle_req[k])) req = ankle_req[k];
          rate_scale = ankle_scale[k];
        }
        if (!std::isfinite(j.target)) {
          j.target = j.valid ? j.pos : req;
          j.tvel = 0.0;
        }
        if (std::isfinite(j.prev_req) && std::abs(j.requested - j.prev_req) > sf.action_jump_warn &&
            ms(now, j.last_jump_warn) > 1000.0) {
          j.last_jump_warn = now;
          event("WARNING: " + j.name + " target jumped " + fmt(j.requested - j.prev_req, 2) +
                " rad in one action (policy lag?) - following it at max_rate/max_accel");
        }
        j.prev_req = j.requested;
        const double vmax = j.jp->max_rate * rate_scale, amax = j.jp->max_accel * rate_scale;
        const double gv = goalVelocity(req, now, vmax, j.gv_last, j.gv_t, j.gv);
        rampStep(req, gv, vmax, amax, dt_, j.target, j.tvel);
      }
      break;
    }
    case RobotMode::Damp: {
      if (!sf.auto_revive) break;
      for (auto& m : motors_) {
        if (!m.active || m.drive != Drive::Off || !m.faulted || m.lost || !m.online) continue;
        if (m.revive_attempts >= sf.max_revive_attempts || now < m.next_revive) continue;
        ++m.revive_attempts;
        m.next_revive = now + std::chrono::milliseconds(static_cast<int>(sf.revive_period_s * 1000));
        event(m.cfg->name + ": auto-revive attempt " + std::to_string(m.revive_attempts) +
              " (into damping)");
        startEnable(m);
      }
      return;
    }
    default:
      break;
  }
  // prismatic targets (STANDBY / ACTIVE)
  if (mode_ == RobotMode::Standby || mode_ == RobotMode::Active) {
    for (auto& p : pris_) {
      const auto& jt = joints_[p.joint];
      const auto& pp = motors_[p.motor].cfg->prismatic;
      if (!std::isfinite(jt.requested) || !p.st.homed) continue;
      const double req = clampd(jt.requested, pp.min_mm + pp.target_margin_mm, pp.max_mm - pp.target_margin_mm);
      if (p.jammed) {  // holding: try again only for a clearly different target, or after 3 s
        if (std::abs(req - p.jam_req) <= 1.0 && ms(now, p.jam_t) < 3000.0) continue;
        p.jammed = false;
        event(motors_[p.motor].cfg->name + ": trying again after a jam (target " + fmt(req, 1) + " mm)");
      }
      p.target_mm = req;
    }
  }
}

// =====================================================================================
// commands
// =====================================================================================
bool Controller::rawFromTheta(const MotorRt& m, double theta, float& raw) const {
  const double r = theta - m.frame_offset - (m.cont - m.last_raw);
  if (!std::isfinite(r) || std::abs(r) > m.spec->p_max - 0.05) return false;
  raw = static_cast<float>(r);
  return true;
}

void Controller::setDamping(MotorRt& m, double kd) {
  m.send_mit = true;
  m.c_pos = static_cast<float>(m.last_raw);
  m.c_vel = 0.0f;
  m.c_kp = 0.0f;
  m.c_kd = static_cast<float>(kd);
}

void Controller::setHoldBrake(MotorRt& m, double kd) { setDamping(m, kd); }

void Controller::computeCommands(TimePoint now) {
  for (auto& m : motors_) m.send_mit = false;
  const bool stiff = mode_ == RobotMode::SoftStart || mode_ == RobotMode::Standby ||
                     mode_ == RobotMode::Active;

  // ---- damping for everything enabled (default); stiff modes override below
  for (auto& m : motors_) {
    if (m.drive != Drive::On) continue;
    switch (m.cfg->role) {
      case MotorRole::Revolute: setDamping(m, m.cfg->joint.damping_kd); break;
      case MotorRole::Prismatic: setHoldBrake(m, m.cfg->prismatic.kd); break;
      case MotorRole::Ankle: setDamping(m, ankles_[m.cfg->ankle_index].damp_kd_motor); break;
    }
  }
  if (!stiff) return;

  // ---- revolute
  for (auto& j : joints_) {
    if (j.kind != JointKind::Revolute) continue;
    auto& m = motors_[j.motor];
    if (m.drive != Drive::On || !std::isfinite(j.target) || !m.zero) continue;
    float raw;
    if (!rawFromTheta(m, *m.zero + m.cfg->sign * j.target, raw)) {
      faultToDamp(j.name + ": target outside the motor position window", now);
      return computeCommands(now);
    }
    m.c_pos = raw;
    m.c_vel = 0.0f;  // the sim's PD uses zero target velocity
    m.c_kp = static_cast<float>(m.cfg->joint.kp);
    m.c_kd = static_cast<float>(m.cfg->joint.kd);
    // limit brake: aims short of the limit by the braking distance; brakes in the motor if too fast
    j.braking = false;
    if ((mode_ == RobotMode::Standby || mode_ == RobotMode::Active) && cfg_.safety.limit_brake_decel > 0) {
      const double decel = brakeDecel(j);
      const BrakeCmd b = limitBrake(j.target, j.pos, j.vel, j.jp->min, j.jp->max, decel,
                                    cfg_.safety.soft_stop_zone, m.cfg->torque_limit, m.cfg->joint.kd,
                                    m.spec->kd_max);
      if (b.target != j.target && rawFromTheta(m, *m.zero + m.cfg->sign * b.target, raw)) m.c_pos = raw;
      if (b.damping) {
        m.c_vel = static_cast<float>(m.cfg->sign * b.v_cmd);
        m.c_kd = static_cast<float>(b.kd);
        j.braking = true;
        // warn only for a real save (fast); creeping onto a limit at 0.1 rad/s is routine
        if (std::abs(j.vel) > 0.5 && ms(now, j.last_brake_warn) > 1000.0) {
          j.last_brake_warn = now;
          event("WARNING: " + j.name + " limit brake: moving " + fmt(j.vel, 2) + " rad/s, " +
                fmt(j.vel > 0 ? j.jp->max - j.pos : j.pos - j.jp->min, 3) + " rad from its limit");
        }
      }
    }
  }

  // ---- ankles
  for (auto& a : ankles_) {
    auto& ma = motors_[a.cfg->motor_a];
    auto& mb = motors_[a.cfg->motor_b];
    if (ma.drive != Drive::On || mb.drive != Drive::On) continue;
    const double tp = joints_[a.j_pitch].target, tr = joints_[a.j_roll].target;
    if (!std::isfinite(tp) || !std::isfinite(tr)) continue;
    double ra, rb;
    if (a.kin->inverse(tp, tr, ra, rb)) {
      if (a.mlim) {  // the real limit: each motor inside its measured range minus the margin
        const double ca = clampd(ra, a.mlo[0], a.mhi[0]), cb = clampd(rb, a.mlo[1], a.mhi[1]);
        if (ca != ra || cb != rb) {
          ra = ca;
          rb = cb;
          double p, r;  // the foot pose the clamped motors give: that is the real target now
          if (a.kin->forward(ra, rb, tp, tr, p, r)) {
            joints_[a.j_pitch].target = p;
            joints_[a.j_roll].target = r;
            joints_[a.j_pitch].tvel = joints_[a.j_roll].tvel = 0.0;
          }
        }
      }
      a.cmd_ma = ra;
      a.cmd_mb = rb;
      a.cmd_valid = true;
    } else if (!a.cmd_valid) {
      faultToDamp(a.cfg->name + ": target pose not reachable", now);
      return computeCommands(now);
    }  // else: keep the last reachable motor targets
    float rawa, rawb;
    if (!rawFromTheta(ma, *ma.zero + ma.cfg->sign * a.cmd_ma, rawa) ||
        !rawFromTheta(mb, *mb.zero + mb.cfg->sign * a.cmd_mb, rawb)) {
      faultToDamp(a.cfg->name + ": target outside the motor position window", now);
      return computeCommands(now);
    }
    ma.c_pos = rawa;
    mb.c_pos = rawb;
    ma.c_vel = mb.c_vel = 0.0f;
    ma.c_kp = mb.c_kp = static_cast<float>(a.kp_motor);
    ma.c_kd = mb.c_kd = static_cast<float>(a.kd_motor);
  }

  // ---- prismatic: outer position loop on the Pi, velocity loop in the motor (kp = 0).
  // Works for any number of turns because it never sends an absolute position to the motor.
  for (auto& p : pris_) {
    auto& m = motors_[p.motor];
    if (m.drive != Drive::On) continue;
    const auto& pp = m.cfg->prismatic;
    double v = 0.0;
    const bool may_move = (mode_ == RobotMode::SoftStart || mode_ == RobotMode::Standby ||
                           mode_ == RobotMode::Active) &&
                          p.st.homed && std::isfinite(p.target_mm) && std::isfinite(p.mm);
    double err = NAN;
    if (!may_move) {
      p.ref_mm = p.mm;  // the reference always starts from where the screw IS, at rest
      p.ref_v = 0.0;
      p.gv_last = NAN;
      p.gv = 0.0;
    }
    if (may_move) {
      err = p.target_mm - p.mm;
      if (!std::isfinite(p.ref_mm)) {
        p.ref_mm = p.mm;
        p.ref_v = 0.0;
      }
      if (p.settled && (std::abs(p.target_mm - p.settled_target) > pp.deadband_mm ||
                        std::abs(err) > pp.settle_mm))
        p.settled = false;  // new target, or it drifted away: drive again
      // reference: limited speed (slow near the ends) and limited acceleration
      const bool ref_to_min = p.target_mm < p.ref_mm;
      double vref = pp.max_speed_mm_s;
      if ((ref_to_min && p.ref_mm < pp.min_mm + pp.slow_zone_mm) ||
          (!ref_to_min && p.ref_mm > pp.max_mm - pp.slow_zone_mm))
        vref = std::min(vref, pp.slow_speed_mm_s);
      const double gv = goalVelocity(p.target_mm, now, vref, p.gv_last, p.gv_t, p.gv);
      rampStep(p.target_mm, gv, vref, pp.max_accel_mm_s2, dt_, p.ref_mm, p.ref_v);
      {
        const double lead = p.ref_mm - p.mm;
        if (std::abs(lead) > pp.max_lead_mm) {  // the screw cannot keep up: the reference waits
          p.ref_mm = p.mm + std::copysign(pp.max_lead_mm, lead);
          p.ref_v = (std::isfinite(p.mm_s) && p.mm_s * lead > 0) ? p.mm_s : 0.0;
          if (++p.behind_ticks > static_cast<int>(0.5 * cfg_.rate_hz) && ms(now, p.last_overload_warn) > 2000.0) {
            p.last_overload_warn = now;
            event("WARNING: " + m.cfg->name + " overloaded: moving " + fmt(std::abs(p.mm_s), 1) +
                  " mm/s, slower than asked (torque cap " + fmt(m.cfg->torque_limit, 1) + " Nm) - still going");
          }
        } else {
          p.behind_ticks = 0;
        }
      }
      if (p.settled) {
        p.ref_mm = p.target_mm;
        p.ref_v = 0.0;
      } else if (std::abs(err) > pp.deadband_mm || std::abs(p.ref_v) > 0.0) {
        // feed-forward (reference speed) + correction: follows a moving target without lag
        const double e = p.ref_mm - p.mm;
        double vmax = pp.max_speed_mm_s;
        const bool to_min = (p.ref_v + pp.position_gain * e) < 0;
        if ((to_min && p.mm < pp.min_mm + pp.slow_zone_mm) || (!to_min && p.mm > pp.max_mm - pp.slow_zone_mm))
          vmax = std::min(vmax, pp.slow_speed_mm_s);
        v = clampd(p.ref_v + pp.position_gain * e, -vmax, vmax);
      }
    }
    // told to move but (almost) not moving: near the target = arrived, else JAMMED -> hold
    if (std::abs(v) > 0.5 && std::isfinite(p.mm_s) && std::abs(p.mm_s) < pp.jam_speed_mm_s) {
      if (++p.stall_ticks > static_cast<int>(pp.stall_timeout_s * cfg_.rate_hz)) {
        if (std::isfinite(err) && std::abs(err) <= pp.settle_mm) {
          p.settled = true;  // close enough: stop pushing instead of faulting
          p.settled_target = p.target_mm;
          p.stall_ticks = 0;
          v = 0.0;
          event(m.cfg->name + " stopped " + fmt(std::abs(err), 2) + " mm from its target (friction): counts as arrived");
        } else {
          // Stop pushing (a pinched hand, a collision, a binding screw) but keep the robot
          // running: putting the whole robot into DAMP would make it fall.
          event("WARNING: " + m.cfg->name + " jammed at " + fmt(p.mm, 1) + " mm (going to " +
                fmt(p.target_mm, 1) + " mm, not moving for " + fmt(pp.stall_timeout_s, 1) +
                " s): holding, not pushing. Retries when the target changes by > 1 mm or after 3 s");
          p.jammed = true;
          p.jam_req = p.target_mm;
          p.jam_t = now;
          p.target_mm = p.mm;
          p.ref_mm = p.mm;
          p.ref_v = 0.0;
          p.stall_ticks = 0;
          v = 0.0;
        }
      }
    } else {
      p.stall_ticks = 0;
    }
    p.v_cmd_mm_s = v;
    m.send_mit = true;
    m.c_pos = static_cast<float>(m.last_raw);
    m.c_vel = static_cast<float>(m.cfg->sign * v / pp.lead_mm * kTwoPi);
    m.c_kp = 0.0f;
    m.c_kd = static_cast<float>(pp.kd);
  }
}

void Controller::sendFrames(TimePoint now) {
  const int poll_div =
      std::max(1, static_cast<int>(std::lround(cfg_.rate_hz / cfg_.safety.disabled_poll_hz)));
  for (auto& m : motors_) {
    if (!m.active || !m.bus) continue;
    if (m.pending_clear && m.drive == Drive::Off) {
      m.bus->send(makeStop(m.cfg->id, true));
      m.pending_clear = false;
      continue;
    }
    switch (m.drive) {
      case Drive::On:
        if (m.send_mit) {
          m.bus->send(makeMit(m.cfg->id, *m.spec, m.c_pos, m.c_vel, m.c_kp, m.c_kd, 0.0f));
        } else {  // never leave an enabled motor without a command: pure damping
          m.bus->send(makeMit(m.cfg->id, *m.spec, static_cast<float>(m.last_raw), 0, 0, 0, 0));
        }
        break;
      case Drive::Enabling:
        stepEnable(m, now);
        break;
      case Drive::Off:
        if ((static_cast<int>(tick_ % static_cast<uint64_t>(poll_div)) ==
             m.poll_phase % poll_div))
          m.bus->send(makeStop(m.cfg->id, false));  // keeps it off AND returns its position
        break;
    }
  }
}

// =====================================================================================
// prismatic persistence + snapshot
// =====================================================================================
void Controller::bumpPrismatic(PrisRt& p, TimePoint now) {
  p.last_bump_theta = p.st.theta_abs;
  p.last_bump = now;
  ++prismatic_version_;
}

void Controller::bookkeepPrismatic(TimePoint now) {
  for (auto& p : pris_) {
    const auto& m = motors_[p.motor];
    if (!m.active || !m.frame_valid || !m.cont_init) continue;
    if (!p.st.homed && std::isfinite(p.recheck_theta)) continue;  // keep the remembered angle
    p.st.theta_abs = m.theta();
    if (!p.st.homed) continue;
    const double moved = std::abs(p.st.theta_abs - p.last_bump_theta);
    const bool still = std::abs(m.fb.velocity) < 0.05;
    // "moving" for the save file: the node drives it, or it turns clearly faster than the
    // ~0.15 rad/s noise of a still RS00. Hysteresis so noise cannot flap it.
    const bool driven = p.v_cmd_mm_s != 0.0 || std::abs(m.fb.velocity) > 0.5;
    const bool calm = p.v_cmd_mm_s == 0.0 && std::abs(m.fb.velocity) < 0.3;
    if (p.st.still && driven) {          // started moving: say so in the file at once
      p.st.still = false;
      bumpPrismatic(p, now);
    } else if (!p.st.still && calm) {    // stopped: save the final position as trusted
      p.st.still = true;
      bumpPrismatic(p, now);
    } else if (moved > 0.02 && (still || ms(now, p.last_bump) > 1000.0)) {
      bumpPrismatic(p, now);
    }
  }
}

void Controller::publishSnapshot(TimePoint now) {
  std::lock_guard<std::mutex> lk(snap_mtx_);
  Snapshot& s = snap_;
  s.tick = tick_;
  s.stamp = now;
  s.mode = mode_;
  s.estop = estop_;
  s.last_event = last_event_;
  s.joints.resize(joints_.size());
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto& j = joints_[i];
    auto& o = s.joints[i];
    o.name = j.name;
    o.kind = j.kind;
    o.valid = j.valid;
    o.position = j.valid ? j.pos : NAN;
    o.velocity = j.valid ? j.vel : NAN;
    o.effort = j.valid ? j.eff : NAN;
    o.target = j.target;
    o.requested = j.requested;
  }
  for (const auto& p : pris_) {
    s.joints[p.joint].target = p.target_mm;
  }
  s.motors.resize(motors_.size());
  for (size_t i = 0; i < motors_.size(); ++i) {
    const auto& m = motors_[i];
    auto& o = s.motors[i];
    o.name = m.cfg->name;
    o.bus = m.cfg->bus;
    o.model = m.spec->name;
    o.id = m.cfg->id;
    o.active = m.active;
    o.online = m.online;
    o.enabled = m.drive == Drive::On;
    o.calibrated = m.cfg->role == MotorRole::Prismatic || m.zero.has_value();
    o.frame_valid = m.frame_valid;
    o.mode = m.fb.mode;
    o.faults = m.fb.faults;
    o.fault_report = m.fault_report;
    o.position = m.has_fb ? m.fb.position : NAN;
    o.velocity = m.has_fb ? m.fb.velocity : NAN;
    o.torque = m.has_fb ? m.fb.torque : NAN;
    o.temperature = m.has_fb ? m.fb.temperature : NAN;
    o.age_ms = m.has_fb ? static_cast<float>(ms(now, m.fb_time)) : INFINITY;
    if (!m.active) o.status = "inactive (bus or motor disabled in config)";
    else if (!m.online) o.status = m.lost ? "LOST: " + m.fault_reason : "offline";
    else if (m.faulted) o.status = "FAULT: " + m.fault_reason;
    else if (m.cfg->role != MotorRole::Prismatic && !m.zero) o.status = "uncalibrated";
    else if (!m.range_error.empty()) o.status = m.range_error;
    else if (!m.frame_valid) o.status = m.frame_error.empty() ? "resolving position" : m.frame_error;
    else if (m.drive == Drive::On) o.status = "enabled";
    else if (m.drive == Drive::Enabling) o.status = "enabling";
    else o.status = "disabled (ok)";
  }
  for (const auto& p : pris_) {
    auto& o = s.motors[p.motor];
    if (motors_[p.motor].active && motors_[p.motor].online && !p.st.homed)
      o.status += " | UNHOMED (prismatic_set_zero)";
  }
  s.buses.resize(cfg_.buses.size());
  for (size_t b = 0; b < cfg_.buses.size(); ++b) {
    s.buses[b].name = cfg_.buses[b].name;
    s.buses[b].interface = cfg_.buses[b].interface;
    s.buses[b].enabled = cfg_.buses[b].enabled;
    if (buses_[b]) s.buses[b].stats = buses_[b]->stats();
  }
  if (s.prismatic_version != prismatic_version_ || s.prismatic.size() != pris_.size()) {
    s.prismatic.clear();
    for (const auto& p : pris_) s.prismatic[joints_[p.joint].name] = p.st;
    s.prismatic_version = prismatic_version_;
  }
}

}  // namespace nova
