// NOVA lower-body controller: state machine + safety layer + joint<->motor mapping.
//
// ROS-free on purpose: the ROS node (and later a ros2_control hardware interface) only feed it
// actions/requests and read snapshots. tick() is called by ONE real-time thread at rate_hz;
// every other public method is thread-safe and never blocks tick() for long.
//
// Robot modes
//   DISABLED   motors off (Reset mode), only polled so positions are still observed.
//              Entered at boot, on `disable`, and when ALL motors are lost (power cut / e-stop):
//              nothing is re-enabled until an operator asks again.
//   ENABLING   per-motor sequence: clear fault -> run_mode=MIT -> canTimeout -> limit_torque ->
//              read back all three -> enable -> confirm Run mode. Non-blocking (one frame/tick).
//   SOFT_START ramp every revolute/ankle joint from where it is to its default pose.
//   STANDBY    hold the pose; prismatic targets accepted, revolute actions ignored.
//   ACTIVE     follow /nova/actions (revolute + prismatic) through range clamp + rate limit.
//              No new action for action_timeout_ms -> DAMP (or STANDBY, configurable).
//   DAMP       kp = 0, kd = damping_kd: joints resist motion but do not hold a position.
//              Any fault while enabled lands here. Faulted motors may be auto-revived INTO
//              DAMPING (never back into stiff control without an operator request).
#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "nova_motor_core/ankle.hpp"
#include "nova_motor_core/blackbox.hpp"
#include "nova_motor_core/can_transport.hpp"
#include "nova_motor_core/config.hpp"
#include "nova_motor_core/protocol.hpp"

namespace nova {

using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;

enum class RobotMode { Disabled, Enabling, SoftStart, Standby, Active, Damp };
const char* modeName(RobotMode m);

enum class Command {
  Enable,            // DISABLED/DAMP -> ENABLING -> SOFT_START -> STANDBY
  Arm,               // STANDBY -> ACTIVE
  Disarm,            // ACTIVE -> STANDBY
  Damp,              // any enabled mode -> DAMP
  Disable,           // any -> DISABLED
  Estop,             // latch: DAMP now, DISABLED after estop_disable_after_s
  ClearEstop,
  ClearFaults,       // DISABLED/DAMP: forget fault flags and revive counters
  CalibrateZero,     // DISABLED only: current pose of the named joints becomes zero
  PrismaticSetZero,  // prismatic not moving: current position becomes 0 mm (homed)
  DumpBlackbox,      // capture the black box now (debugging; does not change the mode)
};

struct CommandResult {
  bool ok = false;
  std::string message;
  std::optional<Calibration> new_calibration;  // set by CalibrateZero (caller saves it to disk)
};

enum class JointKind { Revolute, Prismatic, AnklePitch, AnkleRoll };

struct JointSnapshot {
  std::string name;
  JointKind kind = JointKind::Revolute;
  double position = NAN, velocity = NAN, effort = NAN;  // rad|mm, rad/s|mm/s, N*m
  double target = NAN;     // applied target (after clamp + rate limit)
  double requested = NAN;  // last requested target
  bool valid = false;
};

struct MotorSnapshot {
  std::string name, bus, model;
  uint8_t id = 0;
  bool active = false;  // bus enabled && motor enabled in config
  bool online = false;
  bool enabled = false;  // under our control in Run mode
  bool calibrated = false;
  bool frame_valid = false;
  uint8_t mode = 0, faults = 0;
  uint32_t fault_report = 0;
  float position = NAN, velocity = NAN, torque = NAN, temperature = NAN;
  float age_ms = INFINITY;
  std::string status;  // one readable line: ok / offline / FAULT: ... / uncalibrated / ...
};

struct BusSnapshot {
  std::string name, interface;
  bool enabled = false;
  BusStats stats;
};

struct Snapshot {
  uint64_t tick = 0;
  TimePoint stamp{};           // steady time the feedback was processed
  RobotMode mode = RobotMode::Disabled;
  bool estop = false;
  std::string last_event;
  std::vector<JointSnapshot> joints;  // observation order
  std::vector<MotorSnapshot> motors;  // config order
  std::vector<BusSnapshot> buses;
  std::map<std::string, PrismaticState> prismatic;
  uint64_t prismatic_version = 0;     // bumps whenever prismatic state should be persisted
};

struct ActionResult {
  int accepted = 0, unknown = 0, non_finite = 0;
};

class Controller {
 public:
  // transports: one per config bus (nullptr allowed for disabled buses). Not owned.
  Controller(const RobotConfig& cfg, std::vector<CanTransport*> transports, Calibration cal,
             std::map<std::string, PrismaticState> prismatic_states);

  // ---- real-time thread only
  void tick(TimePoint now);
  // Send STOP to every motor. Only call when tick() is no longer running (shutdown path).
  void stopAllMotors();

  // ---- thread-safe
  ActionResult submitActions(const std::vector<std::string>& names, const std::vector<double>& pos);
  std::future<CommandResult> request(Command c, std::vector<std::string> names = {});
  Snapshot snapshot() const;
  std::vector<std::string> drainEvents();
  std::vector<std::string> startupReport() const;  // human readable mapping summary
  // A supervisor outside the controller (fall detection, IMU watchdog, limit switch, Jetson)
  // reports a fault: handled on the next tick exactly like an internal fault (-> DAMP).
  void externalFault(const std::string& reason);
  // Black box: the node polls ready()/take() from a non-RT thread.
  BlackBox& blackbox() { return bb_; }

  const RobotConfig& config() const { return cfg_; }

 private:
  enum class Drive { Off, Enabling, On };
  enum class ReplyKind { Feedback, Param };

  struct EnableStep {
    CanFrame frame;
    ReplyKind expect = ReplyKind::Feedback;
    uint16_t param = 0;
    uint32_t expect_raw = 0;
    bool check_float = false;
    float expect_float = 0.0f;
    bool expect_run = false;
  };

  struct MotorRt {
    const MotorConfig* cfg = nullptr;
    const ModelSpec* spec = nullptr;
    CanTransport* bus = nullptr;
    bool active = false;
    // feedback
    bool has_fb = false;
    Feedback fb;
    TimePoint fb_time{};
    uint32_t fault_report = 0;
    bool online = false;
    // continuous angle (unwraps the +-4pi feedback loop)
    bool cont_init = false;
    double cont = 0.0;
    double last_raw = 0.0;
    // frame: absolute motor angle theta = cont + frame_offset (multi-turn, relative to motor zero)
    bool frame_valid = false;
    double frame_offset = 0.0;
    std::optional<double> zero;  // calibration (revolute / ankle)
    // drive
    std::string range_error;   // measured range / zero conflict: motor refuses to enable
    std::string frame_error;     // why the turn could not be resolved (shown in diagnostics)
    Drive drive = Drive::Off;
    bool faulted = false;        // fault bits / left Run mode / enable failed (revivable)
    bool lost = false;           // stopped answering while enabled (NOT auto-revived)
    bool temp_warned = false;
    int vel_sat_ticks = 0;       // feedback velocity pinned at the model's encoding limit
    bool pending_clear = false;  // send STOP(clear_fault=1) on the next tick
    std::string fault_reason;
    std::vector<EnableStep> steps;
    size_t step = 0;
    int attempt = 0;
    bool step_sent = false;
    bool reply_ok = false, reply_bad = false;
    TimePoint step_time{};
    int revive_attempts = 0;
    TimePoint next_revive{};
    int poll_phase = 0;
    // command of this tick
    bool send_mit = false;
    float c_pos = 0, c_vel = 0, c_kp = 0, c_kd = 0;
    double theta() const { return cont + frame_offset; }
  };

  struct JointRt {
    std::string name;
    JointKind kind = JointKind::Revolute;
    int motor = -1;  // revolute / prismatic
    int ankle = -1;  // ankle joints
    const JointParams* jp = nullptr;
    double pos = NAN, vel = NAN, eff = NAN;
    bool valid = false;
    double requested = NAN;
    double target = NAN;
    double tvel = 0.0;              // speed of the target (accel-limited), rad/s
    double prev_req = NAN;          // last requested value seen (jump warning)
    TimePoint last_jump_warn{};
    double gv_last = NAN, gv = 0.0;  // speed of the requested target (estimated)
    TimePoint gv_t{};
    double ss_from = 0.0;
    int track_err_ticks = 0;
    int overspeed_ticks = 0;
    bool braking = false;           // limit brake active this tick
    TimePoint last_brake_warn{};
  };

  struct AnkleRt {
    const AnkleConfig* cfg = nullptr;
    std::unique_ptr<AnkleKinematics> kin;
    int j_pitch = -1, j_roll = -1;
    double kp_motor = 0, kd_motor = 0, damp_kd_motor = 0;
    double seed_p = 0, seed_r = 0;
    double cmd_ma = 0, cmd_mb = 0;  // last valid motor targets (relative)
    bool cmd_valid = false;
    // Per-motor limits (relative, signed like cmd_ma/cmd_mb, measured range minus ankle margin).
    // Pitch and roll share both motors, so the real limit is per MOTOR, not a pitch/roll box:
    // every target is clamped motor by motor (JP 2026-12-05).
    bool mlim = false;
    double mlo[2] = {0, 0}, mhi[2] = {0, 0};
  };

  struct PrisRt {
    int motor = -1;
    int joint = -1;
    PrismaticState st;
    bool homed = false;       // position known in mm
    double mm = NAN, mm_s = NAN;
    double target_mm = NAN;
    double v_cmd_mm_s = 0.0;
    int stall_ticks = 0;
    double last_bump_theta = NAN;
    TimePoint last_bump{};
    // remembered angle from a failed homing check: re-checked when the motor's frame changes
    // again (bench 2026-11-23: first reading after a power cut was a bogus 0, the real one
    // came 12 ms later). NaN = nothing to re-check.
    double recheck_theta = NAN;
    // stuck within settle_mm of its target (friction near the end): counts as arrived and
    // stops pushing until the target changes (bench 2026-11-23: 0.16 mm short -> was a fault)
    bool settled = false;
    double settled_target = NAN;
    // internal reference: moves to target_mm with limited speed AND acceleration; the motor is
    // commanded ref_v (feed-forward) + position_gain * (ref - measured), so it does not lag
    double ref_mm = NAN, ref_v = 0.0;
    // overloaded (slower than asked): the reference waits; jammed (not moving): this leadscrew
    // holds instead of pushing - the robot keeps running (bench 2026-11-23: a slow, loaded
    // screw used to send the WHOLE robot to DAMP)
    int behind_ticks = 0;
    TimePoint last_overload_warn{};
    bool jammed = false;
    double jam_req = NAN;
    TimePoint jam_t{};
    double gv_last = NAN, gv = 0.0;
    TimePoint gv_t{};
  };

  struct PendingRequest {
    Command cmd;
    std::vector<std::string> names;
    std::promise<CommandResult> done;
  };

  // tick stages
  void drain(TimePoint now);
  void onFrame(int bus, const CanFrame& f, TimePoint now);
  void updateLinks(TimePoint now);
  void processRequests(TimePoint now);
  CommandResult handle(Command c, const std::vector<std::string>& names, TimePoint now);
  void resolveFrames();
  void updateJoints();
  void safetyChecks(TimePoint now);
  void runMode(TimePoint now);
  void computeCommands(TimePoint now);
  void sendFrames(TimePoint now);
  void bookkeepPrismatic(TimePoint now);
  void publishSnapshot(TimePoint now);
  bool jointActive(const JointRt& j) const;  // every motor behind it is active
  void applyMeasuredRanges();   // joint limits from measured_ranges_deg; only while DISABLED
  void record(TimePoint now);

  // helpers
  void setMode(RobotMode m, const std::string& why, TimePoint now);
  void event(const std::string& e);
  void faultToDamp(const std::string& why, TimePoint now);
  void startEnable(MotorRt& m);
  void stepEnable(MotorRt& m, TimePoint now);
  bool rawFromTheta(const MotorRt& m, double theta, float& raw) const;
  void setDamping(MotorRt& m, double kd);
  void setHoldBrake(MotorRt& m, double kd);
  bool anyEnabledMotor() const;
  bool motorUsable(const MotorRt& m, std::string& why) const;
  void bumpPrismatic(PrisRt& p, TimePoint now);
  int jointIndex(const std::string& name) const;

  RobotConfig cfg_;             // joint limits in here follow measured_ranges_deg + calibration
  RobotConfig base_cfg_;        // exactly as loaded from the file
  std::vector<CanTransport*> buses_;
  // CAN watchdog, one per bus: report a stuck bus once (and when the cause becomes clear), ask
  // the root nova-can-watchdog to re-initialise a hung interface, give up after a few tries.
  struct BusWatch {
    bool reported = false;
    StuckCause cause = StuckCause::None;
    int resets = 0;
    TimePoint last_reset{};
    bool told_no_service = false, gave_up = false;
  };
  std::vector<BusWatch> bus_watch_;
  void watchBuses(TimePoint now);
  double brakeDecel(const JointRt& j) const;  // limit-brake decel for this joint at its running cap
  Calibration cal_;
  double dt_;

  std::vector<MotorRt> motors_;
  std::vector<JointRt> joints_;  // observation order
  std::vector<AnkleRt> ankles_;
  std::vector<PrisRt> pris_;
  std::map<std::pair<int, uint8_t>, int> motor_by_bus_id_;
  std::map<std::string, int> joint_by_name_;

  RobotMode mode_ = RobotMode::Disabled;
  TimePoint mode_since_{};
  double soft_start_dur_s_ = 3.0;  // this soft start: longer when a joint starts far away
  bool estop_ = false;
  TimePoint estop_since_{};
  TimePoint last_action_{};
  std::optional<TimePoint> foreign_seen_;
  uint64_t tick_ = 0;
  uint64_t prismatic_version_ = 0;
  std::string last_event_;
  std::string last_fault_;
  TimePoint last_fault_time_{};

  // inbox (guarded)
  mutable std::mutex inbox_mtx_;
  std::vector<double> inbox_pos_;
  std::vector<char> inbox_has_;
  std::vector<std::unique_ptr<PendingRequest>> inbox_req_;
  std::vector<std::string> inbox_faults_;

  BlackBox bb_;
  TimePoint t0_ = Clock::now();

  mutable std::mutex snap_mtx_;
  Snapshot snap_;

  mutable std::mutex ev_mtx_;
  std::vector<std::string> events_;
};

}  // namespace nova
