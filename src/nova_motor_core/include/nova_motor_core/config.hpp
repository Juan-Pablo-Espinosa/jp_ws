// Robot configuration: ONE yaml file describes every bus, motor and joint.
// The loader validates everything and refuses to start with a clear message if something
// is missing or inconsistent (no silent defaults for anything safety relevant).
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nova_motor_core/fall.hpp"
#include "nova_motor_core/protocol.hpp"

namespace nova {

enum class MotorRole { Revolute, Prismatic, Ankle };
enum class TimeoutAction { Damp, Hold };
// How ACTIVE revolute targets from /nova/actions are applied:
//   Passthrough: exactly like the IsaacLab training - q* goes straight to the PD every tick (no
//                clamp to the joint range, no ramp; torque saturates at the cap). Protected by a
//                soft stop near the joint limits, the torque caps and the jump warning.
//   Limited:     clamped to the joint range and ramped (max_rate / max_accel). For bench tools.
enum class TargetMode { Passthrough, Limited };
enum class GainMatch { Pitch, Roll, Mean };

struct BusConfig {
  std::string name;
  std::string interface;
  bool enabled = true;
};

// Limits and gains of ONE joint in joint space.
struct JointParams {
  double min = 0.0, max = 0.0;    // rad, allowed range (targets are clamped into it)
  double default_pos = 0.0;       // rad, soft-start pose
  double kp = 0.0, kd = 0.0;      // joint-space PD gains (same meaning as the sim)
  double max_rate = 0.0;          // rad/s, max speed at which the TARGET may move (cap, not reject)
  double max_accel = 60.0;        // rad/s^2, max acceleration of the TARGET (no sudden starts/stops)
  double damping_kd = 0.0;        // joint-space kd used in DAMP mode
  double max_tracking_error = 0;  // rad, |target - measured| that triggers a fault (0 = off)
  // Limit brake: the deceleration (rad/s^2) this joint can count on when braking (see
  // safety.limit_brake_decel). 0 = use the safety value. tools/characterize.py suggests one.
  double brake_decel = 0.0;
  // Measured by tools/characterize.py (use the LARGEST inertia seen: braking earlier is safe).
  // With them the brake never counts on more deceleration than the RUNNING torque cap gives:
  // 0.5 * (torque_limit - gravity) / inertia (bench caps are much lower than full). 0 = unknown:
  // the decel is then scaled by torque_limit / the motor's full torque.
  double inertia = 0.0;  // kg*m^2, whole joint (rotor + limb below it)
  double gravity = 0.0;  // N*m, worst-case gravity torque on the joint
};

// The deceleration (rad/s^2) the limit brake may count on for a joint driven with `cap` N*m
// (the running torque limit) by a motor whose full torque is `cap_full`. Never more than
// `configured`; never below 5 (a brake that plans with ~0 would never let the joint move).
double effectiveBrakeDecel(double configured, double cap, double cap_full, double inertia, double gravity);

struct PrismaticParams {
  double lead_mm = 8.0;            // mm of travel per motor revolution
  double min_mm = 0.0, max_mm = 85.0;
  double target_margin_mm = 0.5;   // targets are clamped to [min+margin, max-margin]
  double default_mm = 0.0;         // where the soft start takes it (clamped like a target)
  double settle_mm = 0.3;          // stuck this close to the target -> arrived (no stall fault)
  double max_accel_mm_s2 = 100.0;  // max acceleration of the internal reference (no sudden starts)
  double max_lead_mm = 2.0;        // the reference never runs further ahead of the screw (overload)
  double jam_speed_mm_s = 0.3;     // pushing but slower than this for stall_timeout_s -> jammed
  double hard_limit_margin_mm = 1.5;  // measured beyond [min-this, max+this] -> fault
  double max_speed_mm_s = 5.0;
  double slow_zone_mm = 3.0;       // near either end the speed is limited to slow_speed
  double slow_speed_mm_s = 1.0;
  double position_gain = 4.0;      // 1/s, outer loop: v = gain * error
  double kd = 1.0;                 // MIT kd used as velocity-loop gain (motor side)
  double deadband_mm = 0.05;
  double stall_timeout_s = 1.0;    // commanded to move but not moving for this long -> fault
};

struct MotorConfig {
  std::string name;
  std::string bus;
  int bus_index = -1;
  uint8_t id = 0;
  Model model = Model::RS00;
  MotorRole role = MotorRole::Revolute;
  int sign = 1;                // +1: joint positive == motor native positive, -1: opposite
  std::string positive_direction;  // as written in the file ("cw"/"ccw"), for logs
  bool enabled = true;         // false: motor is ignored completely (not polled, not enabled)
  double torque_limit = 0.0;   // N*m, written into the motor (limit_torque 0x700B)
  JointParams joint;           // Revolute only
  PrismaticParams prismatic;   // Prismatic only
  int ankle_index = -1;        // Ankle only (filled by loader)
  // measured_ranges_deg: mechanical range in RAW motor angle (rad, as the motor reports it).
  bool has_raw_range = false;
  double raw_lo = 0.0, raw_hi = 0.0;
};

struct LinearAnkleParams {
  // motor_angle_a = a_pitch * pitch + a_roll * roll  (relative to the calibrated neutral)
  // motor_angle_b = b_pitch * pitch + b_roll * roll
  double a_pitch = 2.16, a_roll = 2.13, b_pitch = 2.16, b_roll = -2.13;
};

struct LinkageAnkleParams {
  double crank_mm = 29.20;        // driver, on the motor
  double rod_mm = 197.3;          // coupler
  double follower_mm = 63.2;      // on the foot, from the pitch axis to the rod end
  double ground_mm = 213.96;      // motor axis to ankle pitch axis
  double lateral_foot_mm = 62.17; // foot centre (roll axis) to each rod end, sideways
  double lateral_crank_mm = 62.17;
  double crank_neutral_deg = 90.0;  // crank angle measured from the ground line at flat foot
  double ground_tilt_deg = 0.0;     // tilt of the ground line from vertical (sagittal plane)
  bool crossed = true;              // crossed four-bar (coupler crosses the ground line)
  bool roll_then_pitch = true;      // universal joint order from the shank
  int crank_sign_a = 1, crank_sign_b = 1;
};

struct AnkleConfig {
  std::string name;
  std::string pitch_joint, roll_joint;
  int motor_a = -1, motor_b = -1;   // a = robot's own LEFT motor, b = robot's own RIGHT motor
  JointParams pitch, roll;
  bool use_linkage = false;
  LinearAnkleParams linear;
  LinkageAnkleParams linkage;
  GainMatch gain_match = GainMatch::Mean;
};

struct SafetyConfig {
  double action_timeout_ms = 100.0;
  TimeoutAction on_action_timeout = TimeoutAction::Damp;
  TargetMode policy_targets = TargetMode::Limited;
  double soft_stop_zone = 0.1;  // rad: passthrough targets beyond a limit fade out over this zone
  double motor_can_timeout_ms = 200.0;  // motor-side watchdog (motor resets if the Pi goes silent)
  double feedback_lost_ms = 50.0;       // enabled motor without feedback this long -> fault
  double offline_after_ms = 500.0;      // disabled motor without feedback -> shown offline
  double disabled_poll_hz = 50.0;
  double enable_reply_timeout_ms = 25.0;
  int enable_retries = 3;
  double soft_start_s = 3.0;
  double soft_start_max_rate = 0.1;     // rad/s: soft start takes longer when a joint is far away
  double action_jump_warn = 0.5;        // rad: requested target jumped this much between two actions -> warning
  // Limit brake (all revolute joints, STANDBY/ACTIVE): while a joint moves toward a limit, the
  // limit its target may reach moves in by the braking distance v^2 / (2 * decel), so it brakes in
  // time instead of coasting into the hard stop. rad/s^2; 0 = off. Per joint: joint.brake_decel.
  double limit_brake_decel = 30.0;
  double temperature_warn_c = 70.0;
  double temperature_fault_c = 85.0;
  double position_hard_margin = 0.15;   // rad, measured outside range by more -> fault
  double branch_slack = 0.30;           // rad, tolerance when resolving the motor turn at power-on
  bool auto_revive = true;              // re-enable faulted/lost motors into DAMPING while in DAMP
  double revive_period_s = 2.0;
  int max_revive_attempts = 5;
  double estop_disable_after_s = 3.0;   // software e-stop: DAMP, then DISABLE after this long
  // measured joint speed above this (rad/s, revolute + ankle) for 3 ticks -> fault (0 = off).
  // Industrial "safely limited speed": catches runaways, wrong signs and encoder glitches.
  double joint_velocity_limit = 15.0;
  // black box: always records the last N seconds of every joint/motor; on a fault it keeps
  // recording post_s more seconds, then the node writes it to state_dir/blackbox/*.csv
  double blackbox_seconds = 4.0;
  double blackbox_post_s = 1.0;
  // fall detection from the IMU (needs the sensors node; without an IMU it does nothing)
  FallConfig fall;
};

struct RtConfig {
  int priority = 80;    // SCHED_FIFO priority (needs rtprio permission, see README)
  int cpu = 3;          // pin control thread to this core (-1 = no pinning)
  bool lock_memory = true;
};

struct RobotConfig {
  std::string source_file;
  double range_margin = 0.0;   // rad kept clear of both ends of every measured range
  // ankle motors only (rad, motor side): the ends of the ankle range are close to the linkage's
  // singular (toggle) poses, so they keep more clearance. < 0 = same as range_margin.
  double ankle_range_margin = -1.0;
  std::string config_hash;         // FNV-1a 64 of the file bytes: which config was running
  double rate_hz = 200.0;
  // true = this config drives the motors at full strength (the real robot). The node then
  // refuses `enable` unless it was started with allow_full_strength:=true, so a bench session
  // can never run it by accident. The bench tools generate configs with false.
  bool full_strength = false;
  // Which body part this instance drives (logs, diagnostics, tools). The same library runs the
  // lower body (this repo's nova_robot.yaml) and the upper body on its own Pi.
  std::string name = "lower_body";
  std::string motor_native_positive = "ccw";
  std::string state_dir;           // prismatic persistence lives here
  std::string calibration_file;
  std::vector<BusConfig> buses;
  std::vector<MotorConfig> motors;
  std::vector<AnkleConfig> ankles;
  std::vector<std::string> observation_order;
  SafetyConfig safety;
  RtConfig rt;

  int findMotor(const std::string& name) const;
  int findBus(const std::string& name) const;
};

// Throws std::runtime_error with a readable message on any problem.
RobotConfig loadRobotConfig(const std::string& path);

// ---------------------------------------------------------------- calibration
// Motor raw angle (rad, motor frame) that corresponds to joint zero (revolute) or to the
// neutral flat-foot pose (ankle motors). Written by the calibrate_zero service.
struct Calibration {
  std::map<std::string, std::optional<double>> zero_offset;
  std::optional<double> get(const std::string& motor) const;
};
Calibration loadCalibration(const std::string& path);  // missing file -> empty calibration
// Atomic write (tmp + fsync + rename). Returns false and fills err on failure.
bool saveCalibration(const std::string& path, const Calibration& c, std::string& err);

// ---------------------------------------------------------------- prismatic persistence
struct PrismaticState {
  double theta_abs = 0.0;   // multi-turn motor angle (rad, motor frame, relative to motor zero)
  double zero_theta = 0.0;  // theta_abs that corresponds to 0 mm
  bool homed = false;
  // false = the last save was taken while the screw MOVED (the node was driving it or it turned
  // faster than noise). A crash / power cut right then leaves a stale theta_abs that may be whole
  // turns off, so the next start does not trust it: UNHOMED (JP 2026-12-06). Missing in old
  // files -> true.
  bool still = true;
  // true = theta_abs was typed by hand (tools/leadscrew_set.py). The next start takes the motor
  // turn NEAREST to it (up to half a turn = 4 mm off) instead of the usual 0.6 rad check, then
  // clears the flag: the typed mm only picks the turn, the motor gives the exact position.
  bool manual = false;
};
std::map<std::string, PrismaticState> loadPrismaticStates(const std::string& path);
bool savePrismaticStates(const std::string& path, const std::map<std::string, PrismaticState>& s,
                         std::string& err);

bool atomicWriteFile(const std::string& path, const std::string& content, std::string& err);

}  // namespace nova
