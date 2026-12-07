#pragma once
// Fall detection (TASKS R2). Pure logic, no ROS: the node feeds it every IMU sample and, when it
// returns a reason, calls Controller::externalFault(reason) -> DAMP (left only by the operator).
//
// Tilt = angle between the base's up axis and the world's up axis, from the IMU orientation
// (quaternion, preferred) or, when the IMU gives no orientation, from the accelerometer (gravity
// direction; noisy while moving, the hold time filters that). The IMU frame is taken as the base
// frame: the sensors node must publish in the base (pelvis) frame.
//
// Fires once when the tilt stays above max_tilt_deg for hold_s. Re-arms only after the base has
// been upright again (below max_tilt_deg - 10 deg) for rearm_s, so one fall gives one fault.
// Invalid samples (imu_valid false, bad quaternion, free fall) restart the hold timer: they can
// never cause or hide a fall on their own. A silent IMU is the health monitor's job
// (nova_health expect_sensors -> nova_supervisor DAMPs).
#include <cmath>
#include <string>

namespace nova {

struct FallConfig {
  bool enabled = true;
  double max_tilt_deg = 60.0;  // base tilt above this ...
  double hold_s = 0.1;         // ... for this long -> fall
  double rearm_s = 1.0;        // upright this long after a fall -> armed again
};

struct ImuSample {
  bool valid = false;             // Observation.imu_valid
  bool has_orientation = false;   // false when orientation_covariance[0] == -1 (ROS convention)
  double qw = 1, qx = 0, qy = 0, qz = 0;
  double ax = 0, ay = 0, az = 0;  // m/s^2, an upright still IMU reads (0, 0, +9.81)
};

class FallDetector {
 public:
  explicit FallDetector(FallConfig c = {}) : c_(c) {}
  // t_s: monotonic time of the sample [s]. Returns a reason (non-empty) exactly once per fall.
  std::string update(double t_s, const ImuSample& s);
  // Tilt of the last usable sample [deg], NaN if none yet.
  double tiltDeg() const { return tilt_deg_; }
  bool fallen() const { return fallen_; }
  const FallConfig& config() const { return c_; }

  // Tilt [deg] of a sample, NaN when it cannot be computed (exposed for tests and tools).
  static double tiltOf(const ImuSample& s);

 private:
  FallConfig c_;
  double tilt_deg_ = std::nan("");
  double over_since_ = -1.0;    // < 0: not over the limit
  double upright_since_ = -1.0;
  bool fallen_ = false;
};

}  // namespace nova
