// Parallel ankle: two motors (robot's own LEFT = a, RIGHT = b) drive pitch + roll of the foot.
//
// Joint space q = (pitch, roll) [rad] is what the policy sees (two serial revolute joints).
// Motor space m = (ma, mb) [rad] is each motor's angle RELATIVE to its calibrated flat-foot
// neutral, already multiplied by the motor's direction sign.
//
// Two models:
//   linear  : m = A q  with a constant 2x2 matrix (default; simple to verify on the bench)
//   linkage : exact closed-chain geometry
//             - sagittal plane: crank (on motor) -> rod -> follower (on foot), crossed or open
//             - roll: the rod end sits lateral_foot_mm sideways from the roll axis, so rolling
//               the foot moves that rod end straight up/down
//             IK is closed form, FK is Newton on the IK (warm-started, 2-3 iterations at 200 Hz).
#pragma once

#include <string>

#include "nova_motor_core/config.hpp"

namespace nova {

struct Jac2 {
  double m[2][2] = {{0, 0}, {0, 0}};  // m[i][j] = d motor_i / d q_j   (q0 = pitch, q1 = roll)
  bool invert(Jac2& out) const;
};

class AnkleKinematics {
 public:
  explicit AnkleKinematics(const AnkleConfig& cfg);  // throws if the geometry does not close

  // joint -> motor. false if the pose is not reachable (linkage only).
  bool inverse(double pitch, double roll, double& ma, double& mb) const;
  // motor -> joint, seeded with the previous solution. false if it did not converge.
  bool forward(double ma, double mb, double seed_pitch, double seed_roll, double& pitch,
               double& roll) const;
  Jac2 jacobian(double pitch, double roll) const;

  // Motor gain that reproduces the joint-space gains at the neutral pose (see gain_match).
  // Both motors get the same value (the mechanism is symmetric).
  double motorGain(double joint_gain_pitch, double joint_gain_roll) const;
  // Joint-space gains that a given motor gain actually produces at neutral (for logging).
  void effectiveJointGains(double motor_gain, double& pitch_gain, double& roll_gain) const;

  std::string describe() const;

 private:
  bool linkageInverse(double pitch, double roll, double& ma, double& mb) const;

  AnkleConfig cfg_;
  // linkage geometry (mm), sagittal coordinates x forward, z up, ankle centre at origin
  double mx_ = 0, mz_ = 0;        // motor axis
  double fx0_ = 0, fz0_ = 0;      // follower (rod end) on the foot at neutral
  double phi0_ = 0;               // crank angle at neutral (absolute, rad)
  mutable int branch_[2] = {0, 0};  // IK root sign per side, fixed at construction
  Jac2 j0_;                       // jacobian at neutral
};

}  // namespace nova
