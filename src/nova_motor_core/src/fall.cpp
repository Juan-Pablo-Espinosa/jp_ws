#include "nova_motor_core/fall.hpp"

#include <cmath>
#include <cstdio>

namespace nova {

double FallDetector::tiltOf(const ImuSample& s) {
  double up;  // cosine of the tilt = world-up component of the base's z axis
  if (s.has_orientation) {
    const double n = s.qw * s.qw + s.qx * s.qx + s.qy * s.qy + s.qz * s.qz;
    if (!std::isfinite(n) || n < 0.5 || n > 1.5) return NAN;  // not a rotation
    up = 1.0 - 2.0 * (s.qx * s.qx + s.qy * s.qy) / n;
  } else {
    const double g = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    if (!std::isfinite(g) || g < 3.0) return NAN;  // free fall / impact: no gravity direction
    up = s.az / g;
  }
  up = std::fmax(-1.0, std::fmin(1.0, up));
  return std::acos(up) * 180.0 / M_PI;
}

std::string FallDetector::update(double t, const ImuSample& s) {
  if (!c_.enabled) return {};
  const double tilt = s.valid ? tiltOf(s) : NAN;
  if (std::isnan(tilt)) {  // unusable sample: restart the timers, decide nothing
    over_since_ = -1.0;
    upright_since_ = -1.0;
    return {};
  }
  tilt_deg_ = tilt;
  if (tilt > c_.max_tilt_deg) {
    upright_since_ = -1.0;
    if (over_since_ < 0.0) over_since_ = t;
    if (!fallen_ && t - over_since_ >= c_.hold_s) {
      fallen_ = true;
      char b[160];
      std::snprintf(b, sizeof(b), "FALL detected: base tilted %.0f deg (limit %.0f) for %.2f s", tilt,
                    c_.max_tilt_deg, t - over_since_);
      return b;
    }
    return {};
  }
  over_since_ = -1.0;
  if (fallen_ && tilt < c_.max_tilt_deg - 10.0) {
    if (upright_since_ < 0.0) upright_since_ = t;
    if (t - upright_since_ >= c_.rearm_s) fallen_ = false;
  } else {
    upright_since_ = -1.0;
  }
  return {};
}

}  // namespace nova
