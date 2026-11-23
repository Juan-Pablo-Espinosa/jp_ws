#include "nova_motor_core/ankle.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace nova {

namespace {
double wrapPi(double a) {
  while (a > M_PI) a -= 2 * M_PI;
  while (a <= -M_PI) a += 2 * M_PI;
  return a;
}
struct V3 {
  double x, y, z;
};
// Rotation about x (roll) and y (pitch). +roll lifts the robot-left side (+y up),
// +pitch rotates the toe (+x) downwards.
V3 rotX(const V3& v, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {v.x, c * v.y - s * v.z, s * v.y + c * v.z};
}
V3 rotY(const V3& v, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {c * v.x + s * v.z, v.y, -s * v.x + c * v.z};
}
}  // namespace

bool Jac2::invert(Jac2& out) const {
  const double det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
  if (std::abs(det) < 1e-9) return false;
  out.m[0][0] = m[1][1] / det;
  out.m[0][1] = -m[0][1] / det;
  out.m[1][0] = -m[1][0] / det;
  out.m[1][1] = m[0][0] / det;
  return true;
}

AnkleKinematics::AnkleKinematics(const AnkleConfig& cfg) : cfg_(cfg) {
  if (cfg_.use_linkage) {
    const auto& L = cfg_.linkage;
    const double tilt = L.ground_tilt_deg * M_PI / 180.0;
    // Motor axis above the ankle along the (possibly tilted) ground line.
    mx_ = L.ground_mm * std::sin(tilt);
    mz_ = L.ground_mm * std::cos(tilt);
    // Ground direction from motor to ankle, rotated by crank_neutral_deg (towards +x).
    const double ux = -std::sin(tilt), uz = -std::cos(tilt);
    const double a = L.crank_neutral_deg * M_PI / 180.0;
    const double cx_dir = ux * std::cos(a) - uz * std::sin(a);
    const double cz_dir = ux * std::sin(a) + uz * std::cos(a);
    phi0_ = std::atan2(cz_dir, cx_dir);
    const double cx = mx_ + L.crank_mm * std::cos(phi0_);
    const double cz = mz_ + L.crank_mm * std::sin(phi0_);
    // Follower pin: intersection of circle(C, rod) and circle(origin, follower).
    const double d = std::hypot(cx, cz);
    if (d > L.rod_mm + L.follower_mm || d < std::abs(L.rod_mm - L.follower_mm))
      throw std::runtime_error("ankle " + cfg_.name + ": linkage does not close at the neutral pose");
    const double aa = (L.follower_mm * L.follower_mm - L.rod_mm * L.rod_mm + d * d) / (2 * d);
    const double h = std::sqrt(std::max(0.0, L.follower_mm * L.follower_mm - aa * aa));
    const double px = aa * cx / d, pz = aa * cz / d;
    const double s1x = px + h * (-cz) / d, s1z = pz + h * cx / d;
    const double s2x = px - h * (-cz) / d, s2z = pz - h * cx / d;
    // side of a point relative to the ground line (motor -> ankle)
    auto side = [&](double x, double z) { return (0 - mx_) * (z - mz_) - (0 - mz_) * (x - mx_); };
    const bool crank_side = side(cx, cz) > 0;
    const bool s1_side = side(s1x, s1z) > 0;
    const bool pick1 = cfg_.linkage.crossed ? (s1_side != crank_side) : (s1_side == crank_side);
    fx0_ = pick1 ? s1x : s2x;
    fz0_ = pick1 ? s1z : s2z;
    double ma, mb;
    if (!linkageInverse(0, 0, ma, mb) || std::abs(ma) > 1e-6 || std::abs(mb) > 1e-6)
      throw std::runtime_error("ankle " + cfg_.name + ": linkage neutral is inconsistent");
  }
  j0_ = jacobian(0.0, 0.0);
  Jac2 inv;
  if (!j0_.invert(inv)) throw std::runtime_error("ankle " + cfg_.name + ": singular at neutral");
}

bool AnkleKinematics::linkageInverse(double pitch, double roll, double& ma, double& mb) const {
  const auto& L = cfg_.linkage;
  const double ps = pitch, rs = roll;
  double out[2];
  for (int side = 0; side < 2; ++side) {
    const double y_foot = side == 0 ? L.lateral_foot_mm : -L.lateral_foot_mm;  // a = robot left
    const double y_crank = side == 0 ? L.lateral_crank_mm : -L.lateral_crank_mm;
    V3 f{fx0_, y_foot, fz0_};
    f = L.roll_then_pitch ? rotX(rotY(f, ps), rs) : rotY(rotX(f, rs), ps);
    const double dx = f.x - mx_, dy = f.y - y_crank, dz = f.z - mz_;
    const double R = L.crank_mm, Lr = L.rod_mm;
    const double c = (R * R + dx * dx + dy * dy + dz * dz - Lr * Lr) / (2 * R);
    const double rho = std::hypot(dx, dz);
    if (rho < 1e-9 || std::abs(c / rho) > 1.0) return false;
    const double psi = std::atan2(dz, dx);
    const double ac = std::acos(c / rho);
    // The assembly branch of a closed chain never changes (short of passing a singularity),
    // so always take the root with the sign found at the neutral pose.
    int br = branch_[side];
    if (br == 0) {  // constructor: pick the root that reproduces the neutral crank angle
      br = std::abs(wrapPi(psi + ac - phi0_)) < std::abs(wrapPi(psi - ac - phi0_)) ? 1 : -1;
      branch_[side] = br;
    }
    const double rel = wrapPi(psi + br * ac - phi0_);
    out[side] = rel * (side == 0 ? L.crank_sign_a : L.crank_sign_b);
  }
  ma = out[0];
  mb = out[1];
  return true;
}

bool AnkleKinematics::inverse(double pitch, double roll, double& ma, double& mb) const {
  if (!std::isfinite(pitch) || !std::isfinite(roll)) return false;
  if (cfg_.use_linkage) return linkageInverse(pitch, roll, ma, mb);
  const auto& A = cfg_.linear;
  ma = A.a_pitch * pitch + A.a_roll * roll;
  mb = A.b_pitch * pitch + A.b_roll * roll;
  return true;
}

Jac2 AnkleKinematics::jacobian(double pitch, double roll) const {
  Jac2 J;
  if (!cfg_.use_linkage) {
    J.m[0][0] = cfg_.linear.a_pitch;
    J.m[0][1] = cfg_.linear.a_roll;
    J.m[1][0] = cfg_.linear.b_pitch;
    J.m[1][1] = cfg_.linear.b_roll;
    return J;
  }
  const double h = 1e-6;
  double a1, b1, a2, b2;
  if (linkageInverse(pitch + h, roll, a1, b1) && linkageInverse(pitch - h, roll, a2, b2)) {
    J.m[0][0] = (a1 - a2) / (2 * h);
    J.m[1][0] = (b1 - b2) / (2 * h);
  }
  if (linkageInverse(pitch, roll + h, a1, b1) && linkageInverse(pitch, roll - h, a2, b2)) {
    J.m[0][1] = (a1 - a2) / (2 * h);
    J.m[1][1] = (b1 - b2) / (2 * h);
  }
  return J;
}

bool AnkleKinematics::forward(double ma, double mb, double seed_p, double seed_r, double& pitch,
                              double& roll) const {
  if (!std::isfinite(ma) || !std::isfinite(mb)) return false;
  if (!cfg_.use_linkage) {
    Jac2 inv;
    if (!j0_.invert(inv)) return false;
    pitch = inv.m[0][0] * ma + inv.m[0][1] * mb;
    roll = inv.m[1][0] * ma + inv.m[1][1] * mb;
    return true;
  }
  double p = std::isfinite(seed_p) ? seed_p : 0.0;
  double r = std::isfinite(seed_r) ? seed_r : 0.0;
  double fa, fb;
  if (!linkageInverse(p, r, fa, fb)) {
    p = r = 0.0;  // seed unreachable: start from neutral (always reachable)
    if (!linkageInverse(p, r, fa, fb)) return false;
  }
  double err = std::hypot(fa - ma, fb - mb);
  for (int it = 0; it < 30 && err > 1e-10; ++it) {
    Jac2 inv;
    if (!jacobian(p, r).invert(inv)) return false;
    const double ea = fa - ma, eb = fb - mb;
    const double dp = inv.m[0][0] * ea + inv.m[0][1] * eb;
    const double dr = inv.m[1][0] * ea + inv.m[1][1] * eb;
    // damped Newton: halve the step until it is reachable and reduces the error
    double s = 1.0;
    bool improved = false;
    for (int h = 0; h < 12; ++h, s *= 0.5) {
      double na, nb;
      if (!linkageInverse(p - s * dp, r - s * dr, na, nb)) continue;
      const double ne = std::hypot(na - ma, nb - mb);
      if (ne < err) {
        p -= s * dp;
        r -= s * dr;
        fa = na;
        fb = nb;
        err = ne;
        improved = true;
        break;
      }
    }
    if (!improved) break;
  }
  if (std::abs(fa - ma) < 1e-6 && std::abs(fb - mb) < 1e-6) {
    pitch = p;
    roll = r;
    return true;
  }
  return false;
}

double AnkleKinematics::motorGain(double gp, double gr) const {
  // joint stiffness = J^T diag(k,k) J  ->  diag terms k*(J00^2+J10^2) and k*(J01^2+J11^2)
  const double sp = j0_.m[0][0] * j0_.m[0][0] + j0_.m[1][0] * j0_.m[1][0];
  const double sr = j0_.m[0][1] * j0_.m[0][1] + j0_.m[1][1] * j0_.m[1][1];
  const double kp = gp / sp, kr = gr / sr;
  switch (cfg_.gain_match) {
    case GainMatch::Pitch: return kp;
    case GainMatch::Roll: return kr;
    default: return 0.5 * (kp + kr);
  }
}

void AnkleKinematics::effectiveJointGains(double k, double& gp, double& gr) const {
  gp = k * (j0_.m[0][0] * j0_.m[0][0] + j0_.m[1][0] * j0_.m[1][0]);
  gr = k * (j0_.m[0][1] * j0_.m[0][1] + j0_.m[1][1] * j0_.m[1][1]);
}

std::string AnkleKinematics::describe() const {
  std::ostringstream o;
  o.precision(4);
  o << cfg_.name << " (" << (cfg_.use_linkage ? "linkage" : "linear") << "): J@neutral = [["
    << j0_.m[0][0] << ", " << j0_.m[0][1] << "], [" << j0_.m[1][0] << ", " << j0_.m[1][1] << "]]";
  if (cfg_.use_linkage) {
    o << " follower_pin=(" << fx0_ << "," << fz0_ << ")mm crank0=" << phi0_ * 180 / M_PI << "deg";
  }
  return o.str();
}

}  // namespace nova
