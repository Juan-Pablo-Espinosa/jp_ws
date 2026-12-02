#include "fake_bus.hpp"

#include <cmath>
#include <cstring>

namespace nova::test {

void SimMotor::powerOn() {
  // power-on frame: reported position lands in [0, 2pi) (zero_sta = 0)
  const double turns = std::floor(x / (2 * M_PI));
  frame_base = turns * 2 * M_PI;
  mode = kModeReset;
  run_mode = 0;
  can_timeout = 0;
  limit_torque = modelSpec(model).t_max;
  v = 0;
}

double SimMotor::reported() const {
  double r = x - frame_base;
  const double P = 8 * M_PI;
  r = std::fmod(r + 4 * M_PI, P);
  if (r < 0) r += P;
  return r - 4 * M_PI;
}

static uint16_t be16(const uint8_t* d) { return static_cast<uint16_t>((d[0] << 8) | d[1]); }

void FakeBus::reply(uint8_t id, const SimMotor& s) {
  const ModelSpec& sp = modelSpec(s.model);
  CanFrame f;
  f.id = (static_cast<uint32_t>(kFeedback) << 24) | (static_cast<uint32_t>(s.mode & 3) << 22) |
         (static_cast<uint32_t>(s.faults & 0x3F) << 16) | (static_cast<uint32_t>(id) << 8) | kHostId;
  const uint16_t p = encodeU16(static_cast<float>(std::isnan(s.pos_report_override) ? s.reported() : s.pos_report_override), -sp.p_max, sp.p_max);
  const uint16_t v = encodeU16(static_cast<float>(s.v + s.v_report_offset), -sp.v_max, sp.v_max);
  double tau = s.kp * (s.p_cmd - s.reported()) + s.kd * (s.v_cmd - s.v) + s.t_ff;
  if (s.mode != kModeRun) tau = 0;
  tau = std::max(-static_cast<double>(s.limit_torque), std::min<double>(s.limit_torque, tau));  // report what is APPLIED
  const uint16_t t = encodeU16(static_cast<float>(tau), -sp.t_max, sp.t_max);
  const uint16_t temp = 300;
  f.data[0] = p >> 8; f.data[1] = p & 0xFF;
  f.data[2] = v >> 8; f.data[3] = v & 0xFF;
  f.data[4] = t >> 8; f.data[5] = t & 0xFF;
  f.data[6] = temp >> 8; f.data[7] = temp & 0xFF;
  rx_.push_back(f);
}

bool FakeBus::send(const CanFrame& f) {
  const uint8_t type = frameType(f);
  const uint8_t id = static_cast<uint8_t>(f.id & 0xFF);
  auto it = motors_.find(id);
  if (tx_jam || it == motors_.end() || !it->second.powered) {
    ++stats_.tx_dropped;
    return false;
  }
  ++stats_.tx_ok;
  SimMotor& s = it->second;
  const ModelSpec& sp = modelSpec(s.model);
  switch (type) {
    case kStop:
      ++sent_stop;
      s.mode = kModeReset;
      if (f.data[0] == 1) s.faults = 0;
      reply(id, s);
      break;
    case kEnable:
      if (s.faults == 0) s.mode = kModeRun;
      s.since_cmd = 0;
      reply(id, s);
      break;
    case kParamWrite: {
      const uint16_t idx = static_cast<uint16_t>(f.data[0] | (f.data[1] << 8));
      uint32_t raw;
      std::memcpy(&raw, &f.data[4], 4);
      if (idx == param::kRunMode && s.mode == kModeReset) s.run_mode = f.data[4];
      if (idx == param::kCanTimeout) s.can_timeout = raw;
      if (idx == param::kLimitTorque) std::memcpy(&s.limit_torque, &raw, 4);
      reply(id, s);
      break;
    }
    case kParamRead: {
      const uint16_t idx = static_cast<uint16_t>(f.data[0] | (f.data[1] << 8));
      CanFrame r;
      r.id = (static_cast<uint32_t>(kParamRead) << 24) | (static_cast<uint32_t>(id) << 8) | kHostId;
      r.data[0] = f.data[0];
      r.data[1] = f.data[1];
      uint32_t raw = 0;
      if (idx == param::kRunMode) raw = s.run_mode;
      if (idx == param::kCanTimeout) raw = s.can_timeout;
      if (idx == param::kLimitTorque) std::memcpy(&raw, &s.limit_torque, 4);
      std::memcpy(&r.data[4], &raw, 4);
      rx_.push_back(r);
      break;
    }
    case kMitControl:
      ++sent_mit;
      s.p_cmd = decodeU16(be16(&f.data[0]), -sp.p_max, sp.p_max);
      s.v_cmd = decodeU16(be16(&f.data[2]), -sp.v_max, sp.v_max);
      s.kp = decodeU16(be16(&f.data[4]), 0, sp.kp_max);
      s.kd = decodeU16(be16(&f.data[6]), 0, sp.kd_max);
      s.t_ff = decodeU16(static_cast<uint16_t>((f.id >> 8) & 0xFFFF), -sp.t_max, sp.t_max);
      s.since_cmd = 0;
      reply(id, s);
      break;
    default:
      break;
  }
  return true;
}

bool FakeBus::recv(CanFrame& f) {
  if (rx_.empty()) return false;
  f = rx_.front();
  rx_.pop_front();
  return true;
}

void FakeBus::step(double dt) {
  for (auto& [id, s] : motors_) {
    if (!s.powered) continue;
    s.since_cmd += dt;
    if (s.mode == kModeRun && s.can_timeout > 0 && s.since_cmd * 20000.0 > s.can_timeout)
      s.mode = kModeReset;  // motor-side watchdog
    double tau = 0;
    if (s.mode == kModeRun) {
      tau = s.kp * (s.p_cmd - s.reported()) + s.kd * (s.v_cmd - s.v) + s.t_ff;
      tau = std::max(-static_cast<double>(s.limit_torque), std::min<double>(s.limit_torque, tau));
    }
    tau += s.ext_torque - 0.05 * s.v;
    if (s.stuck) {
      s.v = 0;
      continue;
    }
    // semi-implicit integration with a few sub-steps for stiffness
    const int n = 10;
    for (int i = 0; i < n; ++i) {
      double t = 0;
      if (s.mode == kModeRun) {
        t = s.kp * (s.p_cmd - s.reported()) + s.kd * (s.v_cmd - s.v) + s.t_ff;
        t = std::max(-static_cast<double>(s.limit_torque), std::min<double>(s.limit_torque, t));
      }
      t += s.ext_torque - (0.05 + s.friction_viscous) * s.v - s.gravity * std::sin(s.x - s.gravity_zero);
      if (s.x > s.wall_hi) {
        t -= s.wall_k * (s.x - s.wall_hi) + s.wall_c * std::max(0.0, s.v);
        s.wall_hits = std::max(s.wall_hits, s.x - s.wall_hi);
      } else if (s.x < s.wall_lo) {
        t += s.wall_k * (s.wall_lo - s.x) - s.wall_c * std::min(0.0, s.v);
        s.wall_hits = std::max(s.wall_hits, s.wall_lo - s.x);
      }
      if (s.friction_static > 0.0) {
        if (std::abs(s.v) < 1e-4 && std::abs(t) <= s.friction_static) {  // sticking
          s.v = 0.0;
          continue;
        }
        const double dir = std::abs(s.v) >= 1e-4 ? (s.v > 0 ? 1.0 : -1.0) : (t > 0 ? 1.0 : -1.0);
        t -= dir * s.friction_static;
        const double v_new = s.v + t / s.inertia * (dt / n);
        if (std::abs(s.v) >= 1e-4 && v_new * s.v < 0.0) {  // friction stops it, never reverses it
          s.v = 0.0;
          continue;
        }
        s.v = v_new;
      } else {
        s.v += t / s.inertia * (dt / n);
      }
      s.x += s.v * (dt / n);
    }
    (void)tau;
  }
}

}  // namespace nova::test
