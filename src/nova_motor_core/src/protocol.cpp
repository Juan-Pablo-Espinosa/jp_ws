#include "nova_motor_core/protocol.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace nova {

namespace {
// From the RobStride manuals (#define P_MIN/P_MAX/V_MAX/T_MAX/KP_MAX/KD_MAX per model).
// RS01 / RS05 are not on NOVA; their values come from the RobStride reference driver tables.
constexpr ModelSpec kSpecs[] = {
    {"RS00", 12.57f, 33.0f, 14.0f, 500.0f, 5.0f},
    {"RS01", 12.57f, 44.0f, 17.0f, 500.0f, 5.0f},
    {"RS02", 12.57f, 44.0f, 17.0f, 500.0f, 5.0f},
    {"RS03", 12.57f, 20.0f, 60.0f, 5000.0f, 100.0f},
    {"RS04", 12.57f, 15.0f, 120.0f, 5000.0f, 100.0f},
    {"RS05", 12.57f, 50.0f, 5.5f, 500.0f, 5.0f},
    {"RS06", 12.57f, 50.0f, 36.0f, 5000.0f, 100.0f},
};

uint32_t makeId(uint8_t type, uint16_t data2, uint8_t dest) {
  return (static_cast<uint32_t>(type & 0x1F) << 24) | (static_cast<uint32_t>(data2) << 8) | dest;
}

void putBe16(uint8_t* d, uint16_t v) {
  d[0] = static_cast<uint8_t>(v >> 8);
  d[1] = static_cast<uint8_t>(v & 0xFF);
}

uint16_t getBe16(const uint8_t* d) {
  return static_cast<uint16_t>((static_cast<uint16_t>(d[0]) << 8) | d[1]);
}

uint32_t getLe32(const uint8_t* d) {
  return static_cast<uint32_t>(d[0]) | (static_cast<uint32_t>(d[1]) << 8) |
         (static_cast<uint32_t>(d[2]) << 16) | (static_cast<uint32_t>(d[3]) << 24);
}

CanFrame paramFrame(uint8_t type, uint8_t motor_id, uint16_t index) {
  CanFrame f;
  f.id = makeId(type, kHostId, motor_id);
  f.data[0] = static_cast<uint8_t>(index & 0xFF);
  f.data[1] = static_cast<uint8_t>(index >> 8);
  return f;
}
}  // namespace

const ModelSpec& modelSpec(Model m) { return kSpecs[static_cast<int>(m)]; }

bool parseModel(const std::string& s_in, Model& out) {
  std::string s;
  for (char c : s_in) {
    if (c != '-' && c != '_' && c != ' ') s.push_back(static_cast<char>(std::toupper(c)));
  }
  if (s.size() == 1 && s[0] >= '0' && s[0] <= '6') s = "RS0" + s;
  for (int i = 0; i < 7; ++i) {
    if (s == kSpecs[i].name) {
      out = static_cast<Model>(i);
      return true;
    }
  }
  return false;
}

std::string faultString(uint8_t f) {
  if (f == 0) return "none";
  std::string s;
  auto add = [&s](const char* t) {
    if (!s.empty()) s += ",";
    s += t;
  };
  if (f & fault::kUndervoltage) add("undervoltage");
  if (f & fault::kOvercurrent) add("overcurrent");
  if (f & fault::kOvertemperature) add("overtemperature");
  if (f & fault::kMagneticEncoder) add("magnetic_encoder");
  if (f & fault::kStallOrHall) add("stall_overload/hall");
  if (f & fault::kUncalibrated) add("uncalibrated");
  return s;
}

uint16_t encodeU16(float v, float min, float max) {
  if (!std::isfinite(v)) v = min;
  v = std::clamp(v, min, max);
  const float n = (v - min) / (max - min);
  return static_cast<uint16_t>(std::lround(n * 65535.0f));
}

float decodeU16(uint16_t raw, float min, float max) {
  return min + (static_cast<float>(raw) / 65535.0f) * (max - min);
}

CanFrame makeMit(uint8_t motor_id, const ModelSpec& s, float pos, float vel, float kp, float kd,
                 float tff) {
  // Defensive: a NaN gain or velocity must never reach a motor.
  if (!std::isfinite(vel)) vel = 0.0f;
  if (!std::isfinite(kp)) kp = 0.0f;
  if (!std::isfinite(kd)) kd = 0.0f;
  if (!std::isfinite(tff)) tff = 0.0f;
  if (!std::isfinite(pos)) {  // no meaningful position: make it a pure damper
    pos = 0.0f;
    kp = 0.0f;
  }
  CanFrame f;
  f.id = makeId(kMitControl, encodeU16(tff, -s.t_max, s.t_max), motor_id);
  putBe16(&f.data[0], encodeU16(pos, -s.p_max, s.p_max));
  putBe16(&f.data[2], encodeU16(vel, -s.v_max, s.v_max));
  putBe16(&f.data[4], encodeU16(kp, 0.0f, s.kp_max));
  putBe16(&f.data[6], encodeU16(kd, 0.0f, s.kd_max));
  return f;
}

CanFrame makeEnable(uint8_t motor_id) {
  CanFrame f;
  f.id = makeId(kEnable, kHostId, motor_id);
  return f;
}

CanFrame makeStop(uint8_t motor_id, bool clear_fault) {
  CanFrame f;
  f.id = makeId(kStop, kHostId, motor_id);
  f.data[0] = clear_fault ? 1 : 0;
  return f;
}

CanFrame makeSetZero(uint8_t motor_id) {
  CanFrame f;
  f.id = makeId(kSetZero, kHostId, motor_id);
  f.data[0] = 1;
  return f;
}

CanFrame makeReadParam(uint8_t motor_id, uint16_t index) {
  return paramFrame(kParamRead, motor_id, index);
}

CanFrame makeWriteU8(uint8_t motor_id, uint16_t index, uint8_t value) {
  CanFrame f = paramFrame(kParamWrite, motor_id, index);
  f.data[4] = value;
  return f;
}

CanFrame makeWriteU32(uint8_t motor_id, uint16_t index, uint32_t value) {
  CanFrame f = paramFrame(kParamWrite, motor_id, index);
  for (int i = 0; i < 4; ++i) f.data[4 + i] = static_cast<uint8_t>((value >> (8 * i)) & 0xFF);
  return f;
}

CanFrame makeWriteFloat(uint8_t motor_id, uint16_t index, float value) {
  uint32_t raw = 0;
  std::memcpy(&raw, &value, sizeof(raw));
  return makeWriteU32(motor_id, index, raw);
}

std::optional<Feedback> decodeFeedback(const CanFrame& f, const ModelSpec& s) {
  if (!f.extended || f.len != 8 || frameType(f) != kFeedback) return std::nullopt;
  if ((f.id & 0xFF) != kHostId) return std::nullopt;
  Feedback fb;
  fb.motor_id = frameMotorId(f);
  fb.faults = static_cast<uint8_t>((f.id >> 16) & 0x3F);
  fb.mode = static_cast<uint8_t>((f.id >> 22) & 0x03);
  fb.position = decodeU16(getBe16(&f.data[0]), -s.p_max, s.p_max);
  fb.velocity = decodeU16(getBe16(&f.data[2]), -s.v_max, s.v_max);
  fb.torque = decodeU16(getBe16(&f.data[4]), -s.t_max, s.t_max);
  fb.temperature = static_cast<float>(getBe16(&f.data[6])) * 0.1f;
  return fb;
}

float ParamReply::asFloat() const {
  float v;
  std::memcpy(&v, &raw, sizeof(v));
  return v;
}

std::optional<ParamReply> decodeParamReply(const CanFrame& f) {
  if (!f.extended || f.len != 8 || frameType(f) != kParamRead) return std::nullopt;
  if ((f.id & 0xFF) != kHostId) return std::nullopt;
  ParamReply r;
  r.motor_id = frameMotorId(f);
  r.ok = ((f.id >> 16) & 0xFF) == 0;
  r.index = static_cast<uint16_t>(f.data[0] | (static_cast<uint16_t>(f.data[1]) << 8));
  r.raw = getLe32(&f.data[4]);
  return r;
}

std::optional<FaultReport> decodeFaultReport(const CanFrame& f) {
  if (!f.extended || f.len != 8 || frameType(f) != kFaultReport) return std::nullopt;
  FaultReport r;
  r.motor_id = frameMotorId(f);
  r.faults = getLe32(&f.data[0]);
  r.warnings = getLe32(&f.data[4]);
  return r;
}

}  // namespace nova
