// RobStride private CAN protocol (29-bit extended frames, 1 Mbit/s).
//
// Every number in this file was checked against the official RobStride user manuals
// (2026 English editions, copies in jp_ws/docs/manuals/):
//   - MIT ("operation control") ranges per model:    manual section 4.4 (#define P_MIN ...)
//   - Feedback frame layout (type 2):                   manual 4.1.2
//   - Parameter indices (0x70xx):                       manual 4.1.14
//   - canTimeout 0x7028: uint32, 20000 = 1 s            manual 4.1.14
//   - run_mode 0x7005 is a uint8 (NOT a float)          manual 4.1.14
#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace nova {

// ---------------------------------------------------------------- models
enum class Model : uint8_t { RS00 = 0, RS01, RS02, RS03, RS04, RS05, RS06 };

// Normalisation ranges of the MIT frame. These are WIRE ranges, not operating limits.
// The same ranges are used to encode commands AND decode feedback.
struct ModelSpec {
  const char* name;
  float p_max;   // rad   (position range is +-p_max)
  float v_max;   // rad/s (+-v_max)
  float t_max;   // N*m   (+-t_max)  == peak torque
  float kp_max;  // N*m/rad
  float kd_max;  // N*m*s/rad
};

const ModelSpec& modelSpec(Model m);
bool parseModel(const std::string& s, Model& out);  // accepts "RS04", "rs04", "RS-04", "4"

// ---------------------------------------------------------------- frames
constexpr uint8_t kHostId = 0xFD;

enum CommType : uint8_t {
  kGetId = 0,
  kMitControl = 1,
  kFeedback = 2,
  kEnable = 3,
  kStop = 4,
  kSetZero = 6,
  kParamRead = 17,
  kParamWrite = 18,
  kFaultReport = 21,
  kSave = 22,
};

namespace param {
constexpr uint16_t kRunMode = 0x7005;      // uint8: 0 MIT, 1 PP, 2 velocity, 3 current, 5 CSP
constexpr uint16_t kIqRef = 0x7006;        // float A
constexpr uint16_t kSpdRef = 0x700A;       // float rad/s
constexpr uint16_t kLimitTorque = 0x700B;  // float N*m
constexpr uint16_t kLocRef = 0x7016;       // float rad (CSP / PP target)
constexpr uint16_t kLimitSpd = 0x7017;     // float rad/s (CSP speed limit)
constexpr uint16_t kLimitCur = 0x7018;     // float A
constexpr uint16_t kMechPos = 0x7019;      // float rad (read only)
constexpr uint16_t kIqf = 0x701A;          // float A   (read only)
constexpr uint16_t kMechVel = 0x701B;      // float rad/s (read only)
constexpr uint16_t kVbus = 0x701C;         // float V   (read only)
constexpr uint16_t kCanTimeout = 0x7028;   // uint32, 20000 ticks = 1 s, 0 = disabled
constexpr uint16_t kZeroSta = 0x7029;      // uint8: 0 -> power-on range 0..2pi, 1 -> -pi..pi
constexpr uint16_t kDamper = 0x702A;       // uint8
constexpr uint16_t kAddOffset = 0x702B;    // float rad
}  // namespace param

// Motor mode reported in feedback bits 22..23
constexpr uint8_t kModeReset = 0;
constexpr uint8_t kModeCalibration = 1;
constexpr uint8_t kModeRun = 2;

// Fault flags = feedback CAN id bits 16..21, shifted down to bits 0..5
namespace fault {
constexpr uint8_t kUndervoltage = 1 << 0;
constexpr uint8_t kOvercurrent = 1 << 1;
constexpr uint8_t kOvertemperature = 1 << 2;
constexpr uint8_t kMagneticEncoder = 1 << 3;
constexpr uint8_t kStallOrHall = 1 << 4;  // "gridlock overload" on newer firmware, HALL on older
constexpr uint8_t kUncalibrated = 1 << 5;
}  // namespace fault
std::string faultString(uint8_t flags);

struct CanFrame {
  uint32_t id = 0;  // 29-bit identifier (no EFF flag)
  uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  uint8_t len = 8;
  bool extended = true;
};

inline uint8_t frameType(const CanFrame& f) { return static_cast<uint8_t>((f.id >> 24) & 0x1F); }
// For frames sent BY a motor (types 0, 2, 17, 21) the motor id sits in bits 8..15.
inline uint8_t frameMotorId(const CanFrame& f) { return static_cast<uint8_t>((f.id >> 8) & 0xFF); }

uint16_t encodeU16(float value, float min, float max);  // clamps; NaN -> encodes `min`
float decodeU16(uint16_t raw, float min, float max);

// MIT frame. Values are clamped to the model wire range here as a last line of defence.
// Non-finite inputs are replaced by safe values (pos -> 0 not allowed: caller must pass finite pos).
CanFrame makeMit(uint8_t motor_id, const ModelSpec& s, float pos, float vel, float kp, float kd,
                 float torque_ff);
CanFrame makeEnable(uint8_t motor_id);
CanFrame makeStop(uint8_t motor_id, bool clear_fault);
CanFrame makeSetZero(uint8_t motor_id);
CanFrame makeReadParam(uint8_t motor_id, uint16_t index);
CanFrame makeWriteU8(uint8_t motor_id, uint16_t index, uint8_t value);
CanFrame makeWriteU32(uint8_t motor_id, uint16_t index, uint32_t value);
CanFrame makeWriteFloat(uint8_t motor_id, uint16_t index, float value);

struct Feedback {
  uint8_t motor_id = 0;
  uint8_t mode = 0;
  uint8_t faults = 0;
  float position = 0.0f;     // rad, motor frame (wraps inside +-4pi)
  float velocity = 0.0f;     // rad/s
  float torque = 0.0f;       // N*m
  float temperature = 0.0f;  // deg C
};
std::optional<Feedback> decodeFeedback(const CanFrame& f, const ModelSpec& s);

struct ParamReply {
  uint8_t motor_id = 0;
  uint16_t index = 0;
  bool ok = false;     // status byte (bits 16..23) == 0
  uint32_t raw = 0;    // bytes 4..7 little endian
  float asFloat() const;
  uint8_t asU8() const { return static_cast<uint8_t>(raw & 0xFF); }
};
std::optional<ParamReply> decodeParamReply(const CanFrame& f);

// Type 21: bytes 0..3 fault word, bytes 4..7 warning word (little endian)
struct FaultReport {
  uint8_t motor_id = 0;
  uint32_t faults = 0;
  uint32_t warnings = 0;
};
std::optional<FaultReport> decodeFaultReport(const CanFrame& f);

}  // namespace nova
