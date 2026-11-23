#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "nova_motor_core/protocol.hpp"

using namespace nova;

TEST(Protocol, ModelTableMatchesManuals) {
  // Values from the 2026 RobStride manuals (#define V_MAX / T_MAX / KP_MAX / KD_MAX).
  EXPECT_FLOAT_EQ(modelSpec(Model::RS00).v_max, 33.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS00).t_max, 14.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS02).v_max, 44.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS02).t_max, 17.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS03).v_max, 20.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS03).t_max, 60.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS04).v_max, 15.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS04).t_max, 120.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS06).v_max, 50.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS06).t_max, 36.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS04).kp_max, 5000.0f);
  EXPECT_FLOAT_EQ(modelSpec(Model::RS02).kd_max, 5.0f);
}

TEST(Protocol, ParseModel) {
  Model m;
  EXPECT_TRUE(parseModel("RS04", m));
  EXPECT_EQ(m, Model::RS04);
  EXPECT_TRUE(parseModel("rs-02", m));
  EXPECT_EQ(m, Model::RS02);
  EXPECT_TRUE(parseModel("6", m));
  EXPECT_EQ(m, Model::RS06);
  EXPECT_FALSE(parseModel("RS09", m));
}

TEST(Protocol, EncodeDecodeRoundTrip) {
  for (float v : {-12.0f, -1.0f, 0.0f, 0.5f, 12.0f}) {
    const float r = decodeU16(encodeU16(v, -12.57f, 12.57f), -12.57f, 12.57f);
    EXPECT_NEAR(r, v, 25.14f / 65535.0f);
  }
  EXPECT_EQ(encodeU16(100.0f, -1, 1), 65535);
  EXPECT_EQ(encodeU16(-100.0f, -1, 1), 0);
  EXPECT_EQ(encodeU16(NAN, -1, 1), 0);
}

TEST(Protocol, MitFrameLayout) {
  const auto& s = modelSpec(Model::RS04);
  const CanFrame f = makeMit(13, s, 1.0f, 2.0f, 40.0f, 4.0f, 10.0f);
  EXPECT_EQ(frameType(f), kMitControl);
  EXPECT_EQ(f.id & 0xFF, 13u);
  const uint16_t t = static_cast<uint16_t>((f.id >> 8) & 0xFFFF);
  EXPECT_NEAR(decodeU16(t, -120, 120), 10.0f, 0.01f);
  const uint16_t p = static_cast<uint16_t>((f.data[0] << 8) | f.data[1]);
  const uint16_t v = static_cast<uint16_t>((f.data[2] << 8) | f.data[3]);
  const uint16_t kp = static_cast<uint16_t>((f.data[4] << 8) | f.data[5]);
  const uint16_t kd = static_cast<uint16_t>((f.data[6] << 8) | f.data[7]);
  EXPECT_NEAR(decodeU16(p, -12.57f, 12.57f), 1.0f, 1e-3f);
  // velocity uses the HARDWARE range of the model (+-15 for RS04), never a software limit
  EXPECT_NEAR(decodeU16(v, -15, 15), 2.0f, 1e-3f);
  EXPECT_NEAR(decodeU16(kp, 0, 5000), 40.0f, 0.1f);
  EXPECT_NEAR(decodeU16(kd, 0, 100), 4.0f, 0.01f);
}

TEST(Protocol, MitNaNBecomesSafe) {
  const auto& s = modelSpec(Model::RS02);
  const CanFrame f = makeMit(1, s, NAN, NAN, 10.0f, 1.0f, NAN);
  const uint16_t kp = static_cast<uint16_t>((f.data[4] << 8) | f.data[5]);
  EXPECT_EQ(kp, 0);  // no position -> no stiffness
}

TEST(Protocol, FeedbackDecodeFaultsAndMode) {
  const auto& s = modelSpec(Model::RS04);
  CanFrame f;
  // mode Run (2), faults overtemp(bit18) + uncalibrated(bit21), motor 13, host FD
  f.id = (2u << 24) | (2u << 22) | ((fault::kOvertemperature | fault::kUncalibrated) << 16) |
         (13u << 8) | kHostId;
  const uint16_t p = encodeU16(0.5f, -12.57f, 12.57f);
  const uint16_t v = encodeU16(-3.0f, -15, 15);
  const uint16_t t = encodeU16(20.0f, -120, 120);
  f.data[0] = p >> 8; f.data[1] = p & 0xFF;
  f.data[2] = v >> 8; f.data[3] = v & 0xFF;
  f.data[4] = t >> 8; f.data[5] = t & 0xFF;
  f.data[6] = 0x01; f.data[7] = 0x2C;  // 300 -> 30.0 C
  const auto fb = decodeFeedback(f, s);
  ASSERT_TRUE(fb.has_value());
  EXPECT_EQ(fb->motor_id, 13);
  EXPECT_EQ(fb->mode, kModeRun);
  EXPECT_EQ(fb->faults, fault::kOvertemperature | fault::kUncalibrated);
  EXPECT_NEAR(fb->position, 0.5f, 1e-3f);
  EXPECT_NEAR(fb->velocity, -3.0f, 1e-3f);
  EXPECT_NEAR(fb->torque, 20.0f, 0.01f);
  EXPECT_NEAR(fb->temperature, 30.0f, 1e-4f);
  EXPECT_EQ(faultString(fb->faults), "overtemperature,uncalibrated");
}

TEST(Protocol, FeedbackRejectsOtherHost) {
  CanFrame f;
  f.id = (2u << 24) | (13u << 8) | 0x01;  // not our host id
  EXPECT_FALSE(decodeFeedback(f, modelSpec(Model::RS04)).has_value());
}

TEST(Protocol, ParamWritesUseCorrectEncoding) {
  // run_mode is a uint8 in byte 4 (writing it as a float would always select MIT mode)
  CanFrame f = makeWriteU8(5, param::kRunMode, 5);
  EXPECT_EQ(frameType(f), kParamWrite);
  EXPECT_EQ(f.data[0], 0x05);
  EXPECT_EQ(f.data[1], 0x70);
  EXPECT_EQ(f.data[4], 5);
  EXPECT_EQ(f.data[5], 0);
  // canTimeout uint32 LE
  f = makeWriteU32(5, param::kCanTimeout, 4000);
  EXPECT_EQ(f.data[0], 0x28);
  EXPECT_EQ(f.data[4], 4000 & 0xFF);
  EXPECT_EQ(f.data[5], 4000 >> 8);
  // float LE
  f = makeWriteFloat(5, param::kLimitTorque, 12.5f);
  float v;
  std::memcpy(&v, &f.data[4], 4);
  EXPECT_FLOAT_EQ(v, 12.5f);
}

TEST(Protocol, ParamReplyDecode) {
  // manual example: read loc_kp (0x701E) value 30.0 from motor 0x7F
  CanFrame f;
  f.id = (17u << 24) | (0x7Fu << 8) | kHostId;
  const uint8_t d[8] = {0x1E, 0x70, 0, 0, 0x00, 0x00, 0xF0, 0x41};
  std::memcpy(f.data, d, 8);
  const auto r = decodeParamReply(f);
  ASSERT_TRUE(r.has_value());
  EXPECT_TRUE(r->ok);
  EXPECT_EQ(r->motor_id, 0x7F);
  EXPECT_EQ(r->index, 0x701E);
  EXPECT_FLOAT_EQ(r->asFloat(), 30.0f);
}
