// Fall detection with a fake IMU (TASKS R2): tilt from quaternion or accelerometer, hold time,
// one fault per fall, re-arm after standing up, invalid samples never decide anything.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "fake_bus.hpp"
#include "nova_motor_core/config.hpp"
#include "nova_motor_core/controller.hpp"
#include "nova_motor_core/fall.hpp"

using nova::FallConfig;
using nova::FallDetector;
using nova::ImuSample;

namespace {

// IMU pitched forward by deg (rotation about y), orientation given.
ImuSample quat(double deg, bool valid = true) {
  ImuSample s;
  s.valid = valid;
  s.has_orientation = true;
  const double h = deg * M_PI / 360.0;
  s.qw = std::cos(h);
  s.qy = std::sin(h);
  return s;
}

// Same tilt, accelerometer only (no orientation): gravity seen in the IMU frame.
ImuSample accel(double deg, double g = 9.81) {
  ImuSample s;
  s.valid = true;
  s.has_orientation = false;
  const double r = deg * M_PI / 180.0;
  s.ax = -g * std::sin(r);
  s.az = g * std::cos(r);
  return s;
}

// Feed the same sample at 200 Hz from t0 for dur seconds; returns the first reason (or "").
std::string feed(FallDetector& d, const ImuSample& s, double t0, double dur, double* fired_at = nullptr) {
  std::string first;
  for (double t = t0; t < t0 + dur - 1e-9; t += 0.005) {
    const std::string r = d.update(t, s);
    if (!r.empty() && first.empty()) {
      first = r;
      if (fired_at) *fired_at = t;
    }
  }
  return first;
}

}  // namespace

TEST(Fall, TiltFromQuaternionAndFromAccelerometer) {
  for (double deg : {0.0, 10.0, 45.0, 60.0, 90.0, 135.0, 180.0}) {
    EXPECT_NEAR(FallDetector::tiltOf(quat(deg)), deg, 1e-6) << deg;
    EXPECT_NEAR(FallDetector::tiltOf(accel(deg)), deg, 1e-6) << deg;
  }
  ImuSample roll = quat(0);  // rolled sideways by 70 deg
  roll.qy = 0;
  roll.qx = std::sin(70 * M_PI / 360);
  roll.qw = std::cos(70 * M_PI / 360);
  EXPECT_NEAR(FallDetector::tiltOf(roll), 70.0, 1e-6);
  ImuSample yaw = quat(0);   // turning on the spot is not a tilt
  yaw.qz = std::sin(1.0);
  yaw.qw = std::cos(1.0);
  EXPECT_NEAR(FallDetector::tiltOf(yaw), 0.0, 1e-6);
}

TEST(Fall, StandingAndLeaningDoNothing) {
  FallDetector d;
  EXPECT_EQ(feed(d, quat(0), 0, 2), "");
  EXPECT_EQ(feed(d, quat(55), 2, 5), "");  // leaning hard, still under 60
  EXPECT_FALSE(d.fallen());
  EXPECT_NEAR(d.tiltDeg(), 55, 1e-6);
}

TEST(Fall, TiltOverTheLimitForTheHoldTimeFiresOnce) {
  FallDetector d;
  feed(d, quat(0), 0, 1);
  double at = -1;
  const std::string why = feed(d, quat(80), 1, 2, &at);
  ASSERT_NE(why, "");
  EXPECT_NE(why.find("FALL"), std::string::npos) << why;
  EXPECT_NE(why.find("80 deg"), std::string::npos) << why;
  EXPECT_NEAR(at - 1.0, 0.1, 0.006);         // after hold_s, not before
  EXPECT_TRUE(d.fallen());
  EXPECT_EQ(feed(d, quat(90), 3, 5), "");    // lying there: no second fault
}

TEST(Fall, AShortSpikeIsNotAFall) {
  FallDetector d;
  feed(d, quat(0), 0, 1);
  EXPECT_EQ(feed(d, quat(75), 1, 0.08), "");  // 80 ms over the limit (impact, kick)
  EXPECT_EQ(feed(d, quat(10), 1.08, 1), "");
  EXPECT_EQ(feed(d, quat(75), 2.08, 0.08), "");
  EXPECT_FALSE(d.fallen());
}

TEST(Fall, RearmsOnlyAfterStandingUpForRearmTime) {
  FallDetector d;
  ASSERT_NE(feed(d, quat(90), 0, 1), "");
  EXPECT_EQ(feed(d, quat(55), 1, 3), "");     // half up (within 10 deg hysteresis): still fallen
  EXPECT_TRUE(d.fallen());
  EXPECT_EQ(feed(d, quat(5), 4, 0.5), "");    // upright, but not for rearm_s yet
  EXPECT_TRUE(d.fallen());
  EXPECT_EQ(feed(d, quat(5), 4.5, 0.6), "");
  EXPECT_FALSE(d.fallen());                    // re-armed
  EXPECT_NE(feed(d, quat(80), 6, 1), "");      // a second fall is caught again
}

TEST(Fall, InvalidSamplesNeitherCauseNorHideAFall) {
  FallDetector d;
  EXPECT_EQ(feed(d, quat(90, false), 0, 2), "");          // imu_valid false
  ImuSample bad = quat(90);
  bad.qw = bad.qx = bad.qy = bad.qz = 0;                    // not a rotation
  EXPECT_EQ(feed(d, bad, 2, 1), "");
  EXPECT_EQ(feed(d, accel(90, 0.5), 3, 1), "");             // free fall: no gravity direction
  ImuSample nan = quat(90);
  nan.qw = NAN;
  EXPECT_EQ(feed(d, nan, 4, 1), "");
  EXPECT_FALSE(d.fallen());
  // invalid samples in the middle of a tilt restart the hold timer...
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(feed(d, quat(80), 5 + i * 0.1, 0.05), "");
    EXPECT_EQ(feed(d, quat(80, false), 5.05 + i * 0.1, 0.05), "");
  }
  // ...and a real, steady fall is still caught
  EXPECT_NE(feed(d, quat(80), 7, 1), "");
}

TEST(Fall, AccelerometerOnlyImuWorksToo) {
  FallDetector d;
  EXPECT_EQ(feed(d, accel(20), 0, 1), "");
  EXPECT_NE(feed(d, accel(85), 1, 1), "");
}

TEST(Fall, DisabledNeverFires) {
  FallConfig c;
  c.enabled = false;
  FallDetector d(c);
  EXPECT_EQ(feed(d, quat(120), 0, 3), "");
}

TEST(Fall, ConfigIsReadAndChecked) {
  nova::RobotConfig c = nova::loadRobotConfig(NOVA_EXAMPLE_CONFIG);
  EXPECT_TRUE(c.safety.fall.enabled);
  EXPECT_DOUBLE_EQ(c.safety.fall.max_tilt_deg, 60.0);
  EXPECT_DOUBLE_EQ(c.safety.fall.hold_s, 0.1);
  EXPECT_DOUBLE_EQ(c.safety.fall.rearm_s, 1.0);
  nova::RobotConfig u = nova::loadRobotConfig(NOVA_UPPER_EXAMPLE_CONFIG);  // no fall: section
  EXPECT_TRUE(u.safety.fall.enabled);
  EXPECT_DOUBLE_EQ(u.safety.fall.max_tilt_deg, 60.0);
}

TEST(Fall, ConfigRejectsALimitThatCouldNeverFire) {
  std::ifstream in(NOVA_EXAMPLE_CONFIG);
  std::stringstream ss;
  ss << in.rdbuf();
  std::string y = ss.str();
  const std::string key = "    max_tilt_deg: 60.0";
  const auto at = y.find(key);
  ASSERT_NE(at, std::string::npos);
  y.replace(at, key.size(), "    max_tilt_deg: 100.0");
  const std::string p = "/tmp/nova_fall_config_test.yaml";
  { std::ofstream(p) << y; }
  EXPECT_THROW(nova::loadRobotConfig(p), std::runtime_error);
  std::remove(p.c_str());
}
