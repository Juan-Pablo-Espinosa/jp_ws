#include <gtest/gtest.h>

#include <cmath>

#include "nova_motor_core/ankle.hpp"

using namespace nova;

static AnkleConfig baseConfig(bool linkage) {
  AnkleConfig a;
  a.name = "test_ankle";
  a.pitch = {-0.87, 0.87, 0, 15, 0.8, 5, 1, 0};
  a.roll = {-0.44, 0.44, 0, 15, 0.8, 5, 1, 0};
  a.use_linkage = linkage;
  return a;  // linear/linkage params: struct defaults = NOVA numbers
}

TEST(Ankle, LinearRoundTrip) {
  AnkleKinematics k(baseConfig(false));
  for (double p : {-0.8, -0.3, 0.0, 0.4, 0.85})
    for (double r : {-0.4, 0.0, 0.2, 0.44}) {
      double ma, mb, pp, rr;
      ASSERT_TRUE(k.inverse(p, r, ma, mb));
      EXPECT_NEAR(ma, 2.16 * p + 2.13 * r, 1e-12);
      EXPECT_NEAR(mb, 2.16 * p - 2.13 * r, 1e-12);
      ASSERT_TRUE(k.forward(ma, mb, 0, 0, pp, rr));
      EXPECT_NEAR(pp, p, 1e-9);
      EXPECT_NEAR(rr, r, 1e-9);
    }
}

TEST(Ankle, LinkageClosesAtNeutral) {
  AnkleKinematics k(baseConfig(true));
  double ma, mb;
  ASSERT_TRUE(k.inverse(0, 0, ma, mb));
  EXPECT_NEAR(ma, 0, 1e-9);
  EXPECT_NEAR(mb, 0, 1e-9);
}

TEST(Ankle, LinkageRoundTripOverReachableRange) {
  // NOTE: with crank 29.2 mm / follower 63.2 mm the mechanism can only swing ~0.96 rad of
  // pitch in total, so the sim's +-0.87 rad is NOT reachable (see docs/REFERENCE.md "Ankle range").
  AnkleKinematics k(baseConfig(true));
  int checked = 0;
  for (double p = -0.8; p <= 0.8; p += 0.05)
    for (double r = -0.4; r <= 0.4; r += 0.05) {
      double ma, mb, pp, rr;
      if (!k.inverse(p, r, ma, mb)) continue;
      ASSERT_TRUE(k.forward(ma, mb, 0, 0, pp, rr)) << p << " " << r;  // cold start from neutral
      EXPECT_NEAR(pp, p, 1e-6);
      EXPECT_NEAR(rr, r, 1e-6);
      ++checked;
    }
  EXPECT_GT(checked, 100);
  // the central region must always be reachable
  for (double p : {-0.2, 0.0, 0.2})
    for (double r : {-0.1, 0.0, 0.1}) {
      double ma, mb;
      EXPECT_TRUE(k.inverse(p, r, ma, mb)) << p << " " << r;
    }
}

TEST(Ankle, LinkageJacobianIsNearLinearEstimate) {
  // Around neutral the exact model should be in the same ballpark as 63.2/29.2 and 62.17/29.2.
  AnkleKinematics k(baseConfig(true));
  const Jac2 J = k.jacobian(0, 0);
  std::cout << k.describe() << std::endl;
  EXPECT_NEAR(std::abs(J.m[0][0]), 2.16, 0.9);
  EXPECT_NEAR(std::abs(J.m[0][1]), 2.13, 0.9);
  // symmetric: same pitch effect on both motors, opposite roll effect
  EXPECT_NEAR(J.m[0][0], J.m[1][0], 1e-6);
  EXPECT_NEAR(J.m[0][1], -J.m[1][1], 1e-6);
}

TEST(Ankle, GainMatching) {
  AnkleConfig c = baseConfig(false);
  c.gain_match = GainMatch::Pitch;
  AnkleKinematics k(c);
  const double km = k.motorGain(20.0, 20.0);
  double gp, gr;
  k.effectiveJointGains(km, gp, gr);
  EXPECT_NEAR(gp, 20.0, 1e-9);                     // pitch matched exactly
  EXPECT_NEAR(gr, 20.0 * (2.13 * 2.13) / (2.16 * 2.16), 1e-9);
}
