#!/usr/bin/env python3
"""Tests for tools/fake_imu.py: the scenarios do what their description says, and the IMU fields
encode the tilt the same way the node reads it (FallDetector::tiltOf)."""
import math
import os
import subprocess
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
sys.path.insert(0, TOOLS)
import fake_imu as fi  # noqa: E402


def tilt_from_quat(q):          # same formula as fall.cpp
    w, x, y, z = q
    n = w * w + x * x + y * y + z * z
    return math.degrees(math.acos(max(-1, min(1, 1 - 2 * (x * x + y * y) / n))))


def tilt_from_acc(a):
    g = math.sqrt(sum(v * v for v in a))
    return math.degrees(math.acos(a[2] / g))


def over(scenario, limit=60.0, hold=0.1, tilt=0.0):
    """Longest time [s] the scenario stays above the limit with a valid IMU."""
    dur = fi.SCENARIOS[scenario][0]
    best = run = 0.0
    for i in range(int(dur * fi.RATE)):
        d, valid = fi.profile(scenario, i / fi.RATE, tilt)
        run = run + 1 / fi.RATE if (valid and d > limit) else 0.0
        best = max(best, run)
    return best


class FakeImu(unittest.TestCase):
    def test_fields_encode_the_tilt_like_the_node_reads_it(self):
        for deg in (0, 30, 60, 89, 120):
            q, cov, acc = fi.imu_fields(deg)
            self.assertEqual(cov, 0.0)
            self.assertAlmostEqual(tilt_from_quat(q), deg, places=6)
            self.assertAlmostEqual(tilt_from_acc(acc), deg, places=6)
            q, cov, acc = fi.imu_fields(deg, accel_only=True)
            self.assertEqual(cov, -1.0)
            self.assertAlmostEqual(tilt_from_acc(acc), deg, places=6)

    def test_scenarios_match_what_they_should_do(self):
        self.assertGreater(over('fall'), 0.1)       # a real fall: long over the limit
        for s in ('lean', 'spike', 'invalid'):
            self.assertLess(over(s), 0.1, s)         # never long enough to be a fall
        # getup starts lying down (already fallen: no second fault), then stays upright > 1 s
        self.assertEqual(fi.profile('getup', 0.0), (90.0, True))
        self.assertGreater(fi.SCENARIOS['getup'][0] - 1.0, 1.0)
        self.assertEqual(over('still'), 0.0)
        self.assertGreater(over('still', tilt=70), 0.1)
        self.assertEqual(fi.profile('getup', 3.0), (0.0, True))
        with self.assertRaises(ValueError):
            fi.profile('nope', 0)

    def test_refuses_the_real_robots_domain_without_real(self):
        env = dict(os.environ, ROS_DOMAIN_ID='0')
        r = subprocess.run([sys.executable, os.path.join(TOOLS, 'fake_imu.py'), 'fall'],
                           capture_output=True, text=True, env=env)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn('--real', r.stderr)


if __name__ == '__main__':
    unittest.main()
