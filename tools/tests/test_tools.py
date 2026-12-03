#!/usr/bin/env python3
"""Unit tests for the bench tools' pure logic (no ROS, no robot, ~2 s).

    python3 -m unittest discover -s ~/jp_ws/tools/tests -v

What is covered: bench config generation (levels, any limb, the full-strength lock, passthrough
only for the policy level), motion profiles (no overshoot, speed caps), the friction / inertia
identification (synthetic joints with KNOWN values, with and without stiction), the trajectory
analysis, and the leadscrew analysis.
"""
import importlib.machinery
import math
import os
import random
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
CFG_DIR = os.path.join(os.path.dirname(TOOLS), 'src', 'nova_control', 'config')
os.environ['NOVA_STATE'] = tempfile.mkdtemp(prefix='nova_tools_test_')   # never the real state/
sys.path.insert(0, TOOLS)


def load(name):
    return importlib.machinery.SourceFileLoader(name, os.path.join(TOOLS, name + '.py')).load_module()


mv = load('move')
ch = load('characterize')
tt = load('traj_test')


class BenchConfigs(unittest.TestCase):
    def test_every_level_is_torque_limited_and_never_full_strength(self):
        mv.MAIN = os.path.join(CFG_DIR, 'nova_robot.yaml')
        for level in mv.LEVELS:
            path, c = mv.make_config(level, leadscrews=True)
            self.assertTrue(path.startswith(os.environ['NOVA_STATE']))
            self.assertFalse(c['robot']['full_strength'], level)
            for name, m in c['motors'].items():
                if m.get('enabled') is False:
                    continue
                self.assertTrue(name.startswith('right_'), name)
                self.assertLessEqual(m['torque_limit'], 40.0, name)

    def test_only_the_policy_level_is_passthrough(self):
        mv.MAIN = os.path.join(CFG_DIR, 'nova_robot.yaml')
        for level in mv.LEVELS:
            path, c = mv.make_config(level)
            self.assertEqual(mv.is_passthrough(path), level == 'policy', level)

    def test_levels_work_for_an_arm_too(self):
        # a joint kind the levels do not know (shoulder) gets a fraction of its full cap
        mv.MAIN = os.path.join(CFG_DIR, 'upper_body.example.yaml')
        try:
            _, c = mv.make_config('weak', leg='right', leadscrews=True)
        finally:
            mv.MAIN = os.path.join(CFG_DIR, 'nova_robot.yaml')
        m = c['motors']
        self.assertNotEqual(m['right_shoulder_pitch'].get('enabled'), False)
        self.assertAlmostEqual(m['right_shoulder_pitch']['torque_limit'], 6.0)    # 10 % of 60
        self.assertEqual(m['left_shoulder_pitch'].get('enabled'), False)
        self.assertNotEqual(m['right_forearm_prismatic'].get('enabled'), False)
        self.assertEqual(c['robot']['name'], 'upper_body')

    def test_instance_topics(self):
        self.assertEqual(mv.topic('actions'), mv.NS + '/actions')
        self.assertEqual(mv.diag_name(), mv.NS.strip('/') + '/controller')


class Profiles(unittest.TestCase):
    def test_trapezoid_arrives_without_overshoot_or_speeding(self):
        for dist, v, a in ((0.5, 0.2, 1.5), (0.01, 0.8, 1.5), (30.0, 15.0, 20.0)):
            T, s = ch.trapezoid(dist, v, a)
            pts = [s(T * i / 400) for i in range(401)]
            self.assertAlmostEqual(pts[-1], dist, places=9)
            self.assertLessEqual(max(pts), dist + 1e-12)
            speeds = [(pts[i + 1] - pts[i]) / (T / 400) for i in range(400)]
            self.assertLessEqual(max(speeds), v * 1.001)
        self.assertEqual(ch.trapezoid(0.0, 1.0, 1.0)[0], 0.0)

    def test_joint_plan_stays_inside_the_limits(self):
        lo, hi = -0.5, 0.4
        steps = ch.plan_joint(lo, hi, 0.1, math.radians(30), 1.5, 60.0)
        self.assertTrue(steps)
        for phase, dur, fn in steps:
            for i in range(101):
                q = fn(dur * i / 100)
                self.assertGreaterEqual(q, lo + ch.EXTRA_MARGIN - 1e-9, phase)
                self.assertLessEqual(q, hi - ch.EXTRA_MARGIN + 1e-9, phase)

    def test_minjerk_profile(self):
        q, v = tt.profile('minjerk', 0.0, 1.5, 1.0)
        self.assertAlmostEqual(q(0.0), 0.0)
        self.assertAlmostEqual(q(1.0), 1.5)
        self.assertAlmostEqual(q(2.0), 1.5)          # holds after the end
        self.assertAlmostEqual(v(0.0), 0.0)
        self.assertAlmostEqual(v(0.5), 1.875 * 1.5)  # peak speed 1.875 D / T


def synthetic_joint(J, Fc, Fs, vs, b, G, noise=0.02, seed=1):
    """rows (t, phase, q, v, tau) of a joint following characterize's own plan, from a KNOWN model."""
    rnd = random.Random(seed)
    st = dict(Fs=Fs, Fc=Fc, vs=vs, b=b)
    rows, t = [], 0.0
    for phase, dur, fn in ch.plan_joint(-0.6, 0.6, 0.0, math.radians(25), 1.5, 60.0):
        n = int(dur / 0.005)
        for i in range(n):
            tl = i * 0.005
            q = fn(tl)
            v = (fn(tl + 1e-4) - fn(tl - 1e-4)) / 2e-4
            a = (fn(tl + 1e-3) - 2 * q + fn(tl - 1e-3)) / 1e-6
            fr = float(ch.friction_model(__import__('numpy').array([v]), st)[0])
            tau = J * a + fr + G * math.sin(q) + rnd.gauss(0, noise)
            rows.append((t + tl, phase, q + rnd.gauss(0, 1e-4), v + rnd.gauss(0, 0.01), tau))
        t += dur + 0.05
    return rows


class Identification(unittest.TestCase):
    def test_plain_friction_is_not_mistaken_for_stiction(self):
        st = ch.fit_stribeck([(0.05, 1.015), (0.1, 1.03), (0.2, 1.06), (0.4, 1.12), (0.8, 1.24)])
        self.assertAlmostEqual(st['Fc'], 1.0, delta=0.02)
        self.assertAlmostEqual(st['Fs'], st['Fc'])        # no stiction invented
        self.assertAlmostEqual(st['b'], 0.3, delta=0.03)

    def test_stiction_is_found(self):
        f = lambda v: 0.7 + 0.6 * math.exp(-(v / 0.2) ** 2)   # noqa: E731  (the real knee, roughly)
        st = ch.fit_stribeck([(s, f(s)) for s in (0.05, 0.1, 0.2, 0.4, 0.7)])
        self.assertAlmostEqual(st['Fs'], 1.3, delta=0.1)
        self.assertAlmostEqual(st['Fc'], 0.7, delta=0.1)
        self.assertEqual(st['b'], 0.0)

    def test_known_joint_is_recovered(self):
        r = ch.fit_revolute(synthetic_joint(J=0.4, Fc=0.8, Fs=0.8, vs=0.1, b=0.2, G=5.0))
        self.assertAlmostEqual(r['Fs'], 0.8, delta=0.08)
        self.assertAlmostEqual(r['grav'], 5.0, delta=0.25)
        self.assertAlmostEqual(r['J'], 0.4, delta=0.08)
        self.assertGreater(r['r2'], 0.9)

    def test_known_sticky_joint_is_recovered(self):
        r = ch.fit_revolute(synthetic_joint(J=0.2, Fc=0.7, Fs=1.3, vs=0.2, b=0.0, G=4.7, seed=3))
        self.assertAlmostEqual(r['sweep_Fs'], 1.3, delta=0.15)
        self.assertAlmostEqual(r['Fs'], 0.7, delta=0.1)       # moving friction
        self.assertAlmostEqual(r['J'], 0.2, delta=0.06)

    def test_leadscrew_drag_and_load(self):
        rows, t = [], 0.0
        for spd in (2.0, 5.0):
            for sign, ph in ((1, 'up%.1f' % spd), (-1, 'down%.1f' % spd)):
                for i in range(int(10.0 / spd / 0.005)):
                    mm = (i * 0.005 * spd) if sign > 0 else 10.0 - i * 0.005 * spd
                    rows.append((t, ph, mm, sign * spd, sign * (0.5 + 0.02 * spd) + 0.1))
                    t += 0.005
        r = ch.fit_screw(rows)
        self.assertEqual(len(r['per_speed']), 2)
        for p in r['per_speed']:
            self.assertAlmostEqual(p['drag'], 0.5 + 0.02 * p['speed'], places=6)
            self.assertAlmostEqual(p['load'], 0.1, places=6)


class PastLimitTest(unittest.TestCase):
    """traj_test --past-limit verdict: the joint must stop at the limit."""
    def test_stops_at_the_limit_passes(self):
        lim = math.radians(0.5)
        q = [math.radians(x) for x in (-40, -20, -5, 0.0, 0.6, 0.9, 0.7)]
        past, probs = tt.past_limit_verdict(q, lim, +1, [])
        self.assertAlmostEqual(math.degrees(past), 0.4, places=6)
        self.assertEqual(probs, [])

    def test_overrun_fails(self):
        past, probs = tt.past_limit_verdict([0.0, math.radians(3.0)], math.radians(0.5), +1, [])
        self.assertTrue(probs and 'past the limit' in probs[0])

    def test_lower_limit_and_faults(self):
        lim = math.radians(-99.5)
        past, probs = tt.past_limit_verdict([math.radians(-99.0)], lim, -1, ['FAULT: x'])
        self.assertEqual(past, 0.0)
        self.assertEqual(probs, ['event: FAULT: x'])

    def test_only_the_knee(self):
        self.assertEqual(tt.PAST_LIMIT_JOINTS, ('knee',))


class Trajectory(unittest.TestCase):
    def test_perfect_tracking_has_no_lag_and_passes(self):
        q, v = tt.profile('minjerk', 0.0, 1.0, 1.0)
        rows = [(i * 0.005 - 0.2, q(i * 0.005 - 0.2), v(i * 0.005 - 0.2), 1.0) for i in range(600)]
        m = tt.analyse(rows, q, v, 0.0, 1.0, 1.0, 40.0)
        self.assertEqual(m['lag'], 0.0)
        self.assertEqual(m['overshoot'], 0.0)
        self.assertEqual(tt.verdict(m, [], True, 75.0, 7.0), [])

    def test_lagging_joint_is_measured(self):
        q, v = tt.profile('minjerk', 0.0, 1.0, 1.0)
        rows = [(i * 0.005 - 0.2, q(i * 0.005 - 0.3), v(i * 0.005 - 0.3), 1.0) for i in range(700)]
        m = tt.analyse(rows, q, v, 0.0, 1.0, 1.0, 40.0)
        self.assertAlmostEqual(m['lag'], 0.1, delta=0.006)

    def test_overshoot_fails(self):
        q, v = tt.profile('minjerk', 0.0, 1.0, 1.0)
        rows = [(i * 0.005, q(i * 0.005) + (0.2 if i * 0.005 > 1.1 else 0.0), 0.0, 1.0) for i in range(500)]
        m = tt.analyse(rows, q, v, 0.0, 1.0, 1.0, 40.0)
        self.assertIn('overshoot', tt.verdict(m, [], True, 75.0, 7.0))


if __name__ == '__main__':
    unittest.main()
