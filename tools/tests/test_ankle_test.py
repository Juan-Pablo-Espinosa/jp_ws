#!/usr/bin/env python3
"""Tests for tools/ankle_test.py (the powered ankle sign test): the config it generates."""
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import ankle_test as at  # noqa: E402

MAIN = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'src', 'nova_control', 'config', 'nova_robot.yaml')


class MakeConfig(unittest.TestCase):
    def setUp(self):
        self.path, self.c, self.a = at.make_config(MAIN, tempfile.mkdtemp())

    def test_only_the_two_ankle_motors_are_powered_and_weak(self):
        on = [n for n, m in self.c['motors'].items() if m.get('enabled') is not False]
        self.assertEqual(sorted(on), sorted([self.a['motor_left'], self.a['motor_right']]))
        for n in on:
            self.assertLessEqual(self.c['motors'][n]['torque_limit'], at.TORQUE)

    def test_slow_ramped_flat_start_bench_safety(self):
        for k in ('pitch', 'roll'):
            self.assertEqual(self.a[k]['default'], 0.0)
            self.assertLessEqual(self.a[k]['max_rate'], at.RATE)
            self.assertLessEqual(self.a[k]['max_tracking_error'], at.LAG)
        s = self.c['safety']
        self.assertEqual(s['policy_targets'], 'limited')
        self.assertEqual(s['on_action_timeout'], 'damp')
        self.assertFalse(s['auto_revive'])
        self.assertFalse(self.c['robot']['full_strength'])

    def test_the_measured_matrix_and_margin_are_kept(self):
        self.assertEqual(self.a['linear']['right_roll'], 2.57)   # the real config's ankle_linear_r
        self.assertEqual(self.c['measured_ranges_deg']['ankle_margin'], 10.0)

    def test_moves_stay_small(self):
        self.assertLessEqual(at.MAX_DEG, 8.0)

    def test_answers(self):
        self.assertTrue(at.answer_yes(' Y '))
        self.assertFalse(at.answer_yes('no'))
        self.assertIsNone(at.answer_yes('maybe'))


class Motion(unittest.TestCase):
    """sweep / demo helpers and the ankle limits shared with move.py (= the node's)."""
    def setUp(self):
        import math
        import yaml
        import move as mv
        self.math, self.mv = math, mv
        with open(MAIN) as f:
            self.c = yaml.safe_load(f)
        self.lim = mv.ankle_limits(self.c, 'right_ankle')

    def test_limits_match_the_node(self):
        d = self.math.degrees
        # node start-up log 2026-12-05: pitch [-22.4, 25.0], roll [-20.0, 20.0]
        self.assertAlmostEqual(d(self.lim['pitch'][0]), -22.4, delta=0.1)
        self.assertAlmostEqual(d(self.lim['pitch'][1]), 25.0, delta=0.1)
        self.assertAlmostEqual(d(self.lim['roll'][1]), 20.0, delta=0.1)
        # per motor: left -62.4 .. 67.1, right -53.2 .. 60.6
        self.assertAlmostEqual(d(self.lim['mlo'][0]), -62.4, delta=0.1)
        self.assertAlmostEqual(d(self.lim['mhi'][1]), 60.6, delta=0.1)

    def test_edge_is_inside_and_on_the_limit(self):
        m = self.math
        for i in range(36):
            th = 2 * m.pi * i / 36
            r = at.edge_radius(self.lim, th)
            self.assertTrue(at.fits(self.lim, r * m.cos(th), r * m.sin(th)))
            self.assertFalse(at.fits(self.lim, (r + 0.01) * m.cos(th), (r + 0.01) * m.sin(th)))
        # the diagonals are shorter than the axes (coupled)
        self.assertLess(at.edge_radius(self.lim, m.pi / 4), at.edge_radius(self.lim, 0))

    def test_friction_from_up_and_down(self):
        s = [dict(tgt_v_pitch=v, eff_pitch=0.3 + (1.2 if v > 0 else -1.2)) for v in [0.2] * 30 + [-0.2] * 30]
        fr, off = at.friction(s, 'pitch', 0.1)
        self.assertAlmostEqual(fr, 1.2)
        self.assertAlmostEqual(off, 0.3)
        self.assertIsNone(at.friction(s[:5], 'pitch', 0.1))

    def test_binding_needs_a_real_spike(self):
        s = [dict(eff_roll=0.5 + 0.01 * (i % 7)) for i in range(200)]
        self.assertEqual(at.hot_spots(s, 'eff_roll', 5.0), [])
        s[50]['eff_roll'] = 9.0
        self.assertEqual(len(at.hot_spots(s, 'eff_roll', 5.0)), 1)

    def test_move_make_config_ankle_flag(self):
        import tempfile
        old = self.mv.STATE
        self.mv.STATE = tempfile.mkdtemp()
        try:
            _, c0 = self.mv.make_config('weak')
            _, c1 = self.mv.make_config('weak', ankle=True)
        finally:
            self.mv.STATE = old
        on0 = [n for n, m in c0['motors'].items() if m.get('enabled') is not False and m['role'] == 'ankle']
        on1 = [n for n, m in c1['motors'].items() if m.get('enabled') is not False and m['role'] == 'ankle']
        self.assertEqual(on0, [])                       # default: unchanged, ankle off
        self.assertEqual(sorted(on1), ['right_ankle_motor_left', 'right_ankle_motor_right'])
        for n in on1:
            self.assertLessEqual(c1['motors'][n]['torque_limit'], 3.0)
        self.assertLessEqual(c1['ankles']['right_ankle']['pitch']['max_rate'], self.mv.LEVELS['weak']['rate'])
        self.assertFalse(c1['motors']['left_ankle_motor_left'].get('enabled', True))


if __name__ == '__main__':
    unittest.main()
