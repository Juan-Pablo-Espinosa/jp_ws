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


if __name__ == '__main__':
    unittest.main()
