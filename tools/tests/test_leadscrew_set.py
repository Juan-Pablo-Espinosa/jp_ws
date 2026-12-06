#!/usr/bin/env python3
"""Tests for tools/leadscrew_set.py: typing a leadscrew's position by hand."""
import math
import os
import subprocess
import sys
import tempfile
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
sys.path.insert(0, TOOLS)
import leadscrew_set as ls  # noqa: E402

MAIN = os.path.join(os.path.dirname(TOOLS), 'src', 'nova_control', 'config', 'nova_robot.yaml')
P = 'right_upperleg_prismatic'


def cfg():
    with open(MAIN) as f:
        return yaml.safe_load(f)


def state(homed=False, still=False):
    return {'prismatic': {P: {'theta_abs': 3.0, 'zero_theta': -0.5, 'homed': homed, 'still': still}}}


class SetPosition(unittest.TestCase):
    def mm_of(self, c, st):
        m = c['motors'][P]
        sign = 1.0 if m['positive_direction'] == c['robot']['motor_native_positive'] else -1.0
        return sign * (st['theta_abs'] - st['zero_theta']) / (2 * math.pi) * m['prismatic']['lead_mm']

    def test_sets_the_angle_for_that_mm_and_flags_it_manual(self):
        c = cfg()
        s, msg = ls.set_position(state(), c, P, 42.0)
        st = s['prismatic'][P]
        self.assertAlmostEqual(self.mm_of(c, st), 42.0)
        self.assertTrue(st['homed'] and st['still'] and st['manual'])
        self.assertEqual(st['zero_theta'], -0.5)          # the zero is never touched
        self.assertIn('UNHOMED', msg)

    def test_refuses_outside_the_travel_and_never_past_85(self):
        for mm in (86.0, 120.0, -10.0):
            with self.assertRaises(ValueError):
                ls.set_position(state(), cfg(), P, mm)

    def test_refuses_a_screw_that_was_never_zeroed_or_not_a_screw(self):
        with self.assertRaises(ValueError):
            ls.set_position({'prismatic': {}}, cfg(), P, 10.0)
        with self.assertRaises(ValueError):
            ls.set_position(state(), cfg(), 'right_knee_pitch', 10.0)

    def test_command_line_writes_the_file_with_a_backup(self):
        d = tempfile.mkdtemp()
        path = os.path.join(d, 'prismatic_state.yaml')
        with open(path, 'w') as f:
            yaml.safe_dump(state(), f)
        r = subprocess.run([sys.executable, os.path.join(TOOLS, 'leadscrew_set.py'), P, '20',
                            '--state', path, '--config', MAIN], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(os.path.exists(path + '.before_set'))
        with open(path) as f:
            st = yaml.safe_load(f)['prismatic'][P]
        self.assertTrue(st['manual'])
        self.assertAlmostEqual(self.mm_of(cfg(), st), 20.0)


if __name__ == '__main__':
    unittest.main()
