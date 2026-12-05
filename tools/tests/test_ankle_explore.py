#!/usr/bin/env python3
"""Tests for tools/ankle_explore.py's analysis, with a synthetic ankle of KNOWN geometry."""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import ankle_explore as ax  # noqa: E402

A_TRUE = [[2.16, 2.13], [2.16, -2.13]]          # the config's ankle_linear (m = A q)
LIN = dict(left_pitch=2.16, left_roll=2.13, right_pitch=2.16, right_roll=-2.13)
SIGNS = (1, -1)                                 # motor_left ccw, motor_right cw
FLAT = (1.5523, 4.7957)                         # today's calibration


def raw_from_foot(pitch, roll, A=A_TRUE, noise=0.0):
    ml = A[0][0] * pitch + A[0][1] * roll + random.gauss(0, noise)
    mr = A[1][0] * pitch + A[1][1] * roll + random.gauss(0, noise)
    return FLAT[0] + SIGNS[0] * ml, FLAT[1] + SIGNS[1] * mr


def session(A=A_TRUE, pitch_max=0.45, roll_max=0.25, noise=0.002):
    random.seed(1)
    s = []
    for i in range(200):                        # pitch only
        p = pitch_max * math.sin(i / 20)
        s.append(('pitch', *raw_from_foot(p, 0.0, A, noise)))
    for i in range(200):                        # roll only
        r = roll_max * math.sin(i / 20)
        s.append(('roll', *raw_from_foot(0.0, r, A, noise)))
    for i in range(400):                        # free: the edge of an ellipse
        a = i / 400 * 2 * math.pi
        s.append(('free', *raw_from_foot(pitch_max * math.cos(a), roll_max * math.sin(a), A, noise)))
    marks = []
    for p, r in ((10, 0), (-10, 0), (0, 8), (0, -8), (15, 5), (-12, -6), (5, -10)):
        ml, mr = raw_from_foot(math.radians(p), math.radians(r), A, noise)
        marks.append((ml, mr, p + random.gauss(0, 0.3), r + random.gauss(0, 0.3)))
    return s, marks


class Pure(unittest.TestCase):
    def test_principal_direction_of_a_line(self):
        pts = [(t, -t) for t in (-1, -0.5, 0, 0.5, 1)]
        a, b, spread = ax.principal_direction(pts)
        self.assertAlmostEqual(a, math.sqrt(0.5), places=6)
        self.assertAlmostEqual(b, -math.sqrt(0.5), places=6)
        self.assertLess(spread, 1e-6)
        self.assertIsNone(ax.principal_direction([(0, 0), (0, 0)]))

    def test_fit_recovers_the_matrix(self):
        random.seed(2)
        A = [[2.0, 1.5], [2.4, -1.8]]
        marks = []
        for _ in range(8):
            p, r = random.uniform(-0.3, 0.3), random.uniform(-0.2, 0.2)
            marks.append((A[0][0] * p + A[0][1] * r, A[1][0] * p + A[1][1] * r, p, r))
        fit, rms = ax.fit_linear(marks)
        for i in range(2):
            for j in range(2):
                self.assertAlmostEqual(fit[i][j], A[i][j], places=6)
        self.assertLess(rms, 1e-9)

    def test_fit_needs_pitch_and_roll(self):
        self.assertIsNone(ax.fit_linear([(0.1, 0.1, 0.05, 0.0), (0.2, 0.2, 0.1, 0.0)]))
        self.assertIsNone(ax.fit_linear([(0.1, 0.1, 0.05, 0.0)]))


class Analyse(unittest.TestCase):
    def test_known_ankle(self):
        s, marks = session()
        lines, res = ax.analyse(s, marks, FLAT, SIGNS, LIN)
        txt = '\n'.join(lines)
        self.assertEqual(txt.count('MATCHES'), 2, txt)
        for i in range(2):
            for j in range(2):
                self.assertAlmostEqual(res['A'][i][j], A_TRUE[i][j], delta=0.08)
        self.assertLess(res['rms_deg'], 1.0)
        e = res['extent']
        self.assertAlmostEqual(math.degrees(e['pitch'][1]), math.degrees(0.45), delta=1.0)
        self.assertAlmostEqual(math.degrees(e['roll'][0]), -math.degrees(0.25), delta=1.0)
        self.assertIn('%.4f' % FLAT[0], txt)

    def test_wrong_coupling_in_the_config_is_flagged(self):
        # pitch really moves the motors in OPPOSITE directions: the sweeps alone show it
        s, marks = session(A=[[2.16, 2.13], [-2.16, 2.13]])
        txt = '\n'.join(ax.analyse(s, marks, FLAT, SIGNS, LIN)[0])
        self.assertIn('DIFFERENT', txt)

    def test_reversed_roll_needs_the_foot_angles(self):
        # roll reversed on both motors: same sweep LINE (sweeps match), only the fit can tell
        s, marks = session(A=[[2.16, -2.13], [2.16, 2.13]])
        lines, res = ax.analyse(s, marks, FLAT, SIGNS, LIN)
        self.assertEqual(sorted(res['sign_differs']), ['left_roll', 'right_roll'])
        self.assertIn('SIGN DIFFERS', '\n'.join(lines))
        _, res = ax.analyse(*session()[:1], session()[1], FLAT, SIGNS, LIN)
        self.assertEqual(res['sign_differs'], [])

    def test_without_flat_or_angles(self):
        s, _ = session()
        lines, res = ax.analyse(s, [], None, SIGNS, LIN)
        self.assertIn('NO FLAT POSE', '\n'.join(lines))
        lines, res = ax.analyse(s, [(1.6, 4.7, None, None)], FLAT, SIGNS, LIN)
        txt = '\n'.join(lines)
        self.assertIn('PROVISIONAL', txt)
        self.assertNotIn('A', res)

    def test_tool_only_sends_stop_frames(self):
        with open(ax.__file__) as f:
            src = f.read()
        sends = [l for l in src.splitlines() if '.send(' in l]
        self.assertTrue(sends and all('rl.T_STOP' in l for l in sends), sends)


class CheckBusBuses(unittest.TestCase):
    def test_only_enabled_buses_are_probed(self):
        # 2026-12-04: probing the EMPTY can1 crashed the Pi's SPI driver. Default = enabled buses.
        import check_bus as cb
        cfg = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'src', 'nova_control', 'config')
        self.assertEqual(cb.enabled_buses(os.path.join(cfg, 'nova_robot.yaml')), ['can0'])


if __name__ == '__main__':
    unittest.main()
