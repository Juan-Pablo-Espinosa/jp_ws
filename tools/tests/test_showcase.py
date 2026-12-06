#!/usr/bin/env python3
"""Tests for tools/showcase.py: the planned show stays inside the node's limits and speed caps
on every bench level, starts where the leg is, and never plans a leadscrew past GROW_MAX."""
import os
import sys
import tempfile
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import move as mv  # noqa: E402
import showcase as sc  # noqa: E402


def plan_for(level, **kw):
    old, mv.STATE = mv.STATE, tempfile.mkdtemp()
    try:
        path, _ = mv.make_config(level, leadscrews=True, ankle=True)
    finally:
        mv.STATE = old        # shared module: other tests read it
    limits = mv.joint_limits(path)
    with open(path) as f:
        cfg = yaml.safe_load(f)
    caps = sc.vel_caps(limits, cfg['safety']['joint_velocity_limit'],
                       cfg['safety']['policy_targets'] == 'passthrough')
    ank = mv.ankle_limits(cfg, 'right_ankle')
    start = kw.pop('start', None) or dict(mv.DEFAULTS)
    segs, info = sc.build_show(limits, mv.DEFAULTS, caps, ank, start, **kw)
    return segs, info, limits, caps, ank, cfg


class Show(unittest.TestCase):
    def test_every_level_passes_the_plan_check(self):
        for level in ('medium', 'strong', 'policy'):
            segs, info, limits, caps, ank, _ = plan_for(level)
            self.assertEqual(sc.check_show(segs, limits, caps, ank), [], level)
            self.assertLess(info['duration'], 600, level)

    def test_caps_respect_the_ramp_and_the_overspeed_fault(self):
        _, _, limits, caps, _, cfg = plan_for('policy')
        vfault = cfg['safety']['joint_velocity_limit']
        for n, (_, _, rate) in limits.items():
            if not n.endswith('_prismatic'):
                self.assertLessEqual(caps[n], sc.VEL_FAULT_PASS * vfault + 1e-9)   # no ramp at this level
        _, _, limits, caps, _, cfg = plan_for('strong')
        vfault = cfg['safety']['joint_velocity_limit']
        for n, (_, _, rate) in limits.items():
            if not n.endswith('_prismatic'):
                self.assertLessEqual(caps[n], 0.8 * rate + 1e-9)
                self.assertLessEqual(caps[n], 0.5 * vfault + 1e-9)

    def test_slower_levels_stretch_the_step(self):
        p = plan_for('policy')[1]['period']
        m = plan_for('medium')[1]['period']
        self.assertGreater(m, p)

    def test_grow_is_capped_below_the_hardware_max(self):
        segs, info, limits, caps, ank, _ = plan_for('policy', grow=200.0)
        self.assertLessEqual(info['grow'], sc.GROW_MAX)
        top = max(sg.fn(t).get('right_upperleg_prismatic', 0.0)
                  for sg in segs for t in [sg.dur * i / 50 for i in range(51)])
        self.assertLessEqual(top, sc.GROW_MAX)
        self.assertLessEqual(sc.GROW_MAX, 85.0)   # hardware cap: never above
        self.assertEqual(sc.check_show(segs, limits, caps, ank), [])

    def test_starts_from_the_current_pose_without_a_jump(self):
        start = dict(mv.DEFAULTS)
        start['right_hip_pitch'] = 0.5                  # leg somewhere else
        start['right_upperleg_prismatic'] = 20.0
        segs, _, limits, caps, ank, _ = plan_for('strong', start=start)
        first = segs[0].fn(0.0)
        self.assertAlmostEqual(first['right_hip_pitch'], 0.5)
        self.assertAlmostEqual(first['right_upperleg_prismatic'], 20.0)
        self.assertEqual(sc.check_show(segs, limits, caps, ank), [])

    def test_ends_at_the_default_pose(self):
        segs = plan_for('policy')[0]
        end = segs[-1].fn(segs[-1].dur)
        self.assertAlmostEqual(end['right_knee_pitch'], mv.DEFAULTS['right_knee_pitch'], places=6)
        self.assertAlmostEqual(end['right_lowerleg_prismatic'], 0.0, places=6)

    def test_parts_and_size(self):
        segs = plan_for('policy', parts=['walk'], size=0.5)[0]
        labels = {sg.label for sg in segs}
        self.assertEqual(labels, {'start pose', 'walk', 'home'})

    def test_tricks_is_the_old_name_of_poses(self):
        labels = {sg.label for sg in plan_for('policy', parts=['tricks'])[0]}
        self.assertIn('karate kick', labels)
        self.assertIn('leg circles', labels)

    def test_policy_level_walks_big_and_not_too_slow(self):
        segs, info, *_ = plan_for('policy', parts=['walk'])
        self.assertLess(info['period'], 2.0)
        hip = [sg.fn(t)['right_hip_pitch'] for sg in segs if sg.label == 'walk'
               for t in [sg.dur * i / 400 for i in range(401)]]
        self.assertGreater(max(hip) - min(hip), 1.0)     # > 57 deg of thigh swing

    def test_the_check_catches_a_bad_plan(self):
        segs, _, limits, caps, ank, _ = plan_for('policy', parts=['walk'])
        bad = [sc.Seg('bad', 1.0, lambda t: {'right_knee_pitch': 1.5})]   # knee bends the wrong way
        self.assertTrue(sc.check_show(segs + bad, limits, caps, ank))

    def test_gait_shape(self):
        # knee bends only in swing, hip goes back -> front -> back once per period
        self.assertEqual(sc.swing_bump(0.75), 0.0)
        self.assertAlmostEqual(sc.swing_bump(sc.SWING / 2), 1.0)
        self.assertAlmostEqual(sc.smooth(0.5), 0.5)
        self.assertEqual(sc.smooth(-1), 0.0)
        self.assertEqual(sc.smooth(2), 1.0)


if __name__ == '__main__':
    unittest.main()
