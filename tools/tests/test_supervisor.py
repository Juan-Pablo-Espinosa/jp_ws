#!/usr/bin/env python3
"""Tests for the supervisor's logic (src/nova_control/scripts/nova_supervisor). No ROS."""
import importlib.machinery
import importlib.util
import os
import re
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
_path = os.path.join(WS, 'src', 'nova_control', 'scripts', 'nova_supervisor')
_loader = importlib.machinery.SourceFileLoader('nova_supervisor', _path)
_spec = importlib.util.spec_from_loader('nova_supervisor', _loader)
sv = importlib.util.module_from_spec(_spec)
_loader.exec_module(sv)

CFG = dict(require_health=True, health_timeout_s=2.0, health_error_s=1.0, startup_grace_s=3.0)
HB = [('/operator/ok', 0.3), ('/jetson/heartbeat', 0.5)]


def fresh(now):
    return {'/operator/ok': now - 0.1, '/jetson/heartbeat': now - 0.1}


class Heartbeats(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(sv.parse_heartbeats(['/a/b:0.5', '', '/c:2']), [('/a/b', 0.5), ('/c', 2.0)])
        for bad in ('/a', 'a:0.5', '/a:0', '/a:x'):
            with self.assertRaises(ValueError):
                sv.parse_heartbeats([bad])


class Problems(unittest.TestCase):
    def test_all_good(self):
        now = 100.0
        self.assertEqual(sv.problems(now, 0, (now - 0.2, sv.OK, 'all healthy', None), fresh(now), HB, CFG), [])

    def test_startup_grace_then_missing_inputs_block(self):
        hb = {'/operator/ok': None, '/jetson/heartbeat': None}
        self.assertEqual(sv.problems(1.0, 0, None, hb, HB, CFG), [])        # grace
        r = sv.problems(10.0, 0, None, hb, HB, CFG)
        self.assertEqual(len(r), 3)
        self.assertIn('nova_health', r[0])
        self.assertIn('never received', r[1])

    def test_health_error_must_last(self):
        now = 100.0
        young = (now - 0.1, sv.ERROR, 'Pi UNDER-VOLTAGE now', now - 0.5)
        old = (now - 0.1, sv.ERROR, 'Pi UNDER-VOLTAGE now', now - 1.5)
        self.assertEqual(sv.problems(now, 0, young, fresh(now), HB, CFG), [])
        r = sv.problems(now, 0, old, fresh(now), HB, CFG)
        self.assertEqual(r, ['health ERROR: Pi UNDER-VOLTAGE now'])
        warn = (now - 0.1, sv.WARN, 'warm', None)
        self.assertEqual(sv.problems(now, 0, warn, fresh(now), HB, CFG), [])

    def test_silent_health_and_heartbeat(self):
        now = 100.0
        r = sv.problems(now, 0, (now - 3.0, sv.OK, 'ok', None), fresh(now), HB, CFG)
        self.assertIn('silent', r[0])
        hb = fresh(now)
        hb['/operator/ok'] = now - 0.4
        r = sv.problems(now, 0, (now - 0.1, sv.OK, 'ok', None), hb, HB, CFG)
        self.assertEqual(len(r), 1)
        self.assertIn('/operator/ok silent', r[0])

    def test_health_optional(self):
        cfg = dict(CFG, require_health=False)
        self.assertEqual(sv.problems(100.0, 0, None, fresh(100.0), HB, cfg), [])


class Damp(unittest.TestCase):
    def test_only_stiff_instances_and_resend(self):
        modes = {'/nova': 'ACTIVE', '/nova/upper': 'DISABLED'}
        self.assertEqual(sv.should_damp(10.0, modes, [], {}), [])
        self.assertEqual(sv.should_damp(10.0, modes, ['x'], {}), ['/nova'])
        self.assertEqual(sv.should_damp(10.2, modes, ['x'], {'/nova': 10.0}), [])
        self.assertEqual(sv.should_damp(11.1, modes, ['x'], {'/nova': 10.0}), ['/nova'])
        for m in ('SOFT_START', 'STANDBY'):
            self.assertEqual(sv.should_damp(10.0, {'/nova': m}, ['x'], {}), ['/nova'])
        for m in ('DAMP', 'DISABLED', 'ENABLING', None):
            self.assertEqual(sv.should_damp(10.0, {'/nova': m}, ['x'], {}), [])

    def test_can_only_ever_call_damp(self):
        with open(_path) as f:
            src = f.read()
        services = set(re.findall(r"'control/(\w+)'", src))
        self.assertEqual(services, {'damp'})
        self.assertEqual(src.count('create_client('), 1)
        self.assertNotIn('create_publisher(Actions', src)


if __name__ == '__main__':
    unittest.main()
