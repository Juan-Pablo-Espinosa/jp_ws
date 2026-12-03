#!/usr/bin/env python3
"""Tests for the health monitor's logic (src/nova_control/scripts/nova_health). No ROS."""
import importlib.machinery
import importlib.util
import os
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
_path = os.path.join(WS, 'src', 'nova_control', 'scripts', 'nova_health')
_loader = importlib.machinery.SourceFileLoader('nova_health', _path)
_spec = importlib.util.spec_from_loader('nova_health', _loader)
h = importlib.util.module_from_spec(_spec)
_loader.exec_module(h)


def motor(name='m', online=True, enabled=True, faults=0, temp=35.0, age=5.0):
    return dict(name=name, online=online, enabled=enabled, fault_flags=faults, temperature=temp,
                feedback_age_ms=age)


class Instance(unittest.TestCase):
    def test_healthy(self):
        p = h.check_instance('/nova', 10.0, 9.99, 200.0, dict(mode='ACTIVE', motors=[motor()]),
                             {'realtime': 'yes', 'max_wakeup_late_us': '120'})
        self.assertEqual(p, [])

    def test_never_seen_and_silent_are_errors(self):
        self.assertEqual(h.check_instance('/nova', 10.0, None, 0, None, None)[0][0], h.ERROR)
        p = h.check_instance('/nova', 10.0, 9.0, 0, None, None)
        self.assertEqual(p[0][0], h.ERROR)
        self.assertIn('silent', p[0][1])

    def test_motor_problems(self):
        obs = dict(mode='DAMP', last_event='FAULT: x',
                   motors=[motor('a', online=False), motor('b', faults=4), motor('c', temp=72),
                           motor('d', temp=81), motor('e', age=50), motor('off', online=False, enabled=False)])
        p = h.check_instance('/nova', 10.0, 9.99, 200.0, obs, None)
        txt = ' | '.join(m for _, m in p)
        self.assertIn('DAMP', txt)
        self.assertIn('motor a lost', txt)
        self.assertIn('fault flags 0x04', txt)
        self.assertIn('motor c 72 C (warn', txt)
        self.assertIn('motor d 81 C (fault', txt)
        self.assertIn('feedback 50 ms', txt)
        self.assertNotIn('off', txt.replace('DAMP', ''))
        self.assertEqual(h.summarize(p)[0], h.ERROR)

    def test_slow_loop_and_not_realtime_warn(self):
        p = h.check_instance('/nova', 10.0, 9.99, 120.0, None,
                             {'realtime': 'NO', 'max_wakeup_late_us': '2500', 'bus_problems': []})
        self.assertEqual([lv for lv, _ in p], [h.WARN, h.WARN, h.WARN])

    def test_bus_errors_from_the_node(self):
        b = h.bus_problems_from_status('/nova/bus/right_leg', 2, 'TX STUCK 3 s')
        self.assertEqual(b, ['right_leg: TX STUCK 3 s'])
        self.assertEqual(h.bus_problems_from_status('/nova/bus/right_leg', 0, 'ok'), [])
        p = h.check_instance('/nova', 10.0, 9.99, 200.0, None, {'bus_problems': b})
        self.assertEqual(p[0][0], h.ERROR)


class Sensors(unittest.TestCase):
    def test_sensor_states(self):
        self.assertEqual(h.check_sensors('/nova', 10.0, 9.99, 200.0, True), [])
        self.assertEqual(h.check_sensors('/nova', 10.0, 9.5, 200.0, True)[0][0], h.ERROR)
        self.assertEqual(h.check_sensors('/nova', 10.0, 9.99, 200.0, False)[0][0], h.ERROR)
        self.assertEqual(h.check_sensors('/nova', 10.0, None, 0, False)[0][0], h.ERROR)


class System(unittest.TestCase):
    def test_undervoltage(self):
        # the robot's Pi logged 111 under-voltage events between 2026-12-01 and 12-02
        p = h.check_system(60.0, True, 1, 40.0, 0.5, 4, {})
        self.assertEqual(p[0][0], h.ERROR)
        p = h.check_system(60.0, False, 3, 40.0, 0.5, 4, {})
        self.assertEqual(p[0][0], h.WARN)
        self.assertIn('3 under-voltage', p[0][1])
        self.assertEqual(h.check_system(60.0, None, 0, 40.0, 0.5, 4, {}), [])

    def test_temperature_disk_load_can(self):
        self.assertEqual(h.check_system(78.0, False, 0, 40.0, 0.5, 4, {})[0][0], h.WARN)
        self.assertEqual(h.check_system(83.0, False, 0, 40.0, 0.5, 4, {})[0][0], h.ERROR)
        self.assertEqual(h.check_system(50.0, False, 0, 1.0, 0.5, 4, {})[0][0], h.WARN)
        self.assertEqual(h.check_system(50.0, False, 0, 40.0, 3.9, 4, {})[0][0], h.WARN)
        p = h.check_system(50.0, False, 0, 40.0, 0.5, 4, {'can0': "22:00:00 REBOOT NEEDED: ... (#1)"})
        self.assertEqual(p[0][0], h.ERROR)
        self.assertEqual(h.check_system(50.0, False, 0, 40.0, 0.5, 4, {'can0': '22:00 reset ok (#1)'}), [])

    def test_reader_never_uses_the_deprecated_file(self):
        with open(h.__loader__.path) as f:
            src = f.read()
        self.assertNotIn('get_throttled\')', src)
        self.assertIn('rpi_volt', src)


class Summary(unittest.TestCase):
    def test_worst_first(self):
        lv, msg = h.summarize([(h.WARN, 'w'), (h.ERROR, 'e')])
        self.assertEqual(lv, h.ERROR)
        self.assertTrue(msg.startswith('e'))
        self.assertEqual(h.summarize([]), (h.OK, 'all healthy'))


if __name__ == '__main__':
    unittest.main()
