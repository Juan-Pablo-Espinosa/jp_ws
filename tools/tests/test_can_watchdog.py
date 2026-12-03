#!/usr/bin/env python3
"""Tests for the root CAN watchdog service (src/nova_control/systemd/nova_can_watchdog.py).

No root, no CAN: `ip` is replaced by a fake script that logs its arguments and can fail or hang.
"""
import importlib.machinery
import os
import stat
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(os.path.dirname(HERE))
wd_mod = importlib.machinery.SourceFileLoader(
    'nova_can_watchdog', os.path.join(WS, 'src', 'nova_control', 'systemd', 'nova_can_watchdog.py')).load_module()


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class CanWatchdogService(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='nova_canwd_')
        self.log = os.path.join(self.tmp, 'ip.log')
        self.clock = FakeClock()
        wd_mod.CMD_TIMEOUT_S = 0.5

    def fake_ip(self, behaviour='ok'):
        """behaviour: ok | fail_up | hang_down"""
        p = os.path.join(self.tmp, 'ip')
        with open(p, 'w') as f:
            f.write('#!/bin/sh\necho "$@" >> %s\n' % self.log)
            if behaviour == 'fail_up':
                f.write('[ "$4" = up ] && { echo "RTNETLINK answers: Device busy" >&2; exit 2; }\n')
            if behaviour == 'hang_down':
                f.write('[ "$4" = down ] && exec sleep 30\n')
            f.write('exit 0\n')
        os.chmod(p, os.stat(p).st_mode | stat.S_IEXEC)
        return p

    def request(self, iface):
        open(os.path.join(self.tmp, 'request-' + iface), 'w').write('reset\n')

    def status(self, iface):
        return open(os.path.join(self.tmp, 'status-' + iface)).read()

    def calls(self):
        return open(self.log).read().splitlines() if os.path.exists(self.log) else []

    def test_nothing_requested_nothing_done(self):
        w = wd_mod.Watchdog(self.tmp, ['can0'], ip=self.fake_ip(), clock=self.clock)
        self.assertEqual(w.poll_once(), [])
        self.assertEqual(self.calls(), [])

    def test_reset_uses_the_same_steps_as_nova_can_service(self):
        w = wd_mod.Watchdog(self.tmp, ['can0', 'can1'], ip=self.fake_ip(), clock=self.clock)
        self.request('can0')
        done = w.poll_once()
        self.assertEqual([d[:2] for d in done], [('can0', True)])
        self.assertEqual(self.calls(), ['link set can0 down',
                                        'link set can0 type can bitrate 1000000 restart-ms 100',
                                        'link set can0 txqueuelen 64',
                                        'link set can0 up'])
        self.assertIn('reset ok (#1)', self.status('can0'))
        self.assertFalse(os.path.exists(os.path.join(self.tmp, 'request-can0')))  # consumed

    def test_only_listed_interfaces_are_touched(self):
        w = wd_mod.Watchdog(self.tmp, ['can0'], ip=self.fake_ip(), clock=self.clock)
        self.request('can1')
        self.assertEqual(w.poll_once(), [])
        self.assertEqual(self.calls(), [])

    def test_rate_limited(self):
        w = wd_mod.Watchdog(self.tmp, ['can0'], ip=self.fake_ip(), clock=self.clock)
        self.request('can0')
        w.poll_once()
        self.clock.t += 3
        self.request('can0')
        self.assertEqual(w.poll_once(), [])  # too soon
        self.clock.t += wd_mod.MIN_INTERVAL_S
        self.request('can0')
        self.assertEqual(len(w.poll_once()), 1)
        self.assertIn('(#2)', self.status('can0'))

    def test_failure_is_reported(self):
        w = wd_mod.Watchdog(self.tmp, ['can0'], ip=self.fake_ip('fail_up'), clock=self.clock)
        self.request('can0')
        (iface, ok, status), = w.poll_once()
        self.assertFalse(ok)
        self.assertIn('Device busy', status)

    def test_hung_driver_says_reboot_and_is_left_alone(self):
        w = wd_mod.Watchdog(self.tmp, ['can0'], ip=self.fake_ip('hang_down'), clock=self.clock)
        self.request('can0')
        (iface, ok, status), = w.poll_once()
        self.assertFalse(ok)
        self.assertTrue(status.startswith('REBOOT NEEDED'), status)
        self.assertIn('REBOOT NEEDED', self.status('can0'))
        self.clock.t += 100
        self.request('can0')
        self.assertEqual(w.poll_once(), [])  # never piles up stuck `ip` processes

    def test_refuses_non_can_interfaces(self):
        with self.assertRaises(SystemExit):
            wd_mod.main(['eth0', '--dir', self.tmp])


if __name__ == '__main__':
    unittest.main()
