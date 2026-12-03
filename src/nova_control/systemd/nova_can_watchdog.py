#!/usr/bin/env python3
"""nova-can-watchdog: re-initialises a hung CAN interface when the control node asks for it.

Why a separate root service: resetting an interface (`ip link set canX down/up`) needs root, and
the control node must never run as root or call sudo. The node decides WHEN (it sees that nothing
goes out and reads the kernel's CAN state: Controller::watchBuses); this service only does HOW.

Protocol (files in the RuntimeDirectory, default /run/nova-can, group = the robot user):
  request-<iface>   written by the node; this service deletes it and resets <iface>
  status-<iface>    one line written here; the node shows it in its warnings

Safety: only the interfaces given on the command line can be reset; the request's content is
ignored. A reset makes the bus silent for ~0.1 s; the motors are already limp at that point
(their CAN timeout), and the controller faults to DAMP on lost feedback - leaving DAMP needs an
operator (invariant 3), so a reset never leads to motion by itself. If `ip link set down` hangs
(mcp251xfd dead, bench 2026-11-23) only a reboot helps: the status says so; we never reboot.

Keep the bring-up commands identical to nova-can.service.
"""
import argparse
import os
import subprocess
import sys
import time

MIN_INTERVAL_S = 10.0  # never reset the same interface more often than this
CMD_TIMEOUT_S = 5.0


def log(msg):
    print(msg, flush=True)  # journald


def run(ip, args):
    """Runs `ip args`. Returns (ok, why). Never waits forever: a process stuck in the dead
    driver (uninterruptible) is abandoned, not waited for."""
    try:
        p = subprocess.Popen([ip] + args, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    except OSError as e:
        return False, str(e)
    try:
        _, err = p.communicate(timeout=CMD_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        p.kill()  # may not die (D state): do not wait for it
        return False, 'HUNG'
    if p.returncode != 0:
        return False, (err or b'').decode(errors='replace').strip() or 'exit %d' % p.returncode
    return True, ''


def reset(ip, iface, bitrate):
    """The same steps as nova-can.service. Returns (ok, status line)."""
    ok, why = run(ip, ['link', 'set', iface, 'down'])
    if not ok:
        if why == 'HUNG':
            return False, "REBOOT NEEDED: 'ip link set %s down' hung (CAN driver dead)" % iface
        return False, 'reset failed: down: ' + why
    for args in (['link', 'set', iface, 'type', 'can', 'bitrate', str(bitrate), 'restart-ms', '100'],
                 ['link', 'set', iface, 'txqueuelen', '64'],
                 ['link', 'set', iface, 'up']):
        ok, why = run(ip, args)
        if not ok:
            if why == 'HUNG':
                return False, 'REBOOT NEEDED: %s hung (CAN driver dead)' % ' '.join(args)
            return False, 'reset failed: %s: %s' % (' '.join(args[3:]) or 'up', why)
    return True, 'reset ok'


def write_status(d, iface, line):
    path = os.path.join(d, 'status-' + iface)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(time.strftime('%H:%M:%S ') + line + '\n')
    os.chmod(tmp, 0o644)
    os.replace(tmp, path)  # the node never reads a half-written line


class Watchdog:
    def __init__(self, run_dir, ifaces, bitrate=1000000, ip='/usr/sbin/ip', clock=time.monotonic):
        self.dir, self.ifaces, self.bitrate, self.ip, self.clock = run_dir, list(ifaces), bitrate, ip, clock
        self.last = {}   # iface -> time of the last reset
        self.count = {}  # iface -> resets done
        self.dead = set()  # a hung `ip` -> leave it alone until reboot

    def poll_once(self):
        """Handles pending requests. Returns the list of (iface, ok, status) acted on."""
        done = []
        for iface in self.ifaces:
            req = os.path.join(self.dir, 'request-' + iface)
            if not os.path.exists(req):
                continue
            try:
                os.remove(req)
            except FileNotFoundError:
                continue
            if iface in self.dead:
                continue
            now = self.clock()
            if now - self.last.get(iface, -1e9) < MIN_INTERVAL_S:
                log('%s: reset requested again within %.0f s - ignored' % (iface, MIN_INTERVAL_S))
                continue
            self.last[iface] = now
            self.count[iface] = self.count.get(iface, 0) + 1
            ok, status = reset(self.ip, iface, self.bitrate)
            status = '%s (#%d)' % (status, self.count[iface])
            if status.startswith('REBOOT'):
                self.dead.add(iface)
            log('%s: %s' % (iface, status))
            write_status(self.dir, iface, status)
            done.append((iface, ok, status))
        return done


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('ifaces', nargs='+', help='interfaces that may be reset (e.g. can0 can1)')
    ap.add_argument('--dir', default=os.environ.get('RUNTIME_DIRECTORY', '/run/nova-can'))
    ap.add_argument('--bitrate', type=int, default=1000000)
    ap.add_argument('--ip', default='/usr/sbin/ip')
    a = ap.parse_args(argv)
    for i in a.ifaces:
        if not i.startswith('can') or not i[3:].isdigit():
            ap.error('refusing to manage %r (only canN)' % i)
    os.makedirs(a.dir, exist_ok=True)
    wd = Watchdog(a.dir, a.ifaces, a.bitrate, a.ip)
    log('nova-can-watchdog: watching %s in %s' % (' '.join(a.ifaces), a.dir))
    while True:
        wd.poll_once()
        time.sleep(0.2)


if __name__ == '__main__':
    sys.exit(main())
