#!/usr/bin/env python3
"""NOVA CAN check: which motors exist, on which bus, and how reliably they answer.

    python3 ~/jp_ws/tools/check_bus.py                  # full check (asks you to cycle motor power)
    python3 ~/jp_ws/tools/check_bus.py --skip-power     # scan only

Sends ONLY two kinds of query, enforced in Bus.send (no stop, enable, MIT, write, set-zero):
  type 0  "who are you?"      type 17 "read parameter mechPos"
Only the buses ENABLED in the config are checked (NOVA_CONFIG, default nova_robot.yaml). Add
--bus can1 to check another port on purpose. Do not probe a port with nothing plugged in: on
2026-12-04 a scan of the empty can1 went bus-off 7 times in a second and crashed the Pi 5's SPI
driver (both CAN chips share it), which froze every CAN program until a reboot.
"""
import argparse
import datetime
import errno
import os
import select
import socket
import struct
import sys
import time

HOST = 0xFD
T_GET_ID, T_READ = 0, 17
P_MECHPOS = 0x7019
HOST_TYPES = (1, 3, 4, 6, 7, 8, 17, 18, 22, 23, 24, 25)
FRAME = struct.Struct('=IB3x8s')
NAMES = {1: 'hip pitch', 2: 'hip roll', 3: 'hip yaw', 4: 'upper prismatic', 5: 'knee',
         6: 'lower prismatic', 7: 'ankle motor left', 8: 'ankle motor right'}
LEG = {'left': range(1, 9), 'right': range(9, 17)}
CONFIG = os.path.expanduser(os.environ.get('NOVA_CONFIG', '~/jp_ws/src/nova_control/config/nova_robot.yaml'))
OUT = os.path.join(os.path.expanduser(os.environ.get('NOVA_STATE', '~/jp_ws/state')), 'readings')


def name(i):
    return '%d (%s %s)' % (i, 'left' if i <= 8 else 'right', NAMES[(i - 1) % 8 + 1]) if 1 <= i <= 16 else str(i)


class Busy(Exception):
    pass


class Bus:
    def __init__(self, interface):
        self.interface = interface
        self.s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.s.bind((interface,))
        self.s.setblocking(False)
        self.unsent = 0

    def send(self, can_type, motor_id, data=bytes(8)):
        # THE safety gate: the only place in this file that transmits.
        if not ((can_type == T_GET_ID and data == bytes(8)) or
                (can_type == T_READ and data == struct.pack('<HHI', P_MECHPOS, 0, 0))):
            raise RuntimeError('refused to send CAN type %d: this tool only asks' % can_type)
        try:
            self.s.send(FRAME.pack((can_type << 24 | HOST << 8 | motor_id) | socket.CAN_EFF_FLAG, 8, data))
            return True
        except OSError as e:
            if e.errno not in (errno.ENOBUFS, errno.EAGAIN, errno.ENETDOWN):
                raise
            self.unsent += 1
            return False

    def receive(self, seconds):
        """List of (type, sender id, can id, data) seen during `seconds`."""
        out, end = [], time.monotonic() + seconds
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return out
            if not select.select([self.s], [], [], left)[0]:
                return out
            try:
                raw, _, flags, _ = self.s.recvmsg(FRAME.size)
            except BlockingIOError:
                continue
            except OSError as e:
                if e.errno == errno.ENETDOWN:
                    return out
                raise
            can_id, _, data = FRAME.unpack(raw)
            if can_id & socket.CAN_ERR_FLAG or not can_id & socket.CAN_EFF_FLAG:
                continue
            can_id &= socket.CAN_EFF_MASK
            t = can_id >> 24 & 0x1F
            if flags & socket.MSG_DONTROUTE or (t in HOST_TYPES and can_id & 0xFF not in (HOST, 0xFE)):
                raise Busy('%s: another program is sending (CAN type %d, motor %d)'
                           % (self.interface, t, can_id & 0xFF))
            out.append((t, can_id >> 8 & 0xFF, can_id, data))


def counters(interface):
    r = {}
    for k in ('rx_packets', 'tx_packets', 'tx_dropped'):
        try:
            with open('/sys/class/net/%s/statistics/%s' % (interface, k)) as f:
                r[k] = int(f.read())
        except OSError:
            r[k] = 0
    return r


LOG = []


def say(text=''):
    print(text, flush=True)
    LOG.append(text)


def power_cycle(buses):
    input('\n1) SUPPORT THE LEG. Press the e-stop (motor power OFF), wait 5 s, then press Enter here...')
    for b in buses:
        b.receive(0.3)  # throw away anything old
    print('   Now RELEASE the e-stop / turn motor power back on. Listening for 15 s...', flush=True)
    heard = {}
    end = time.monotonic() + 15
    while time.monotonic() < end:
        for b in buses:
            for t, i, can_id, data in b.receive(0.05):
                if (b.interface, i) not in heard:
                    say('   heard %s on %s: frame %08X %s' % (name(i), b.interface, can_id, data.hex(' ')))
                heard.setdefault((b.interface, i), 0)
                heard[b.interface, i] += 1
    if not heard:
        say('   no motor announced itself at power-up (this says nothing by itself, go on)')
    return heard


def scan(b):
    found = {}
    for _ in range(3):
        for i in range(1, 128):
            b.send(T_GET_ID, i)
            for t, sender, can_id, data in b.receive(0.004):
                if t == T_GET_ID:
                    found[sender] = data.hex()
        for t, sender, can_id, data in b.receive(0.1):
            if t == T_GET_ID:
                found[sender] = data.hex()
    return found


def reliability(b, ids, n=100):
    good = dict.fromkeys(ids, 0)
    pos = {}
    for _ in range(n):
        for i in ids:
            b.send(T_READ, i, struct.pack('<HHI', P_MECHPOS, 0, 0))
            for t, sender, can_id, data in b.receive(0.005):
                if t == T_READ and sender in good:
                    good[sender] += 1
                    pos[sender] = struct.unpack('<HHf', data)[2]
    return good, pos


def enabled_buses(path):
    """Interfaces of the buses with `enabled: true` in the config (never an unplugged one)."""
    import yaml
    with open(path) as f:
        cfg = yaml.safe_load(f)
    out = [b['interface'] for b in cfg.get('buses', {}).values() if b.get('enabled', True)]
    if not out:
        sys.exit('no enabled bus in %s (use --bus can0)' % path)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--skip-power', action='store_true')
    ap.add_argument('--bus', action='append', help='only this interface (repeatable)')
    ap.add_argument('--expect', choices=['right', 'left', 'both'], default='right')
    a = ap.parse_args()
    expect = sorted(set(LEG['left']) | set(LEG['right'])) if a.expect == 'both' else list(LEG[a.expect])
    buses = []
    for i in a.bus or enabled_buses(CONFIG):
        try:
            buses.append(Bus(i))
        except OSError as e:
            say('%s: cannot open (%s)' % (i, e))
    if not buses:
        sys.exit('no CAN interface')
    for b in buses:
        b.receive(0.5)  # Busy if somebody else is transmitting
    say('bus is quiet, nobody else is sending')

    heard = {} if a.skip_power else power_cycle(buses)
    say('\n2) asking every id 1..127 "who are you?" ...')
    where = {}
    for b in buses:
        c0 = counters(b.interface)
        found = scan(b)
        c1 = counters(b.interface)
        say('   %s: found %s' % (b.interface, ', '.join(name(i) for i in sorted(found)) or 'no motor'))
        say('      kernel: sent %d, received %d (includes our own echo), dropped %d, not sent %d'
            % (c1['tx_packets'] - c0['tx_packets'], c1['rx_packets'] - c0['rx_packets'],
               c1['tx_dropped'] - c0['tx_dropped'], b.unsent))
        for i, uid in found.items():
            where[i] = b.interface
            if i not in expect:
                say('      unexpected id %d, chip %s' % (i, uid))
    say('\n3) reading the position of each expected motor 100 times...')
    total = {}
    for b in buses:
        if b.interface in where.values() or b is buses[0]:
            good, pos = reliability(b, expect)
            for i in expect:
                if good[i]:
                    say('   %-34s %s  %3d/100 answers  mechPos %+.4f rad' % (name(i), b.interface, good[i], pos[i]))
                    total[i] = max(total.get(i, 0), good[i])
    for i in expect:
        if i not in total:
            say('   %-34s no answer' % name(i))

    say('\nRESULT')
    missing = [i for i in expect if i not in total and i not in where]
    lost = [i for i in expect if i in where and i not in total]   # answered the scan, then went silent
    flaky = [i for i in expect if 0 < total.get(i, 0) < 98]
    others = [i for i in where if i not in expect]
    if not missing and not flaky and not lost:
        say('  every expected motor answers.')
    if lost:
        say('  STOPPED ANSWERING after the scan: ' + ', '.join(name(i) for i in lost))
        say('  -> the bus or the CAN driver may have failed during the test. Look at')
        say('     journalctl -k -b | tail -30   (bus-off? a kernel trace with spi?). If CAN programs hang,')
        say('     reboot the Pi.')
    if flaky:
        say('  UNRELIABLE (bad contact / termination): ' + ', '.join(name(i) for i in flaky))
    if missing:
        say('  SILENT: ' + ', '.join(name(i) for i in missing))
        announced = {i for _, i in heard}
        if others:
            say('  but these other ids answer: %s -> ids may have been changed' % others)
        elif announced & set(missing):
            say('  %s announced at power-up but do not answer -> they have power; suspect CAN wiring'
                % sorted(announced & set(missing)))
        elif announced & set(total):
            say('  the motors that work announced themselves at power-up and the silent ones did not')
            say('  -> the silent ones have no power, or no CAN connection. Not a software/id problem.')
        else:
            say('  no other id answered on any checked bus -> not an id change. Check power and CAN at the first')
            say('  silent motor.')
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, datetime.datetime.now().strftime('check_%Y%m%d-%H%M%S.txt'))
    with open(path, 'w') as f:
        f.write('\n'.join(LOG) + '\n')
    print('\nsaved in ' + path)


if __name__ == '__main__':
    try:
        main()
    except Busy as e:
        sys.exit('STOPPED: %s\nStop that program first.' % e)
    except KeyboardInterrupt:
        sys.exit('\nstopped')
