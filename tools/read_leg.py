#!/usr/bin/env python3
"""NOVA leg reader: shows motor positions and states. NEVER enables or moves a motor.

    python3 ~/jp_ws/tools/read_leg.py                 # legs enabled in nova_robot.yaml
    python3 ~/jp_ws/tools/read_leg.py --leg right     # right | left | both
    python3 ~/jp_ws/tools/read_leg.py --once          # print one table and exit
    python3 ~/jp_ws/tools/read_leg.py --pure-read     # parameter reads only (no mode/fault/temp)

Keys:   m = write a note (type what you just did, Enter)    z = zero the change/min/max columns
        q = quit and save (Ctrl+C works too)

What goes on the CAN bus, and nothing else (enforced in Bus.send):
  type 4  "stop", all-zero data : motor stays off / goes limp, answers with position + state
  type 17 "read parameter"      : changes nothing (mechPos, bus voltage)
No enable, no MIT, no set-zero, no parameter write, no save, no fault clear.

Refuses to start (and quits) if another program is transmitting on the bus.
Everything is recorded in ~/jp_ws/state/readings/<date-time>/.
"""
import argparse
import csv
import datetime
import errno
import math
import os
import select
import shutil
import signal
import socket
import struct
import sys
import time

import yaml

CONFIG = os.path.expanduser(os.environ.get('NOVA_CONFIG', '~/jp_ws/src/nova_control/config/nova_robot.yaml'))
OUT_ROOT = os.path.join(os.path.expanduser(os.environ.get('NOVA_STATE', '~/jp_ws/state')), 'readings')

HOST = 0xFD
T_FEEDBACK, T_STOP, T_READ, T_FAULT = 2, 4, 17, 21
HOST_TYPES = (1, 3, 4, 6, 7, 8, 17, 18, 22, 23, 24, 25)  # frames a host sends to a motor
P_MECHPOS, P_VBUS = 0x7019, 0x701C
P_MAX = 12.57                                   # all NOVA models: +-12.57 rad in feedback
SPECS = {'RS00': (33, 14), 'RS02': (44, 17), 'RS03': (20, 60), 'RS04': (15, 120), 'RS06': (50, 36)}
FAULTS = ('undervoltage', 'overcurrent', 'overtemp', 'encoder', 'stall/hall', 'uncalibrated')
MODES = {0: 'off', 1: 'CALIB', 2: 'RUN!', 3: '?'}
OFFLINE_S = 0.5
FRAME = struct.Struct('=IB3x8s')


class Busy(Exception):
    pass


class Bus:
    def __init__(self, interface):
        self.interface = interface
        self.s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.s.setsockopt(socket.SOL_CAN_RAW, 2, 0x40)  # CAN_RAW_ERR_FILTER: report bus-off
        self.s.bind((interface,))
        self.s.setblocking(False)
        self.tx_blocked = False
        self.bus_off = False

    def send(self, can_type, motor_id, data=bytes(8)):
        # THE safety gate: the only place in this file that transmits.
        if not (can_type == T_STOP and data == bytes(8)) and can_type != T_READ:
            raise RuntimeError('refused to send CAN type %d: this tool only reads' % can_type)
        if not 1 <= motor_id <= 127:
            raise RuntimeError('bad motor id %r' % motor_id)
        can_id = (can_type << 24) | (HOST << 8) | motor_id
        try:
            self.s.send(FRAME.pack(can_id | socket.CAN_EFF_FLAG, 8, data))
            self.tx_blocked = False
        except OSError as e:
            if e.errno not in (errno.ENOBUFS, errno.EAGAIN, errno.ENETDOWN):
                raise
            self.tx_blocked = True

    def read_param(self, motor_id, index):
        self.send(T_READ, motor_id, struct.pack('<HHI', index, 0, 0))

    def receive(self):
        """Yields (type, id, data) of motor frames. Raises Busy on another program's traffic."""
        while True:
            try:
                raw, _, flags, _ = self.s.recvmsg(FRAME.size)
            except BlockingIOError:
                return
            except OSError as e:
                if e.errno == errno.ENETDOWN:
                    return
                raise
            can_id, dlc, data = FRAME.unpack(raw)
            if can_id & socket.CAN_ERR_FLAG:
                self.bus_off = True
                continue
            if not can_id & socket.CAN_EFF_FLAG:
                continue
            can_id &= socket.CAN_EFF_MASK
            t = (can_id >> 24) & 0x1F
            # MSG_DONTROUTE = the frame was sent by another program on this computer
            if flags & socket.MSG_DONTROUTE or (t in HOST_TYPES and can_id & 0xFF not in (HOST, 0xFE)):
                raise Busy('%s: another program is sending to the motors (CAN type %d, motor %d)'
                           % (self.interface, t, can_id & 0xFF))
            if dlc == 8:
                self.bus_off = False
                yield t, can_id, data


class Motor:
    def __init__(self, name, m, bus):
        self.name, self.bus = name, bus
        self.id, self.model, self.role = m['id'], m['model'], m['role']
        self.v_max, self.t_max = SPECS[self.model]
        self.lead_mm = m['prismatic']['lead_mm'] if self.role == 'prismatic' else None
        self.sign = -1 if m['positive_direction'] == 'cw' else 1
        self.last_seen = None
        self.pos = self.raw = None        # pos = raw with the +-4pi wrap removed
        self.turn = 0.0
        self.vel = self.torque = self.temp = self.vbus = self.mech = float('nan')
        self.mode = None
        self.faults = 0
        self.ref = self.lo = self.hi = self.mark = None
        self.moving_until = 0.0
        self.recent = (0.0, None)
        self.vbus_seen = False

    def online(self, now):
        return self.last_seen is not None and now - self.last_seen < OFFLINE_S

    def update_pos(self, raw, now, events):
        if not self.online(now):
            if self.raw is not None:
                d = math.degrees(raw - self.raw)
                events.append('%s back online: %+.4f rad before, %+.4f now (%+.1f deg)'
                              % (self.name, self.raw, raw, d))
                if abs(raw - self.raw) > 0.5:   # may have restarted on another turn
                    events.append('   -> its change/min/max columns were restarted')
                    self.ref = self.lo = self.hi = self.mark = None
            self.turn = 0.0
        elif raw - self.raw > P_MAX:
            self.turn -= 2 * P_MAX
        elif raw - self.raw < -P_MAX:
            self.turn += 2 * P_MAX
        self.raw = raw
        self.pos = raw + self.turn
        if self.ref is None:
            self.ref = self.lo = self.hi = self.mark = self.pos
        self.lo, self.hi = min(self.lo, self.pos), max(self.hi, self.pos)
        t0, p0 = self.recent
        if p0 is None or now - t0 > 0.3:
            if p0 is not None and abs(self.pos - p0) > 0.01:
                self.moving_until = now + 0.6
            self.recent = (now, self.pos)
        self.last_seen = now

    def feedback(self, can_id, d, now, events):
        p, v, t, temp = struct.unpack('>4H', d)
        f = (can_id >> 16) & 0x3F
        if f != self.faults:
            events.append('%s fault flags: %s' % (self.name, fault_text(f)))
        mode = (can_id >> 22) & 3
        if mode == 2 and self.mode != 2:
            events.append('WARNING %s reports RUN mode' % self.name)
        self.faults, self.mode = f, mode
        self.vel = (v / 65535 * 2 - 1) * self.v_max
        self.torque = (t / 65535 * 2 - 1) * self.t_max
        self.temp = temp * 0.1
        self.update_pos((p / 65535 * 2 - 1) * P_MAX, now, events)

    def restart(self):
        if self.pos is not None:
            self.ref = self.lo = self.hi = self.mark = self.pos


def fault_text(f):
    return ','.join(n for i, n in enumerate(FAULTS) if f >> i & 1) or 'none'


def load_motors(path, leg):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    motors, buses = [], {}
    for name, m in cfg['motors'].items():
        b = cfg['buses'][m['bus']]
        if leg == 'config':
            wanted = b['enabled']
        else:
            wanted = leg == 'both' or m['bus'].startswith(leg)
        if not wanted or m.get('enabled') is False:
            continue
        iface = b['interface']
        if iface not in buses:
            try:
                buses[iface] = Bus(iface)
            except OSError as e:
                sys.exit('cannot open %s: %s' % (iface, e))
        motors.append(Motor(name, m, buses[iface]))
    if not motors:
        sys.exit('no motors selected (check `enabled` of the buses in %s)' % path)
    return motors, buses


HEADER = ('%3s %-24s %-5s %-7s %9s %8s | %8s %8s %8s %8s | %7s %7s %5s %5s'
          % ('id', 'motor', 'model', 'state', 'pos rad', 'pos deg', 'change', 'min', 'max', 'range',
             'rad/s', 'Nm', 'degC', 'volt'))


def num(v, w, p):
    return ('%*.*f' % (w, p, v)) if v is not None and math.isfinite(v) else '%*s' % (w, '-')


def row(m, now):
    if not m.online(now):
        state = 'OFFLINE'
    elif m.faults:
        state = 'FAULT'
    else:
        state = MODES[m.mode] if m.mode is not None else 'ok'
    have = m.pos is not None and m.ref is not None
    deg = [math.degrees(x) if have else None
           for x in ((m.pos - m.ref, m.lo - m.ref, m.hi - m.ref, m.hi - m.lo) if have else (0,) * 4)]
    line = '%3d %-24s %-5s %-7s %s %s | %s %s %s %s | %s %s %s %s' % (
        m.id, m.name, m.model, state, num(m.pos, 9, 4),
        num(math.degrees(m.pos) if m.pos is not None else None, 8, 1),
        *(num(x, 8, 1) for x in deg), num(m.vel, 7, 2), num(m.torque, 7, 2), num(m.temp, 5, 1),
        num(m.vbus, 5, 1))
    return line, state


def notes_for(motors):
    out = []
    for m in motors:
        if m.faults:
            out.append('%s FAULT: %s' % (m.name, fault_text(m.faults)))
        if m.lead_mm and m.pos is not None and m.ref is not None and abs(m.pos - m.ref) > 0.05:
            out.append('%s moved %+.2f mm since z/start (config sign, + = longer; VERIFY)'
                       % (m.name, m.sign * (m.pos - m.ref) / (2 * math.pi) * m.lead_mm))
        if m.pos is not None and math.isfinite(m.mech) and m.mode is not None:
            d = (m.mech - m.raw + math.pi) % (2 * math.pi) - math.pi
            if abs(d) > 0.05 and time.monotonic() > m.moving_until + 1.5:
                out.append('%s: mechPos %.3f and feedback %.3f disagree' % (m.name, m.mech, m.raw))
    return out


class App:
    def __init__(self, args):
        self.args = args
        self.motors, self.buses = load_motors(args.config, args.leg)
        self.by_key = {(m.bus.interface, m.id): m for m in self.motors}
        self.events = []       # shown on screen, all saved
        self.n_marks = 0
        self.typing = None     # text of the note being typed
        self.stop = False
        self.dir = None

    def log(self, text):
        if self.dir:
            with open(os.path.join(self.dir, 'notes.txt'), 'a') as f:
                f.write(datetime.datetime.now().strftime('%H:%M:%S ') + text + '\n')

    def drain(self):
        now = time.monotonic()
        before = len(self.events)
        for bus in self.buses.values():
            for t, can_id, d in bus.receive():
                m = self.by_key.get((bus.interface, (can_id >> 8) & 0xFF))
                if m is None or can_id & 0xFF != HOST:
                    continue
                if t == T_FEEDBACK:
                    m.feedback(can_id, d, now, self.events)
                elif t == T_READ and not (can_id >> 16) & 0xFF:
                    index, _, value = struct.unpack('<HHf', d)
                    if index == P_VBUS:
                        m.vbus = value
                    elif index == P_MECHPOS:
                        m.mech = value
                        if self.args.pure_read and math.isfinite(value):
                            m.update_pos(value, now, self.events)
                elif t == T_FAULT:
                    self.events.append('%s fault report: %s' % (m.name, d.hex(' ')))
        for e in self.events[before:]:
            self.log(e)

    def listen_first(self):
        """Make sure nobody else is driving the motors before sending anything."""
        end = time.monotonic() + 0.7
        while time.monotonic() < end:
            select.select([b.s for b in self.buses.values()], [], [], 0.05)
            self.drain()

    def poll(self, m, k):
        if self.args.pure_read:
            m.bus.read_param(m.id, P_VBUS if k % 20 == 0 else P_MECHPOS)
        elif k % 20 == 0:
            m.bus.read_param(m.id, P_VBUS)
        elif k % 20 == 10:
            m.bus.read_param(m.id, P_MECHPOS)
        else:
            m.bus.send(T_STOP, m.id)

    def mark(self, text):
        self.n_marks += 1
        now = time.monotonic()
        lines = ['NOTE %d: %s' % (self.n_marks, text)]
        for m in self.motors:
            if m.pos is None or m.mark is None or not m.online(now):
                lines.append('    %2d %-24s offline' % (m.id, m.name))
                continue
            d = m.pos - m.mark
            lines.append('    %2d %-24s %+9.4f rad  change since last note %+8.4f rad %+7.1f deg%s'
                         % (m.id, m.name, m.pos, d, math.degrees(d), '   <<<' if abs(d) > 0.05 else ''))
            m.mark = m.pos
        self.log('\n'.join(lines))
        self.events.append('saved note %d: %s' % (self.n_marks, text))

    def key(self, ch):
        if self.typing is not None:
            if ch in '\r\n':
                text, self.typing = self.typing.strip(), None
                if text:
                    self.mark(text)
            elif ch == '\x1b':
                self.typing = None
            elif ch in '\x7f\b':
                self.typing = self.typing[:-1]
            elif ch.isprintable():
                self.typing += ch
        elif ch == 'q':
            self.stop = True
        elif ch == 'm':
            self.typing = ''
        elif ch == 'z':
            for m in self.motors:
                m.restart()
            self.events.append('change/min/max restarted')
            self.log('change/min/max restarted (z)')

    def screen(self):
        now = time.monotonic()
        size = shutil.get_terminal_size((130, 40))
        out = [('', 'NOVA leg reader - motors are never enabled   [m] note  [z] zero columns  [q] quit')]
        out.append(('\x1b[2m', 'change / min / max / range are in degrees since start or z'))
        out.append(('\x1b[1m', HEADER))
        for m in self.motors:
            line, state = row(m, now)
            color = ''
            if state in ('FAULT', 'RUN!'):
                color = '\x1b[31;1m'
            elif state == 'OFFLINE':
                color = '\x1b[2m'
            elif now < m.moving_until:
                color = '\x1b[33;1m'
            out.append((color, line))
        out.append(('', ''))
        for b in self.buses.values():
            if b.bus_off:
                out.append(('\x1b[31;1m', '%s is BUS-OFF, see the help text printed on exit' % b.interface))
            elif not any(m.online(now) for m in self.motors if m.bus is b):
                out.append(('\x1b[31m', '%s: no motor answers (motor power / e-stop / cable?)' % b.interface))
        out += [('\x1b[31m', n) for n in notes_for(self.motors)]
        out += [('\x1b[2m', e) for e in self.events[-6:]]
        if self.typing is not None:
            out.append(('\x1b[36;1m', 'what did you do? (Enter = save, Esc = cancel): ' + self.typing + '_'))
        s = '\x1b[H' + ''.join('%s%s\x1b[0m\x1b[K\r\n' % (c, t[:size.columns - 1])
                               for c, t in out[:size.lines - 1]) + '\x1b[J'
        sys.stdout.write(s)
        sys.stdout.flush()

    def summary(self):
        now = time.monotonic()
        return '\n'.join([HEADER] + [row(m, now)[0] for m in self.motors] + notes_for(self.motors))

    def open_output(self):
        self.dir = os.path.join(OUT_ROOT, datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
        os.makedirs(self.dir)
        self.csv_file = open(os.path.join(self.dir, 'samples.csv'), 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t'] + ['%s.%s' % (m.name, c) for m in self.motors
                                   for c in ('pos', 'vel', 'torque', 'temp', 'mode', 'faults', 'online')])

    def sample(self, t):
        now = time.monotonic()
        r = ['%.3f' % t]
        for m in self.motors:
            r += ['' if m.pos is None else '%.5f' % m.pos, '%.3f' % m.vel, '%.3f' % m.torque,
                  '%.1f' % m.temp, '' if m.mode is None else m.mode, m.faults, int(m.online(now))]
        self.csv.writerow(r)

    def run(self, keys):
        n = len(self.motors)
        k = i = 0
        t0 = time.monotonic()
        next_tx, next_draw, next_csv = t0, t0, t0
        while not self.stop:
            now = time.monotonic()
            self.drain()
            if now >= next_tx:
                # nobody answers: probe slowly instead of flooding a dead bus
                alive = any(m.online(now) for m in self.motors)
                self.poll(self.motors[i], k)
                i += 1
                if i == n:
                    i, k = 0, k + 1
                next_tx = now + (1.0 / (self.args.rate * n) if alive or now - t0 < 0.5 else 0.1)
            if keys and now >= next_draw:
                self.screen()
                next_draw = now + 0.1
            if self.dir and now >= next_csv:
                self.sample(now - t0)
                next_csv = now + 0.05
            if self.args.once and now - t0 > 2.5:
                return
            fds = [b.s for b in self.buses.values()] + ([sys.stdin] if keys else [])
            r, _, _ = select.select(fds, [], [], max(0.0, min(next_tx - time.monotonic(), 0.02)))
            if keys and sys.stdin in r:
                for ch in os.read(sys.stdin.fileno(), 64).decode(errors='ignore'):
                    self.key(ch)


HELP = '''
If motors stay OFFLINE: is motor power on and the e-stop released? Is the leg on this bus?
Check the bus:   ip -details link show can0        (should say ERROR-ACTIVE)
Reset the bus:   sudo ip link set can0 down
                 sudo ip link set can0 up type can bitrate 1000000 restart-ms 100'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=CONFIG)
    ap.add_argument('--leg', choices=['config', 'right', 'left', 'both'], default='config')
    ap.add_argument('--rate', type=float, default=20.0, help='polls per second per motor (1-50)')
    ap.add_argument('--once', action='store_true')
    ap.add_argument('--pure-read', action='store_true')
    args = ap.parse_args()
    if not 1 <= args.rate <= 50:
        ap.error('--rate must be 1..50')
    app = App(args)
    signal.signal(signal.SIGTERM, lambda *_: setattr(app, 'stop', True))
    keys = not args.once and sys.stdin.isatty() and sys.stdout.isatty()
    old = None
    problem = None
    try:
        print('listening first, to be sure nothing else is driving the motors...')
        app.listen_first()
        if not args.once:
            app.open_output()
        if keys:
            import termios
            import tty
            old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin)
            sys.stdout.write('\x1b[?1049h\x1b[2J\x1b[?25l')
        app.run(keys)
    except KeyboardInterrupt:
        pass
    except Busy as e:
        problem = str(e)
    finally:
        if old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            sys.stdout.write('\x1b[?25h\x1b[?1049l')
        if app.dir:
            app.csv_file.close()
            app.log('FINAL TABLE (change/min/max/range in degrees)\n' + app.summary())
    print(app.summary())
    now = time.monotonic()
    if not problem and any(not m.online(now) for m in app.motors):
        print(HELP)
    if app.dir:
        print('\nsaved in ' + app.dir)
    if problem:
        sys.exit('\nSTOPPED, nothing more was sent. %s\nStop that program first '
                 '(sudo systemctl stop gr0x-motor my-robot; close motor_studio; stop the nova node).' % problem)


if __name__ == '__main__':
    main()
