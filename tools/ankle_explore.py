#!/usr/bin/env python3
"""Ankle explorer: map the parallel ankle by hand. NEVER enables or moves a motor.

You move the foot by hand through everything it can do. The tool records both ankle motors'
encoders and, at the end, works out:
  * provisional ZEROS    raw motor angle of each motor with the foot flat   -> calibration.yaml
  * motor RANGES         min / max of each motor over the whole session     -> measured_ranges_deg
  * the COUPLING         how the two motors move for pure pitch and pure roll (signs + ratio),
                         compared with the config's ankle matrix
  * the TRANSFORMATION   motor angle per foot angle (the ankle_linear matrix), fitted from poses
                         where you typed the foot angle you measured (phone inclinometer / jig)
  * the WORKSPACE        how far the foot pitches (at roll 0) and rolls (at pitch 0)

    python3 tools/ankle_explore.py                    # right ankle (motors 15, 16)
    python3 tools/ankle_explore.py --ankle left_ankle
    python3 tools/ankle_explore.py analyze state/readings/ankle_<date>   # redo the analysis
                                                       # (e.g. after editing marks.csv)

Keys (the screen shows them):
  f  foot is FLAT now: record the neutral pose (hold still ~1 s). Do this first.
  1  start sweeping PITCH only (toes up / down, keep roll at 0), as far as it goes both ways
  2  start sweeping ROLL only (inside / outside edge up, keep pitch at 0), both ways
  3  free sweep: everything, trace the edge of the range in circles
  p  mark a pose: hold the foot still, press p, type the FOOT angles you measured
     in words, Enter: "34 deg toes up", "30 deg roll ccw", "pitch 20 toes down and roll 10 cw",
     "-20 0" (pitch roll), "flat". ANY text is accepted and saved with the pose; the screen
     shows the angles it read (or just "note" if it could not: fill those in later). 6-10 poses. SIGNS: use the sim's convention for ankle_pitch /
     ankle_roll (check the joint axes in the URDF). Write down which way you called + in a note
     (key m): if it disagrees with the config, the report says "SIGN DIFFERS".
  m  write a note       q  quit and analyse

Node STOPPED first (one program per bus). Motor power on, e-stop released: the motors stay OFF
(limp); the tool only sends "stop" and "read parameter" frames (read_leg's safety gate).
Saved in ~/jp_ws/state/readings/ankle_<date-time>/ (samples.csv, marks.csv, report.txt).
"""
import argparse
import csv
import datetime
import math
import os
import re
import select
import signal
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import read_leg as rl  # noqa: E402  (Bus = the read-only safety gate, Motor = feedback decode)

LABELS = {'1': 'pitch', '2': 'roll', '3': 'free'}


# ---------------------------------------------------------------- pure analysis (unit-tested)
def principal_direction(points):
    """Unit vector (a, b) of the largest spread of 2-D points, a >= 0 (or b > 0 if a == 0).
    Returns (a, b, ratio_of_spreads) where ratio = minor / major standard deviation
    (small = the points lie on a line = a clean single-DOF sweep)."""
    n = len(points)
    if n < 3:
        return None
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points) / n
    syy = sum((p[1] - my) ** 2 for p in points) / n
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points) / n
    tr, det = sxx + syy, sxx * syy - sxy * sxy
    disc = math.sqrt(max(0.0, tr * tr / 4 - det))
    l1, l2 = tr / 2 + disc, max(0.0, tr / 2 - disc)
    if l1 <= 1e-12:
        return None
    if abs(sxy) > 1e-12:
        a, b = sxy, l1 - sxx
    elif sxx >= syy:
        a, b = 1.0, 0.0
    else:
        a, b = 0.0, 1.0
    norm = math.hypot(a, b)
    a, b = a / norm, b / norm
    if a < 0 or (a == 0 and b < 0):
        a, b = -a, -b
    return a, b, math.sqrt(l2 / l1)


def fit_linear(marks):
    """Least-squares A (2x2) with m = A q, from marks [(m_left, m_right, pitch, roll)] in rad
    (motor angles relative to flat, direction sign applied; foot angles). Needs >= 2 poses that
    are not all on one line in foot space. Returns (A, rms_residual_rad) or None."""
    if len(marks) < 2:
        return None
    # normal equations: (Q^T Q) a_i = Q^T m_i for each motor row i
    spp = sum(p * p for _, _, p, _ in marks)
    srr = sum(r * r for _, _, _, r in marks)
    spr = sum(p * r for _, _, p, r in marks)
    det = spp * srr - spr * spr
    if abs(det) < 1e-9 * max(1.0, spp * srr):
        return None
    A = []
    for i in (0, 1):
        smp = sum(m[i] * m[2] for m in marks)
        smr = sum(m[i] * m[3] for m in marks)
        A.append([(srr * smp - spr * smr) / det, (spp * smr - spr * smp) / det])
    res = 0.0
    for ml, mr, p, r in marks:
        res += (A[0][0] * p + A[0][1] * r - ml) ** 2 + (A[1][0] * p + A[1][1] * r - mr) ** 2
    return A, math.sqrt(res / (2 * len(marks)))


def invert2(A):
    det = A[0][0] * A[1][1] - A[0][1] * A[1][0]
    if abs(det) < 1e-12:
        return None
    return [[A[1][1] / det, -A[0][1] / det], [-A[1][0] / det, A[0][0] / det]]


def foot_extent(points, A):
    """Map motor-space points (rad, relative to flat, signed) to foot (pitch, roll) with A^-1 and
    return the extremes: (pitch_min, pitch_max, roll_min, roll_max) over all points, plus the
    pitch range near roll 0 and the roll range near pitch 0 (within 3 deg)."""
    Ai = invert2(A)
    if Ai is None or not points:
        return None
    q = [(Ai[0][0] * a + Ai[0][1] * b, Ai[1][0] * a + Ai[1][1] * b) for a, b in points]
    near = math.radians(3.0)
    p0 = [p for p, r in q if abs(r) < near] or [0.0]
    r0 = [r for p, r in q if abs(p) < near] or [0.0]
    return dict(pitch=(min(p for p, _ in q), max(p for p, _ in q)),
                roll=(min(r for _, r in q), max(r for _, r in q)),
                pitch_at_roll0=(min(p0), max(p0)), roll_at_pitch0=(min(r0), max(r0)))


def config_directions(lin):
    """What the config's ankle_linear predicts for pure pitch / pure roll, as unit vectors in
    signed motor space (same convention as principal_direction)."""
    out = {}
    for name, (a, b) in (('pitch', (lin['left_pitch'], lin['right_pitch'])),
                         ('roll', (lin['left_roll'], lin['right_roll']))):
        n = math.hypot(a, b)
        a, b = a / n, b / n
        if a < 0 or (a == 0 and b < 0):
            a, b = -a, -b
        out[name] = (a, b)
    return out


def analyse(samples, marks, flat, signs, lin):
    """samples: [(label, raw_l, raw_r)] rad; marks: [(raw_l, raw_r, pitch_deg|None, roll_deg|None)];
    flat: (raw_l, raw_r) or None; signs: (s_l, s_r); lin: the config's ankle_linear dict.
    Returns the report as a list of lines plus a dict of results."""
    L, res = [], {}
    if not samples:
        return ['no samples recorded (motors offline?)'], res
    raw_l = [s[1] for s in samples]
    raw_r = [s[2] for s in samples]
    res['range_deg'] = ((math.degrees(min(raw_l)), math.degrees(max(raw_l))),
                        (math.degrees(min(raw_r)), math.degrees(max(raw_r))))
    L.append('MOTOR RANGES over the whole session (raw motor degrees, as read_leg shows them)')
    for side, (lo, hi) in zip(('motor_left ', 'motor_right'), res['range_deg']):
        L.append('  %s  %8.2f .. %8.2f   (%.1f deg of motor travel)' % (side, lo, hi, hi - lo))
    if flat is None:
        L.append('\nNO FLAT POSE recorded (key f): zeros, coupling and the fit need it. Stop here.')
        return L, res
    res['flat'] = flat
    L.append('\nPROVISIONAL ZEROS (foot flat): raw rad, for calibration/calibration.yaml')
    L.append('  motor_left  %.4f rad (%.2f deg)' % (flat[0], math.degrees(flat[0])))
    L.append('  motor_right %.4f rad (%.2f deg)' % (flat[1], math.degrees(flat[1])))

    def rel(a, b):   # signed motor space relative to flat (the ankle model's m)
        return signs[0] * (a - flat[0]), signs[1] * (b - flat[1])

    L.append('  flat sits at %.0f %% / %.0f %% of each motor\'s range (50 %% = middle)' % tuple(
        100 * (math.degrees(f) - lo) / max(1e-9, hi - lo) for f, (lo, hi) in zip(flat, res['range_deg'])))

    want = config_directions(lin)
    L.append('\nCOUPLING (signed motor space; config predicts the direction from ankle_linear)')
    for key in ('pitch', 'roll'):
        pts = [rel(s[1], s[2]) for s in samples if s[0] == key]
        d = principal_direction(pts)
        if d is None:
            L.append('  %-5s  no "%s only" sweep recorded (key %s)' % (key, key, '1' if key == 'pitch' else '2'))
            continue
        a, b, spread = d
        cos = abs(a * want[key][0] + b * want[key][1])
        res[key + '_dir'] = (a, b)
        ok = cos > math.cos(math.radians(10))
        L.append('  %-5s  motors move (%+.3f, %+.3f): right/left = %+.2f   sweep straightness %.2f '
                 '(0 = clean)   config predicts (%+.3f, %+.3f): %s'
                 % (key, a, b, b / a if abs(a) > 1e-6 else float('inf'), spread, want[key][0],
                    want[key][1], 'MATCHES' if ok else 'DIFFERENT (%.0f deg apart): check signs'
                    % math.degrees(math.acos(min(1.0, cos)))))
    L.append('  (a symmetric linkage gives right/left = +-1: same sign for one DOF, opposite for the other)')

    good = [(*rel(a, b), math.radians(p), math.radians(r)) for a, b, p, r in marks
            if p is not None and r is not None]
    fit = fit_linear(good)
    A, src = None, ''
    if fit:
        A, rms = fit
        res['A'], res['rms_deg'] = A, math.degrees(rms)
        src = 'fitted'
        L.append('\nTRANSFORMATION fitted from %d marked poses (motor rad per foot rad):' % len(good))
        L.append('  ankle_linear:  left_pitch %.3f   left_roll %.3f   right_pitch %.3f   right_roll %.3f'
                 % (A[0][0], A[0][1], A[1][0], A[1][1]))
        L.append('  config today:  left_pitch %.3f   left_roll %.3f   right_pitch %.3f   right_roll %.3f'
                 % (lin['left_pitch'], lin['left_roll'], lin['right_pitch'], lin['right_roll']))
        cfgA = [[lin['left_pitch'], lin['left_roll']], [lin['right_pitch'], lin['right_roll']]]
        flips = [n for (i, j), n in zip(((0, 0), (0, 1), (1, 0), (1, 1)),
                                        ('left_pitch', 'left_roll', 'right_pitch', 'right_roll'))
                 if A[i][j] * cfgA[i][j] < 0]
        res['sign_differs'] = flips
        L.append('  signs: ' + ('SIGN DIFFERS from the config for ' + ', '.join(flips) +
                                ' (a joint direction is reversed: check before using)' if flips else 'match the config'))
        L.append('  fit error %.2f deg of motor (rms). Over ~2 deg: the linkage is not linear over this '
                 'range (use model: linkage) or the foot angles were read inaccurately.' % math.degrees(rms))
    else:
        L.append('\nTRANSFORMATION: needs >= 2 marked poses with foot angles that include both '
                 'pitch and roll (key p). Using the config matrix for the workspace below (PROVISIONAL).')
        A, src = [[lin['left_pitch'], lin['left_roll']], [lin['right_pitch'], lin['right_roll']]], 'config'
    ext = foot_extent([rel(s[1], s[2]) for s in samples], A)
    if ext:
        res['extent'] = ext
        d = math.degrees
        L.append('\nFOOT WORKSPACE (with the %s matrix; degrees, relative to flat)' % src)
        L.append('  pitch %+.1f .. %+.1f   (at roll ~0: %+.1f .. %+.1f)' % (
            d(ext['pitch'][0]), d(ext['pitch'][1]), d(ext['pitch_at_roll0'][0]), d(ext['pitch_at_roll0'][1])))
        L.append('  roll  %+.1f .. %+.1f   (at pitch ~0: %+.1f .. %+.1f)' % (
            d(ext['roll'][0]), d(ext['roll'][1]), d(ext['roll_at_pitch0'][0]), d(ext['roll_at_pitch0'][1])))
        L.append('  config limits today: pitch +-%.1f, roll +-%.1f (deliberately small until measured)'
                 % (d(0.30), d(0.20)))
    L.append('\nNOTHING WAS CHANGED. To use these numbers, edit by hand (JP): calibration.yaml (zeros), '
             'measured_ranges_deg (ranges), ankle_linear (matrix), then the ankle joint limits; '
             'tests + simulator first (MANUAL §18).')
    return L, res


PITCH_WORDS = ('pitch', 'toe', 'toes', 'heel')
ROLL_WORDS = ('roll', 'ccw', 'cw', 'clockwise', 'counterclockwise', 'anticlockwise', 'edge')
# direction words -> sign. Convention (= the config): pitch + = TOES DOWN; roll + = CCW (say in a
# note once which way you look at the foot, e.g. "ccw seen from behind"). If the measurements
# disagree with the config's signs the report says SIGN DIFFERS, so a wrong guess is caught.
PITCH_SIGN = ((r'toes?\s+u|heels?\s+d', -1), (r'toes?\s+d|heels?\s+u', +1))   # 'toes ukp' = up
ROLL_SIGN = ((r'\bccw\b|counter[\s-]?clockwise|anti[\s-]?clockwise', +1), (r'\bcw\b|clockwise', -1))


def parse_angles(text):
    """Foot angles typed at a pose -> (pitch_deg, roll_deg), or None if it can't be read.
    Free text works: "here its about 30 deg roll ccw", "here is 34 deg toes up pitch",
    "pitch 20 toes down and roll 10 cw", "pitch -20 roll 5", "-20 0" (= pitch roll), "flat".
    A DOF that is not mentioned is 0. A direction word (toes up/down, ccw/cw) sets the sign; with
    words but no direction and no +/- sign it asks again (a typo must not flip a sign silently)."""
    t = text.lower().replace('\u00b0', ' deg ').replace('º', ' deg ')
    nums = [float(x) for x in re.findall(r'(?<![\w.])[-+]?\d+(?:\.\d+)?', t)]
    words = re.findall(r'[a-z]+', t)
    first = {}
    for k, w in enumerate(words):
        for dof, vocab in (('pitch', PITCH_WORDS), ('roll', ROLL_WORDS)):
            if w in vocab and dof not in first:
                first[dof] = k
    dofs = sorted(first, key=first.get)          # the DOFs in the order they are mentioned
    if not nums:
        return (0.0, 0.0) if re.search(r'\b(flat|zero|neutral)\b', t) else None
    if all(n == 0 for n in nums):
        return 0.0, 0.0                           # "about 0 in both pitch and roll" = flat
    if not dofs:
        return (nums[0], nums[1]) if len(nums) == 2 else None
    if len(nums) != len(dofs):
        return None                               # e.g. two numbers but only "pitch": ask again
    signed = [bool(re.match(r'[-+]', x)) for x in re.findall(r'(?<![\w.])[-+]?\d+(?:\.\d+)?', t)]
    val = dict(zip(dofs, nums))
    for k, dof in enumerate(dofs):
        rules = PITCH_SIGN if dof == 'pitch' else ROLL_SIGN
        for pat, sign in rules:                   # first match wins (ccw is checked before cw)
            if re.search(pat, t):
                val[dof] = sign * abs(val[dof])
                break
        else:
            if val[dof] != 0 and not signed[k]:
                return None                       # "34 deg pitch": which way? ask again
    return val.get('pitch', 0.0), val.get('roll', 0.0)


# ---------------------------------------------------------------- the live tool
def ankle_motors(cfg, ankle):
    a = cfg['ankles'][ankle]
    out = []
    for key in ('motor_left', 'motor_right'):
        name = a[key]
        m = dict(cfg['motors'][name])
        out.append((name, m))
    lin = a.get('linear') or {}
    return out, lin


def ascii_plot(points, w=41, h=15, span=None):
    if not points:
        return []
    span = span or max(1e-3, max(max(abs(a), abs(b)) for a, b in points))
    g = [[' '] * w for _ in range(h)]
    for x in range(w):
        g[h // 2][x] = '-'
    for y in range(h):
        g[y][w // 2] = '|'
    for a, b in points:
        x = int(round((a / span + 1) / 2 * (w - 1)))
        y = int(round((1 - b / span) / 2 * (h - 1)))
        if 0 <= x < w and 0 <= y < h:
            g[y][x] = '*'
    return [''.join(r) for r in g]


class Explorer:
    def __init__(self, args):
        self.args = args
        with open(args.config) as f:
            self.cfg = yaml.safe_load(f)
        motors, self.lin = ankle_motors(self.cfg, args.ankle)
        self.buses, self.motors = {}, []
        for name, m in motors:
            iface = self.cfg['buses'][m['bus']]['interface']
            if iface not in self.buses:
                self.buses[iface] = rl.Bus(iface)
            self.motors.append(rl.Motor(name, m, self.buses[iface]))
        self.signs = tuple(m.sign for m in self.motors)
        self.by_key = {(m.bus.interface, m.id): m for m in self.motors}
        self.events, self.samples, self.marks = [], [], []
        self.flat, self.label, self.typing, self.prompt, self.pending = None, 'free', None, None, None
        self.stop = False
        self.dir = os.path.join(rl.OUT_ROOT, datetime.datetime.now().strftime('ankle_%Y%m%d-%H%M%S'))

    def drain(self):
        now = time.monotonic()
        for bus in self.buses.values():
            for t, can_id, d in bus.receive():
                m = self.by_key.get((bus.interface, (can_id >> 8) & 0xFF))
                if m is not None and can_id & 0xFF == rl.HOST and t == rl.T_FEEDBACK:
                    m.feedback(can_id, d, now, self.events)

    def both(self):
        now = time.monotonic()
        if all(m.online(now) and m.pos is not None for m in self.motors):
            return self.motors[0].pos, self.motors[1].pos
        return None

    def still_pose(self, seconds=1.0):
        """Average of both motors over ~1 s (the foot held still)."""
        pts, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            self.tick()
            p = self.both()
            if p:
                pts.append(p)
            time.sleep(0.01)
        if not pts:
            return None
        return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))

    def tick(self):
        self.drain()
        for m in self.motors:
            m.bus.send(rl.T_STOP, m.id)   # the motor stays off and answers with its position

    def key(self, ch):
        if self.typing is not None:
            if ch in '\r\n':
                text, self.typing = self.typing, None
                self.finish_typing(text)
            elif ch in '\x7f\b':
                self.typing = self.typing[:-1]
            else:
                self.typing += ch
            return
        if ch == 'q':
            self.stop = True
        elif ch == 'f':
            self.events.append('hold the foot FLAT and still...')
            self.screen()
            p = self.still_pose()
            if p:
                self.flat = p
                self.events.append('flat pose: %.4f / %.4f rad' % p)
                self.note('FLAT %.5f %.5f' % p)
        elif ch in LABELS:
            self.label = LABELS[ch]
            self.events.append('now sweeping: %s' % self.label)
            self.note('SWEEP ' + self.label)
        elif ch == 'p':
            self.events.append('hold still...')
            self.screen()
            self.pending = self.still_pose(0.5)
            if self.pending:
                self.typing, self.prompt = '', 'this pose (type anything, e.g. "34 deg toes up", "30 roll ccw"): '
        elif ch == 'm':
            self.typing, self.prompt, self.pending = '', 'note: ', None

    def finish_typing(self, text):
        if self.pending is None:            # key m (a plain note), not a pose
            self.note('NOTE ' + text)
            self.events.append('note: ' + text)
            return
        # Whatever is typed is saved with the pose, ALWAYS. If the angles can be read from it they
        # are filled in; if not, the pose is still saved with the note (read it later, fill by hand).
        self.note('POSE %d %.5f %.5f TEXT %s' % (len(self.marks) + 1, self.pending[0], self.pending[1], text))
        angles = parse_angles(text) if text.strip() else None
        p, r = angles if angles else (None, None)
        self.marks.append((self.pending[0], self.pending[1], p, r))
        self.mark_csv.writerow(['%.6f' % self.pending[0], '%.6f' % self.pending[1],
                                '' if p is None else p, '' if r is None else r, text])
        self.mark_file.flush()
        if p is not None:
            self.events.append('pose %d saved: motors %.4f / %.4f rad, read as pitch %+.1f roll %+.1f  <- "%s"'
                               % (len(self.marks), self.pending[0], self.pending[1], p, r, text))
        else:
            self.events.append('pose %d saved: motors %.4f / %.4f rad, note "%s"'
                               % (len(self.marks), self.pending[0], self.pending[1], text))

    def note(self, text):
        with open(os.path.join(self.dir, 'notes.txt'), 'a') as f:
            f.write(datetime.datetime.now().strftime('%H:%M:%S ') + text + '\n')

    def screen(self):
        now = time.monotonic()
        out = ['\x1b[H\x1b[2J', 'ANKLE EXPLORER  %s  (motors OFF, read-only)   sweeping: %s   samples %d   poses %d'
               % (self.args.ankle, self.label.upper(), len(self.samples), len(self.marks)), '']
        for m in self.motors:
            if m.pos is None or not m.online(now):
                out.append('  %-24s id %-3d OFFLINE' % (m.name, m.id))
                continue
            rel = '' if self.flat is None else '   from flat %+7.2f deg' % math.degrees(
                m.sign * (m.pos - self.flat[self.motors.index(m)]))
            out.append('  %-24s id %-3d raw %8.2f deg   min %8.2f  max %8.2f%s   %4.1f C'
                       % (m.name, m.id, math.degrees(m.pos), math.degrees(m.lo), math.degrees(m.hi), rel, m.temp))
        if self.flat:
            pts = [(s[1] - self.flat[0], s[2] - self.flat[1]) for s in self.samples[-4000:]]
            out += ['', '  motor_left (x) vs motor_right (y), relative to flat:'] + \
                   ['  ' + r for r in ascii_plot([(self.signs[0] * a, self.signs[1] * b) for a, b in pts])]
        else:
            out += ['', '  >>> hold the foot FLAT and press f first <<<']
        out += ['', '  f flat   1 pitch only   2 roll only   3 free   p mark pose + foot angles   m note   q quit']
        out += ['  ' + e for e in self.events[-6:]]
        if self.typing is not None:
            out.append('  ' + self.prompt + self.typing + '_')
        sys.stdout.write('\n'.join(out) + '\n')
        sys.stdout.flush()

    def run(self):
        os.makedirs(self.dir, exist_ok=True)
        self.samples_file = open(os.path.join(self.dir, 'samples.csv'), 'w', newline='')
        self.sample_csv = csv.writer(self.samples_file)
        self.sample_csv.writerow(['t', 'label', 'raw_left_rad', 'raw_right_rad'])
        self.mark_file = open(os.path.join(self.dir, 'marks.csv'), 'w', newline='')
        self.mark_csv = csv.writer(self.mark_file)
        self.mark_csv.writerow(['raw_left_rad', 'raw_right_rad', 'foot_pitch_deg', 'foot_roll_deg', 'typed'])
        meta = dict(ankle=self.args.ankle, config=self.args.config, signs=list(self.signs),
                    linear=self.lin, motors=[m.name for m in self.motors])
        t0 = time.monotonic()
        next_draw = t0
        try:
            while not self.stop:
                self.tick()
                p = self.both()
                if p:
                    t = time.monotonic() - t0
                    self.samples.append((self.label, p[0], p[1]))
                    self.sample_csv.writerow(['%.3f' % t, self.label, '%.6f' % p[0], '%.6f' % p[1]])
                if time.monotonic() >= next_draw:
                    self.screen()
                    next_draw = time.monotonic() + 0.15
                r, _, _ = select.select([sys.stdin], [], [], 0.02)
                if sys.stdin in r:
                    for ch in os.read(sys.stdin.fileno(), 64).decode(errors='ignore'):
                        self.key(ch)
        finally:
            self.samples_file.close()
            self.mark_file.close()
            if self.flat:
                meta['flat'] = list(self.flat)
            with open(os.path.join(self.dir, 'meta.yaml'), 'w') as f:
                yaml.safe_dump(meta, f)


def load_session(d):
    with open(os.path.join(d, 'meta.yaml')) as f:
        meta = yaml.safe_load(f)
    with open(os.path.join(d, 'samples.csv')) as f:
        samples = [(r['label'], float(r['raw_left_rad']), float(r['raw_right_rad'])) for r in csv.DictReader(f)]
    marks = []
    with open(os.path.join(d, 'marks.csv')) as f:
        for r in csv.DictReader(f):
            p, q = (r.get('foot_pitch_deg') or '').strip(), (r.get('foot_roll_deg') or '').strip()
            marks.append((float(r['raw_left_rad']), float(r['raw_right_rad']),
                          float(p) if p else None, float(q) if q else None))
    flat = tuple(meta['flat']) if meta.get('flat') else None
    return samples, marks, flat, tuple(meta['signs']), meta['linear']


def report(d):
    lines, _ = analyse(*load_session(d))
    with open(os.path.join(d, 'marks.csv')) as f:
        rows = list(csv.DictReader(f))
    if any(r.get('typed') for r in rows):
        lines.append('\nPOSES AND YOUR NOTES (angles = what the tool read; blank = fill in marks.csv by hand)')
        for k, r in enumerate(rows, 1):
            lines.append('  %2d  motors %s / %s   pitch %-6s roll %-6s  "%s"' % (
                k, r['raw_left_rad'], r['raw_right_rad'], r['foot_pitch_deg'] or '-',
                r['foot_roll_deg'] or '-', r.get('typed') or ''))
    text = '\n'.join(lines)
    with open(os.path.join(d, 'report.txt'), 'w') as f:
        f.write(text + '\n')
    print(text)
    print('\nReport: ' + os.path.join(d, 'report.txt'))


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == 'analyze':
        return report(sys.argv[2])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=rl.CONFIG)
    ap.add_argument('--ankle', default='right_ankle')
    args = ap.parse_args()
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        sys.exit('run it in a terminal (it needs the keyboard)')
    ex = Explorer(args)
    signal.signal(signal.SIGTERM, lambda *_: setattr(ex, 'stop', True))
    print('listening first, to be sure nothing else is driving the motors...')
    problem = None
    import termios
    import tty
    old = termios.tcgetattr(sys.stdin)
    try:
        end = time.monotonic() + 0.7
        while time.monotonic() < end:
            ex.drain()
            time.sleep(0.02)
        tty.setcbreak(sys.stdin)
        ex.run()
    except KeyboardInterrupt:
        pass
    except rl.Busy as e:
        problem = str(e)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
    if problem:
        sys.exit('\nSTOPPED, nothing more was sent. %s\nStop the nova node / other programs first.' % problem)
    print()
    report(ex.dir)


if __name__ == '__main__':
    main()
