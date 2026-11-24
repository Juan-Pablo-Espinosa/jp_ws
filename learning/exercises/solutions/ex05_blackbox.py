#!/usr/bin/env python3
"""SOLUTION of exercise 5: read a black box like a detective (lesson 5).

data/blackbox_leadscrew_stall.csv is the REAL black box from 2026-11-23 18:27: the leg went to
DAMP while `all 0` was bringing the leadscrews home. Lines starting with '#' are a header (the
reason, the config, units); then one row per 5 ms tick, column 't' first. Joint columns look like
'<joint>.pos', '.vel', '.eff', '.target', '.requested'; motor columns REPEAT the motor name with
'.raw', '.vel', '.torque', '.temp', '.mode', '.faults', '.online', '.drive', '.kp', '.cmd'.
'mode' is the robot mode: 4 = ACTIVE, 5 = DAMP.

Write investigate(path) so that it returns a dict with:
  reason        the text after '# reason: '
  fault_t       the 't' of the first row where mode == 5
  joint         which leadscrew (the name in the reason)
  cmd_rad_s     that leadscrew's motor command speed ('<name>.cmd') just before the fault
                (careful: '<name>.vel' exists TWICE - joint mm/s first, motor rad/s second)
  speed_mm_s    its joint speed ('.vel', first one) just before the fault
  torque_nm     its motor torque ('.torque') just before the fault

Then answer in words: was it stuck, or slow? Why? (lesson 4, "overloaded" vs "jammed").
Run:  python3 ex05_blackbox.py
"""
import csv
import os

DATA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'data', 'blackbox_leadscrew_stall.csv')


def investigate(path):
    reason = ''
    lines = []
    with open(path) as f:
        for line in f:
            if line.startswith('# reason: '):
                reason = line[len('# reason: '):].strip()
            elif not line.startswith('#'):
                lines.append(line)
    rows = list(csv.reader(lines))
    head, data = rows[0], rows[1:]
    col = lambda name, k=0: [i for i, c in enumerate(head) if c == name][k]
    joint = reason.split('FAULT: ')[1].split()[0]
    i_mode = col('mode')
    first = next(n for n, r in enumerate(data) if r[i_mode] == '5')
    before = data[first - 1]
    return dict(reason=reason, fault_t=float(data[first][col('t')]), joint=joint,
                cmd_rad_s=float(before[col(joint + '.cmd')]),
                speed_mm_s=float(before[col(joint + '.vel', 0)]),
                torque_nm=float(before[col(joint + '.torque')]))


# ------------------------------------------------------------------ checks (do not edit)
def _check():
    try:
        r = investigate(DATA)
    except NotImplementedError:
        print('-> write investigate first')
        return
    ok = True
    for what, good in (('reason mentions "stalled"', 'stalled' in r.get('reason', '')),
                       ('fault_t ~ 375.14 (= trigger_t in the header)', abs(r.get('fault_t', 0) - 375.14) < 0.01),
                       ('joint = right_upperleg_prismatic', r.get('joint') == 'right_upperleg_prismatic'),
                       ('cmd ~ -11.78 rad/s (= -15 mm/s)', abs(r.get('cmd_rad_s', 0) + 11.78) < 0.05),
                       ('speed ~ -1 mm/s (slow, NOT zero)', -1.5 < r.get('speed_mm_s', 0) < -0.5),
                       ('torque ~ -1 N*m (at its 1 N*m cap)', -1.25 < r.get('torque_nm', 0) < -0.75)):
        print('%-40s %s' % (what, 'ok' if good else 'WRONG (got %s)' % r))
        ok &= good
    print('\nALL CHECKS PASSED' if ok else '\nnot yet')


if __name__ == '__main__':
    _check()
