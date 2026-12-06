#!/usr/bin/env python3
"""Tell the node where a leadscrew is, in mm from its zero, after it became UNHOMED.

    python3 ~/jp_ws/tools/leadscrew_set.py right_upperleg_prismatic 42

When to use it: the node says a leadscrew is UNHOMED, e.g. "its position was last saved while it
MOVED (crash or power cut?)". Measure how far it is from its 0 mm point (ruler / caliper; 0 = the
retracted end you zeroed at) and type it here.

Your number only has to be within ~3 mm (half a motor turn = 4 mm): at the next start the node
takes the motor turn NEAREST to it, and the motor's own angle gives the exact position. It prints
both ("set by hand (42.00 mm): the motor's angle puts it at 41.37 mm -> HOMED"). If your number is
more than 4 mm off, the node would pick the wrong turn: measure carefully, or retract it fully and
use  novactl prismatic-zero  instead.

The node must be STOPPED (it owns state/prismatic_state.yaml while it runs). Backup kept as
.before_set. Nothing moves until you start the node again; check the startup line, then move it
slowly (move.py, weak) before trusting it.
"""
import argparse
import math
import os
import shutil
import subprocess
import sys

import yaml

CFG = os.path.expanduser(os.environ.get('NOVA_CONFIG', '~/jp_ws/src/nova_control/config/nova_robot.yaml'))
STATE = os.path.join(os.path.expanduser(os.environ.get('NOVA_STATE', '~/jp_ws/state')), 'prismatic_state.yaml')
HEADER = ('# NOVA prismatic (leadscrew) positions. Written automatically - do not edit while running.\n'
          '# theta_abs: multi-turn motor angle [rad]; zero_theta: angle at 0 mm.\n'
          '# still: false = saved while moving (not trusted at the next start); manual: set by hand.\n')


def set_position(state, cfg, joint, mm):
    """Returns (new state dict, message). Raises ValueError with the reason when it refuses."""
    m = cfg['motors'].get(joint)
    if not m or m['role'] != 'prismatic':
        raise ValueError('%s is not a leadscrew. Choose one of: %s' % (
            joint, ', '.join(n for n, x in cfg['motors'].items() if x['role'] == 'prismatic')))
    pr = m['prismatic']
    if not pr['min_mm'] - 5.0 <= mm <= pr['max_mm']:
        raise ValueError('%.1f mm is outside its travel (%.0f..%.0f mm)' % (mm, pr['min_mm'], pr['max_mm']))
    st = ((state or {}).get('prismatic') or {}).get(joint)
    if not st or 'zero_theta' not in st:
        raise ValueError('%s has never been zeroed (no zero_theta saved): retract it fully and run '
                         'novactl prismatic-zero %s' % (joint, joint))
    sign = 1.0 if m['positive_direction'] == cfg['robot']['motor_native_positive'] else -1.0
    lead = pr['lead_mm']
    old_mm = sign * (st['theta_abs'] - st['zero_theta']) / (2 * math.pi) * lead
    was = 'HOMED' if st.get('homed') else 'UNHOMED'
    st.update(theta_abs=st['zero_theta'] + sign * mm / lead * 2 * math.pi, homed=True, still=True, manual=True)
    msg = ('%s: set to %.2f mm by hand (it was %s, last saved at %.2f mm). At the next start the node takes '
           'the motor turn nearest to %.1f mm.' % (joint, mm, was, old_mm, mm))
    return state, msg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('joint', help='e.g. right_upperleg_prismatic')
    ap.add_argument('mm', type=float, help='distance from its 0 mm point (within ~3 mm)')
    ap.add_argument('--state', default=STATE, help=argparse.SUPPRESS)  # tests
    ap.add_argument('--config', default=CFG, help=argparse.SUPPRESS)
    a = ap.parse_args()

    if a.state == STATE and subprocess.run(['pgrep', '-f', 'nova_control_node'],
                                           capture_output=True).returncode == 0:
        sys.exit('the node is running: stop it first (Ctrl+C in its terminal), it owns the state file')
    with open(a.config) as f:
        cfg = yaml.safe_load(f)
    try:
        with open(a.state) as f:
            state = yaml.safe_load(f) or {}
    except FileNotFoundError:
        state = {}
    try:
        state, msg = set_position(state, cfg, a.joint, a.mm)
    except ValueError as e:
        sys.exit(str(e))
    if os.path.exists(a.state):
        shutil.copy(a.state, a.state + '.before_set')
    tmp = a.state + '.tmp'
    with open(tmp, 'w') as f:
        f.write(HEADER)
        yaml.safe_dump(state, f, default_flow_style=None, sort_keys=True)
    os.replace(tmp, a.state)
    print(msg)
    print('Backup: %s.before_set. Start the node and read its line for this leadscrew; then move it '
          'slowly (move.py on weak) before trusting it.' % a.state)


if __name__ == '__main__':
    main()
