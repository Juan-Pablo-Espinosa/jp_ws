#!/usr/bin/env python3
"""Shift a leadscrew's 0 mm point by a few mm (fine-tune after measuring with a caliper).

    python3 ~/jp_ws/tools/leadscrew_trim.py right_lowerleg_prismatic -0.5

-0.5 = the new 0 mm is 0.5 mm SHORTER than the old one (towards fully contracted), so the
leadscrew now reads 0.5 mm more than before and the next "go to 0" retracts it 0.5 mm further.
+0.5 = the new 0 is 0.5 mm LONGER.

Edits state/prismatic_state.yaml (backup kept as .before_trim). The node must be STOPPED: it
owns that file while it runs. Max 3 mm per call. Nothing moves until you start the node again.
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('joint')
    ap.add_argument('mm', type=float, help='shift of the 0 point: negative = shorter')
    ap.add_argument('--state', default=STATE, help=argparse.SUPPRESS)  # tests
    ap.add_argument('--config', default=CFG, help=argparse.SUPPRESS)
    a = ap.parse_args()

    if a.state == STATE and subprocess.run(['pgrep', '-f', 'nova_control_node'],
                                           capture_output=True).returncode == 0:
        sys.exit('the node is running: stop it first (Ctrl+C in its terminal), it owns the state file')
    if not 0 < abs(a.mm) <= 3.0:
        sys.exit('shift must be within -3..3 mm (and not 0)')
    with open(a.config) as f:
        cfg = yaml.safe_load(f)
    m = cfg['motors'].get(a.joint)
    if not m or m['role'] != 'prismatic':
        sys.exit('%s is not a leadscrew. Choose one of: %s' % (
            a.joint, ', '.join(n for n, x in cfg['motors'].items() if x['role'] == 'prismatic')))
    sign = 1.0 if m['positive_direction'] == cfg['robot']['motor_native_positive'] else -1.0
    lead = m['prismatic']['lead_mm']
    with open(a.state) as f:
        text = f.read()
    d = yaml.safe_load(text)
    st = d['prismatic'][a.joint]
    if not st.get('homed'):
        sys.exit('%s is UNHOMED: zero it first (novactl prismatic-zero %s)' % (a.joint, a.joint))

    def mm(zero):
        return sign * (st['theta_abs'] - zero) / (2 * math.pi) * lead

    before = mm(st['zero_theta'])
    new_zero = st['zero_theta'] + sign * a.mm / lead * 2 * math.pi
    after = mm(new_zero)
    shutil.copy(a.state, a.state + '.before_trim')
    st['zero_theta'] = new_zero
    with open(a.state, 'w') as f:
        f.write('# NOVA prismatic (leadscrew) positions. Written automatically - do not edit while running.\n'
                '# theta_abs: multi-turn motor angle [rad]; zero_theta: angle at 0 mm.\n')
        yaml.safe_dump(d, f, default_flow_style=None, sort_keys=True)
    print('%s: 0 mm moved %+.2f mm (%s). It now reads %.2f mm (was %.2f).'
          % (a.joint, a.mm, 'shorter' if a.mm < 0 else 'longer', after, before))
    print('Backup: %s.before_trim. Start the node; "go to 0" now uses the new point.' % a.state)


if __name__ == '__main__':
    main()
