#!/usr/bin/env python3
"""Simple mover: type a joint and an angle, the leg goes there slowly.

Step 1, make the configs once (and again after every edit of nova_robot.yaml):
    python3 ~/jp_ws/tools/move.py make-config [--leadscrews]
  -> ~/jp_ws/state/move_<level>.yaml for the levels below: right hip + knee, plus the two right
     leadscrews with --leadscrews; everything else unpowered
Step 2, start the node with one level:
    ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_medium.yaml
Step 3:
    python3 ~/jp_ws/tools/move.py [--speed 10]     (deg/s; never faster than the level allows)

Commands (angles in DEGREES, 0 = the calibrated zero pose; leadscrews in MM, 0 = retracted):
    knee -10            move right_knee_pitch to -10 deg (any unique part of the name works)
    hip_yaw 5           ...
    upper 5             right upper leadscrew to 5 mm (the node sets its speed, 1 mm/s near the ends)
    lower 5             right lower leadscrew to 5 mm
    all 0               EVERY joint back to 0, leadscrews too (all 10 = joints 10 deg, leadscrews 10 mm)
    home                every joint to its DEFAULT pose (the policy's start pose: knee -17 deg...)
    grow 40 50          BOTH leadscrews to 40 mm together at 50 % of the top leadscrew speed of the
                        running config (100 = fastest). Smooth: speeds up, cruises, slows down;
                        both arrive together, never past the target.
    show                print positions / torques
    off                 motors soft, then off (support the leg first)
    q / Ctrl+C          same as off
It publishes on /nova/actions (nova_msgs/Actions) at 50 Hz; the node's own limits, rate limit and
torque caps still apply. If this script dies, the node goes to DAMP after the action timeout.
"""
import argparse
import importlib.machinery
import json
import math
import os
import sys
import threading
import time

import yaml

GROW_ACCEL = 60.0   # mm/s^2 for 'grow': 0 -> 30 mm/s in 0.5 s, and the same to stop

# Which instance the tools talk to (the same tools serve the lower body and the upper body):
#   NOVA_NS      ROS namespace of the node            (default /nova = lower body)
#   NOVA_CONFIG  that instance's full robot config    (default: the lower body's nova_robot.yaml)
#   NOVA_STATE   where bench configs / readings go    (default ~/jp_ws/state)
# e.g. on the upper-body Pi:  export NOVA_NS=/nova/upper NOVA_CONFIG=~/jp_ws/src/nova_control/config/upper_body.yaml
NS = '/' + os.environ.get('NOVA_NS', '/nova').strip('/')
MAIN = os.path.expanduser(os.environ.get('NOVA_CONFIG', os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'src', 'nova_control', 'config', 'nova_robot.yaml')))
STATE = os.path.expanduser(os.environ.get('NOVA_STATE', '~/jp_ws/state'))
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def repo_path(path):
    """A config path like ~/jp_ws/calibration/x.yaml; if this machine has no ~/jp_ws (CI, a checkout
    elsewhere), the same file inside this repository. On the robot both are the same file."""
    full = os.path.expanduser(path)
    if not os.path.exists(full) and path.startswith('~/jp_ws/'):
        alt = os.path.join(REPO, path[len('~/jp_ws/'):])
        if os.path.exists(alt):
            return alt
    return full


def topic(name):
    """'observations' -> '/nova/observations' (or '/nova/upper/observations' ...)"""
    return NS + '/' + name


def diag_name():
    """the node's controller status name in /diagnostics (it carries the config hash)"""
    return NS.strip('/') + '/controller'
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # works from any checkout (CI)
DESCRIPTION = os.path.join(REPO, 'src', 'nova_ros2_control', 'scripts', 'nova_description')

# ------------------------------------------------------------------ levels (edit here)
# torque: cap written into each motor (N*m), never above nova_robot.yaml
# kp: stiffness multiplier vs nova_robot.yaml (kd grows with sqrt(kp) so damping stays similar).
#     nova_robot.yaml now has the SIM gains (kp 75 hip pitch / knee), stiff enough to hold the leg,
#     so every level uses them unchanged (1.0); the levels differ in torque cap and speed.
# rate: fastest a target may move (rad/s); lag: tracking error that faults to DAMP (rad);
# vel: joint speed that faults to DAMP (rad/s)
# screw_torque / screw_speed: leadscrew motor torque cap (N*m) and top speed (mm/s).
#     8 mm lead: 1 N*m on the screw is up to ~785 N of push (less after screw friction), so the
#     weak level starts very low. Told to move but not moving for 1 s -> stall fault -> DAMP.
# screw_kd: leadscrew motor speed-loop gain (N*m per rad/s, RS00 max 5). The push when stuck is
#     kd * commanded speed, so with kd 1 it never reached the torque cap near a target (bench
#     2026-11-23: stalled at 0.80 Nm with a 1.0 Nm cap). Higher kd -> the cap is the real limit.
# torque: per joint KIND (the name without the side prefix). A joint not listed (e.g. an arm joint)
#     gets `frac` of its cap in the full config - so the levels work for any limb.
# ankle_torque: cap per ANKLE motor (RS02, full 17 N*m) with make-config --ankle (~2.4x at the foot).
LEVELS = {
    'weak':   dict(torque={'hip_pitch': 12, 'hip_roll': 12, 'hip_yaw': 5, 'knee_pitch': 8}, ankle_torque=3, frac=0.10,
                   kp=1.0, rate=0.2, lag=0.35, vel=1.5, screw_torque=1.2, screw_speed=5.0, screw_kd=3.0),
    'medium': dict(torque={'hip_pitch': 22, 'hip_roll': 15, 'hip_yaw': 7, 'knee_pitch': 22}, ankle_torque=6, frac=0.20,
                   kp=1.0, rate=0.8, lag=0.40, vel=2.5, screw_torque=1.5, screw_speed=15.0, screw_kd=4.0),
    'strong': dict(torque={'hip_pitch': 40, 'hip_roll': 20, 'hip_yaw': 11, 'knee_pitch': 40}, ankle_torque=10, frac=0.33,
                   kp=1.0, rate=1.5, lag=0.45, vel=4.0, screw_torque=2.0, screw_speed=30.0, screw_kd=5.0),
    # 'policy': the FINAL node's behaviour (targets straight to the PD like the sim + soft stop +
    # limit brake; no ramp, no lag fault) at the strong level's torque caps. For tools that send
    # SMOOTH policy-like trajectories (traj_test.py, characterize.py). move.py / bench_check.py
    # refuse it: their step targets would hit the PD as steps.
    'policy': dict(torque={'hip_pitch': 40, 'hip_roll': 20, 'hip_yaw': 11, 'knee_pitch': 40}, ankle_torque=10, frac=0.33,
                   kp=1.0, rate=3.0, lag=0.45, vel=6.0, screw_torque=2.0, screw_speed=30.0, screw_kd=5.0,
                   passthrough=True),
}


def make_config(level, leg='right', leadscrews=False, ankle=False):
    """leg = the motor-name prefix to power (right / left, or e.g. right_arm ... for other limbs)."""
    L = LEVELS[level]
    with open(MAIN) as f:
        c = json.loads(json.dumps(yaml.safe_load(f)))  # json round trip: anchors become copies
    c['safety'].update(action_timeout_ms=150, on_action_timeout='damp', soft_start_s=6.0,
                       joint_velocity_limit=L['vel'], auto_revive=False,
                       policy_targets='passthrough' if L.get('passthrough') else 'limited')
    # bench: clamped + ramped targets (the policy level: like the final robot)
    for name, m in c['motors'].items():
        j = name.split('_', 1)[1]
        if leadscrews and m['role'] == 'prismatic' and name.startswith(leg + '_'):
            m['torque_limit'] = min(m['torque_limit'], L['screw_torque'])
            pr = m['prismatic']
            pr['max_speed_mm_s'] = min(pr['max_speed_mm_s'], L['screw_speed'])
            pr['slow_speed_mm_s'] = min(pr['slow_speed_mm_s'], pr['max_speed_mm_s'])
            pr['kd'] = max(pr['kd'], L['screw_kd'])
            # measured outside [min - this, max + this] -> fault. Wider than nova_robot.yaml (1.5 mm)
            # so a screw that ended up a few mm below 0 can be driven back; JP's zero is ~10 mm
            # from the hardware, so -5 mm still leaves ~5 mm.
            pr['hard_limit_margin_mm'] = max(pr['hard_limit_margin_mm'], 5.0)
            continue
        if ankle and m['role'] == 'ankle' and name.startswith(leg + '_'):
            m['enabled'] = True
            m['torque_limit'] = min(m['torque_limit'], L['ankle_torque'])
            continue
        if m['role'] != 'revolute' or not name.startswith(leg + '_'):
            m['enabled'] = False
            continue
        kind = name[len(leg) + 1:]
        jt = m['joint']
        m['torque_limit'] = min(m['torque_limit'], L['torque'].get(kind, round(L['frac'] * m['torque_limit'], 1)))
        jt['kp'] = jt['kp'] * L['kp']
        jt['kd'] = jt['kd'] * math.sqrt(L['kp'])
        jt['max_rate'] = min(jt['max_rate'], L['rate'])
        jt['max_tracking_error'] = min(jt.get('max_tracking_error') or 9, L['lag'])
    if ankle:   # the ankle's pitch/roll joints: the level's speed and lag fault
        for an, ac in c['ankles'].items():
            if not an.startswith(leg + '_'):
                continue
            for key in ('pitch', 'roll'):
                jt = ac[key]
                jt['max_rate'] = min(jt['max_rate'], L['rate'])
                jt['max_tracking_error'] = min(jt.get('max_tracking_error') or 9, L['lag'])
    c['robot']['full_strength'] = False   # bench config: torque-limited
    for key in [k for k in c if k.startswith('x-')]:
        del c[key]
    path = os.path.join(STATE, 'move_%s.yaml' % level)
    os.makedirs(STATE, exist_ok=True)
    with open(path, 'w') as f:
        f.write('# GENERATED by tools/move.py make-config (level %s) from nova_robot.yaml. Do not edit.\n' % level)
        yaml.safe_dump(c, f, sort_keys=False)
    return path, c


def is_passthrough(path):
    """True if that config sends policy targets straight to the PD (no ramp)."""
    with open(path) as f:
        return (yaml.safe_load(f).get('safety') or {}).get('policy_targets', 'limited') == 'passthrough'


def fnv1a(path):
    h = 1469598103934665603
    with open(path, 'rb') as f:
        for b in f.read():
            h = ((h ^ b) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return '%016x' % h


def find_config(hash_):
    """The config file the node is running (matched by hash), or None."""
    cands = [os.path.join(STATE, 'move_%s.yaml' % lv) for lv in LEVELS] + [os.path.join(STATE, 'weak_test.yaml'), os.path.join(STATE, 'ankle_test.yaml'), MAIN]
    for p in cands:
        if os.path.exists(p) and fnv1a(p) == hash_:
            return p
    return None


DEFAULTS = {}   # joint -> default pose (rad / mm), filled by joint_limits()


def joint_limits(path):
    """{joint: (lo, hi, max_rate)} exactly as the node clamps (same code as nova_description).
    Revolute in rad, rad/s; prismatic in mm, mm/s (names ending in _prismatic)."""
    desc = importlib.machinery.SourceFileLoader('nova_description', DESCRIPTION).load_module()
    with open(path) as f:
        c = yaml.safe_load(f)
    out = {}
    for name, m in c['motors'].items():
        if m['role'] == 'revolute' and m.get('enabled') is not False:
            lo, hi = desc.revolute_limits(c, name)
            out[name] = (lo, hi, m['joint']['max_rate'])
            DEFAULTS[name] = m['joint'].get('default', 0.0)
        elif m['role'] == 'prismatic' and m.get('enabled') is not False:
            pr = m['prismatic']
            out[name] = (pr['min_mm'] + pr['target_margin_mm'], pr['max_mm'] - pr['target_margin_mm'],
                         pr['max_speed_mm_s'])
            DEFAULTS[name] = pr.get('default_mm', pr['min_mm'])
    for an, ac in (c.get('ankles') or {}).items():
        ms = [c['motors'][ac[k]] for k in ('motor_left', 'motor_right')]
        if any(m.get('enabled') is False for m in ms):
            continue
        lim = ankle_limits(c, an)
        for key in ('pitch', 'roll'):
            out[ac[key + '_joint']] = lim[key] + (ac[key]['max_rate'],)
            DEFAULTS[ac[key + '_joint']] = ac[key].get('default', 0.0)
    return out


def ankle_limits(c, ankle):
    """Like the node (controller.cpp applyMeasuredRanges), linear model: per-motor limits
    (signed rad from flat: measured range minus ankle_margin) and how far pitch / roll each reach
    alone inside the config box. Returns dict(pitch=(lo, hi), roll=(lo, hi), A=2x2, mlo, mhi or None)."""
    ac = c['ankles'][ankle]
    box = {k: (ac[k]['min'], ac[k]['max']) for k in ('pitch', 'roll')}
    lin = ac.get('linear') or {}
    A = [[lin.get('left_pitch', 2.16), lin.get('left_roll', 2.13)],
         [lin.get('right_pitch', 2.16), lin.get('right_roll', -2.13)]]
    out = dict(pitch=box['pitch'], roll=box['roll'], A=A, mlo=None, mhi=None)
    ranges = c.get('measured_ranges_deg') or {}
    try:
        with open(repo_path(c['robot']['calibration_file'])) as f:
            zeros = (yaml.safe_load(f) or {}).get('zero_offsets') or {}
    except OSError:
        return out
    margin = math.radians(ranges.get('ankle_margin', ranges.get('margin', 6.0)))
    mlo, mhi = [], []
    for k in ('motor_left', 'motor_right'):
        name = ac[k]
        m = c['motors'][name]
        if not ranges.get(name) or zeros.get(name) is None or ac.get('model', 'linear') != 'linear':
            return out
        lo, hi = sorted(math.radians(x) for x in ranges[name])
        z = (lo + hi) / 2 + math.remainder(zeros[name] - (lo + hi) / 2, 2 * math.pi)
        lo, hi = lo + margin - z, hi - margin - z
        if m['positive_direction'] != c['robot']['motor_native_positive']:
            lo, hi = -hi, -lo
        mlo.append(lo)
        mhi.append(hi)

    def fits(p, r):
        return all(mlo[i] <= A[i][0] * p + A[i][1] * r <= mhi[i] for i in range(2))

    def reach(pitch, limit):
        best = 0.0
        for i in range(1, 2001):
            v = limit * i / 2000
            if not (fits(v, 0.0) if pitch else fits(0.0, v)):
                break
            best = v
        return best
    out.update(pitch=(reach(True, box['pitch'][0]), reach(True, box['pitch'][1])),
               roll=(reach(False, box['roll'][0]), reach(False, box['roll'][1])), mlo=mlo, mhi=mhi)
    return out


def is_screw(name):
    return name.endswith('_prismatic')


def grow_profile(dist, v, a):
    """Trapezoid: accelerate at a, cruise at v, decelerate at a. Returns (s(t) in 0..1, duration)."""
    if dist >= v * v / a:
        ta = v / a
        dur = dist / v + ta
    else:                     # too short to reach v: triangle
        ta = math.sqrt(dist / a)
        v = a * ta
        dur = 2 * ta

    def s(t):
        if t <= 0:
            return 0.0
        if t >= dur:
            return 1.0
        if t < ta:
            p = 0.5 * a * t * t
        elif t > dur - ta:
            p = dist - 0.5 * a * (dur - t) ** 2
        else:
            p = 0.5 * a * ta * ta + v * (t - ta)
        return p / dist
    return s, dur




def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', choices=['make-config'], help='write the level configs')
    ap.add_argument('--speed', type=float, default=10.0, help='deg/s (rotary joints)')
    ap.add_argument('--leadscrews', action='store_true', help='make-config: also power the leadscrews of that side')
    ap.add_argument('--ankle', action='store_true', help='make-config: also power the ankle of that side (2 motors)')
    ap.add_argument('--side', default='right', help='make-config: motor-name prefix to power (default right)')
    ap.add_argument('--stale-ok', action='store_true',
                    help='run even if nova_robot.yaml changed after make-config (only to undo a move made with the old config)')
    a = ap.parse_args()
    if a.cmd == 'make-config':
        for level in LEVELS:
            path, c = make_config(level, leg=a.side, leadscrews=a.leadscrews, ankle=a.ankle)
            print(path)
            for n, m in c['motors'].items():
                if m.get('enabled') is not False and m['role'] == 'prismatic':
                    pr = m['prismatic']
                    print('  %-24s torque %4.1f Nm  kd %.1f  max %.1f mm/s (%.1f near the ends)  travel %.1f..%.1f mm'
                          % (n, m['torque_limit'], pr['kd'], pr['max_speed_mm_s'], pr['slow_speed_mm_s'],
                             pr['min_mm'] + pr['target_margin_mm'], pr['max_mm'] - pr['target_margin_mm']))
                elif m.get('enabled') is not False and m['role'] == 'ankle':
                    print('  %-24s torque %4.1f Nm  (ankle motor)' % (n, m['torque_limit']))
                elif m.get('enabled') is not False:
                    j = m['joint']
                    print('  %-24s torque %4.1f Nm  kp %5.1f  kd %4.2f  max %3.0f deg/s  lag fault %2.0f deg'
                          % (n, m['torque_limit'], j['kp'], j['kd'], math.degrees(j['max_rate']),
                             math.degrees(j['max_tracking_error'])))
        print('start the node with one of them, e.g.\n  ros2 launch nova_control nova_control.launch.py '
              'config_file:=%s' % os.path.join(STATE, 'move_weak.yaml'))
        return

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from nova_msgs.msg import Actions, Observation
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_srvs.srv import Trigger

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)  # Ctrl+C -> our cleanup
    node = Node('nova_move')
    be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    lock = threading.Lock()
    st = {'t': 0.0, 'mode': '?', 'event': '', 'joints': {}}   # name -> (pos, effort, target, valid)

    def on_obs(msg):
        if msg.source != 'motors':
            return
        with lock:
            st['t'] = time.monotonic()
            st['mode'], st['event'] = msg.controller_mode, msg.last_event
            st['joints'] = {j.name: (j.position, j.effort, j.target, j.valid) for j in msg.joints}

    def on_diag(msg):
        for d in msg.status:
            if d.name != diag_name():      # another instance (upper / lower body) on the network
                continue
            for kv in d.values:
                if kv.key == 'config_hash':
                    st['hash'] = kv.value

    node.create_subscription(Observation, topic('observations'), on_obs, be)
    node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 10)
    pub = node.create_publisher(Actions, topic('actions'), be)
    cli = {n: node.create_client(Trigger, topic('control/') + n) for n in ('enable', 'arm', 'damp', 'disable')}
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    closing = threading.Event()

    def spin():
        while not closing.is_set():
            ex.spin_once(timeout_sec=0.05)

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()

    goal, cmd = {}, {}          # rad: where we want to go / what we send now (ramped)
    traj = {}                   # leadscrew -> (start, end, t0, profile) while a 'grow' runs
    sending = threading.Event()

    def publisher():            # 50 Hz: ramp cmd toward goal and publish
        last = time.monotonic()
        while not closing.is_set():
            time.sleep(0.02)
            now = time.monotonic()
            dt, last = now - last, now
            if not sending.is_set():
                continue
            with lock:
                for n in cmd:
                    if is_screw(n):
                        tr = traj.get(n)
                        if tr:                    # 'grow': follow the planned profile
                            start, end_, t0, prof = tr
                            s = prof(now - t0)
                            cmd[n] = start + (end_ - start) * s
                            if s >= 1.0:
                                del traj[n]
                        else:
                            cmd[n] = goal[n]      # the node's leadscrew loop sets the speed
                        continue
                    d = goal[n] - cmd[n]
                    cmd[n] += max(-speed * dt, min(speed * dt, d))
                names, pos = list(cmd), [float(cmd[n]) for n in cmd]
            m = Actions()
            m.header.stamp = node.get_clock().now().to_msg()
            m.name, m.position = names, pos
            pub.publish(m)

    threading.Thread(target=publisher, daemon=True).start()

    def call(name):
        if not cli[name].wait_for_service(timeout_sec=3):
            return False, name + ': service not available, is the node running?'
        f = cli[name].call_async(Trigger.Request())
        end = time.monotonic() + 5
        while not f.done() and time.monotonic() < end:
            time.sleep(0.01)
        return (f.result().success, f.result().message) if f.done() else (False, name + ': no answer')

    def snap():
        with lock:
            return st['t'], st['mode'], st['event'], dict(st['joints'])

    def wait_mode(modes, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            t, mode, *_ = snap()
            if time.monotonic() - t < 0.3 and mode in modes:
                return mode
            time.sleep(0.02)
        return snap()[1]

    def show():
        _, mode, ev, js = snap()
        print('mode %s  %s' % (mode, ev))
        for n in cmd:
            p, e, tg, _ = js[n]
            lo, hi, _ = limits[n]
            if is_screw(n):
                print('  %-24s now %+7.2f mm    goal %+7.2f   torque %+6.2f Nm   (limits %.1f..%.1f mm)'
                      % (n, p, goal[n], e, lo, hi))
                continue
            print('  %-20s now %+7.1f deg   goal %+7.1f   torque %+6.2f Nm   (limits %+.0f..%+.0f)'
                  % (n, math.degrees(p), math.degrees(goal[n]), e, math.degrees(lo), math.degrees(hi)))

    def off():
        input('SUPPORT THE LEG, then press Enter: motors go soft, then off...')
        print(call('damp')[1])
        sending.clear()
        time.sleep(0.5)
        print(call('disable')[1])

    try:
        end = time.monotonic() + 5
        while time.monotonic() < end and not snap()[0]:
            time.sleep(0.05)
        t, mode, ev, js = snap()
        if not t:
            sys.exit('no /nova/observations: is the node running?')
        while time.monotonic() < end + 3 and 'hash' not in st:
            time.sleep(0.05)
        cfg = find_config(st.get('hash', ''))
        if not cfg:
            sys.exit('the node runs a config I do not know (or it changed since).\n'
                     '  python3 ~/jp_ws/tools/move.py make-config   then restart the node with a move_*.yaml')
        if cfg == MAIN:
            sys.exit('the node runs the FULL robot config: use a move_*.yaml level for this tool')
        if is_passthrough(cfg):
            sys.exit('%s sends targets straight to the PD (no ramp): typed positions would be STEPS.\n'
                     'Use move_weak/medium/strong.yaml for move.py (policy level: traj_test.py, characterize.py)'
                     % os.path.basename(cfg))
        if os.path.getmtime(MAIN) > os.path.getmtime(cfg):
            if not a.stale_ok:
                sys.exit('REFUSED: nova_robot.yaml was changed AFTER %s was generated, so the node runs OLD\n'
                         'settings (directions, limits...). Stop the node, then:\n'
                         '  python3 ~/jp_ws/tools/move.py make-config [--leadscrews]\n'
                         'and start the node again.' % os.path.basename(cfg))
            print('WARNING: running OLD settings from %s (--stale-ok)' % os.path.basename(cfg))
        limits = joint_limits(cfg)
        speed = math.radians(max(a.speed, 0.5))
        fastest = min(r for n, (_, _, r) in limits.items() if not is_screw(n))
        if speed > fastest:
            print('speed capped to %.0f deg/s by this level' % math.degrees(fastest))
            speed = fastest
        print('config: %s' % cfg)
        if mode not in ('DISABLED', 'STANDBY', 'ACTIVE'):
            sys.exit('node is in %s (%s): run  novactl disable  first' % (mode, ev))
        print('node is %s. Leg supported, e-stop in hand.' % mode)
        for n in sorted(limits, key=lambda n: (is_screw(n), n)):
            if n in js:
                p, _, _, v = js[n]
                if not v:
                    print('  %-24s  no position (UNHOMED / offline)' % n)
                elif is_screw(n):
                    print('  %-24s %+7.2f mm   (startup takes it to %.1f mm)' % (n, p, DEFAULTS.get(n, 0.0)))
                else:
                    print('  %-24s %+7.1f deg  (startup takes it to %+.1f deg)'
                          % (n, math.degrees(p), math.degrees(DEFAULTS.get(n, 0.0))))
        if mode != 'ACTIVE':
            if input('Type  yes  to power the motors (they go slowly to the DEFAULT pose above): ').strip() != 'yes':
                sys.exit('not started')
        if mode == 'DISABLED':
            ok, text = call('enable')
            print(text)
            if ok:  # the soft start can be long when a joint starts far from 0 (max 5.7 deg/s)
                print('soft start: every joint goes slowly to its default pose (%s)' % snap()[2])
            if not ok or wait_mode(('STANDBY', 'DAMP', 'DISABLED'), 180) != 'STANDBY':
                sys.exit('did not reach STANDBY: %s' % snap()[2])
        _, mode, _, js = snap()
        # the joints the node actually controls: valid position and a finite target
        with lock:
            for n, (p, e, tg, v) in js.items():
                if v and math.isfinite(tg) and n in limits:
                    goal[n] = cmd[n] = tg
                elif is_screw(n) and n in limits and v and math.isfinite(p):
                    lo, hi, _ = limits[n]          # where the node is taking it (soft start: 0), else hold
                    goal[n] = cmd[n] = tg if math.isfinite(tg) else min(max(p, lo), hi)
        if not cmd:
            sys.exit('no controllable joints')
        sending.set()
        if mode != 'ACTIVE':
            ok, text = call('arm')
            print(text)
            if not ok or wait_mode(('ACTIVE',), 3) != 'ACTIVE':
                sending.clear()
                sys.exit('not ACTIVE: %s' % snap()[2])
        time.sleep(0.5)                  # a homed leadscrew now shows a finite target
        js = snap()[3]
        for n in [n for n in cmd if is_screw(n)]:
            if not math.isfinite(js[n][2]):
                print('%s is UNHOMED: it will not move. Retract it fully, then (node running):\n'
                      '  novactl prismatic-zero %s' % (n, n))
                with lock:
                    del cmd[n], goal[n]
        for n in limits:
            if is_screw(n) and n not in cmd and n in js and not js[n][3]:
                print('%s: no position -> UNHOMED (or offline), it will not move. Retract it fully, then\n'
                      '  novactl prismatic-zero %s      (node running, motors may stay off)' % (n, n))
        print('ACTIVE. Joints: ' + ', '.join(cmd))
        print('type e.g.  knee -10   hip_yaw 5   upper 2   all 0   show   off')
        show()
        while True:
            t, mode, ev, _ = snap()
            if mode != 'ACTIVE':
                print('node left ACTIVE: %s (%s)' % (mode, ev))
                break
            line = input('> ').strip().split()
            if not line:
                continue
            if line[0] in ('q', 'quit', 'off', 'exit'):
                break
            if line[0] == 'show':
                show()
                continue
            if line[0] == 'home':  # the default (policy start) pose; leadscrews to their default
                line = ['__home__', '0']
            if line[0] == 'grow':
                screws = [n for n in cmd if is_screw(n)]
                try:
                    mm_goal, pct = float(line[1]), float(line[2])
                except (IndexError, ValueError):
                    print('usage: grow <mm> <percent>   e.g.  grow 40 50')
                    continue
                if not screws:
                    print('no leadscrew is powered (make-config --leadscrews, homed?)')
                    continue
                if not 0 < pct <= 100:
                    print('percent must be 1..100')
                    continue
                vtop = min(limits[n][2] for n in screws)       # the running config's cap
                v = vtop * pct / 100.0
                lo = max(limits[n][0] for n in screws)
                hi = min(limits[n][1] for n in screws)
                g = min(max(mm_goal, lo), hi)
                if g != mm_goal:
                    print('%.1f mm is outside the travel, going to %.1f mm' % (mm_goal, g))
                js = snap()[3]
                start = {n: js[n][0] for n in screws}
                dist = max(abs(g - start[n]) for n in screws)
                if dist < 0.05:
                    print('already there')
                    continue
                prof, dur = grow_profile(dist, v, GROW_ACCEL)
                t0 = time.monotonic()
                with lock:
                    for n in screws:
                        traj[n] = (start[n], g, t0, prof)
                        goal[n] = g
                print('grow both to %.1f mm at %.0f %% = %.1f mm/s (top %.0f mm/s): ~%.1f s (Ctrl+C = stop)'
                      % (g, pct, v, vtop, dur))
                end = t0 + dur + 4.0      # + the node's last-mm approach (2 mm/s near the ends)
                while time.monotonic() < end and snap()[1] == 'ACTIVE':
                    js = snap()[3]
                    if not traj and all(abs(g - js[n][0]) <= 0.3 for n in screws):
                        break
                    time.sleep(0.05)
                took = time.monotonic() - t0
                show()
                print('took %.1f s' % took)
                continue
            if len(line) != 2:
                print('usage: <joint> <deg>   e.g.  knee -10')
                continue
            try:
                deg = float(line[1])
            except ValueError:
                print('not a number: ' + line[1])
                continue
            names = list(cmd) if line[0] in ('all', '__home__') else [n for n in cmd if line[0] in n]
            if not names or (line[0] not in ('all', '__home__') and len(names) > 1):
                print('which joint? ' + ', '.join(names or cmd))
                continue
            with lock:
                for n in names:
                    lo, hi, _ = limits[n]
                    want = deg if is_screw(n) else math.radians(deg)
                    if line[0] == '__home__':
                        want = DEFAULTS.get(n, 0.0)
                    g = min(max(want, lo), hi)
                    if g != want:
                        unit = ' mm' if is_screw(n) else ' deg'
                        print('%s: %+.1f%s is outside its limits, going to %+.1f%s'
                              % (n, deg, unit, g if is_screw(n) else math.degrees(g), unit))
                    goal[n] = g
            # wait until there (or timeout), then report
            screws = [n for n in names if is_screw(n)]
            rot = [n for n in names if not is_screw(n)]
            js = snap()[3]
            t_screw = max([abs(goal[n] - js[n][0]) / limits[n][2] + 3.0 for n in screws] or [0])  # +slow zone
            t_rot = max([abs(goal[n] - cmd[n]) / speed for n in rot] or [0])
            end = time.monotonic() + 3 + max(t_screw, t_rot)
            if screws:
                print('moving %s ... (Ctrl+C = stop)' % ', '.join(screws + rot))

            def arrived():
                js = snap()[3]
                return (all(abs(goal[n] - cmd[n]) <= 1e-4 for n in rot) and
                        all(abs(goal[n] - js[n][0]) <= 0.3 for n in screws))
            while time.monotonic() < end and snap()[1] == 'ACTIVE' and not arrived():
                time.sleep(0.05)
            time.sleep(0.5)
            show()
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        if snap()[1] in ('ACTIVE', 'STANDBY', 'DAMP'):
            try:
                off()
            except (KeyboardInterrupt, EOFError):
                print(call('damp')[1])
                sending.clear()
        closing.set()
        spinner.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
