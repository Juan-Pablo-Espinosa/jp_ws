#!/usr/bin/env python3
"""Showcase for photos / video: the right leg "walks" in the air, grows, and shows its range.

Plays the policy's role (50 Hz actions on /nova/actions) with smooth, pre-checked trajectories.
The leg HANGS FREE: nothing touches the ground, it only looks like walking.

Step 1, make the configs with the leadscrews AND the ankle powered:
    python3 ~/jp_ws/tools/move.py make-config --leadscrews --ankle
Step 2, start the node with a level (policy = the final node at the strong torque caps: the
fastest, smoothest show; strong / medium run the same show slower):
    ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_policy.yaml
Step 3:
    python3 ~/jp_ws/tools/showcase.py [--size 0.6] [--grow 85] [--hold 1] [--parts grow,walk,walkgrow,poses]

Parts (in this order; --parts picks some):
    grow       both leadscrews out to --grow mm together, hold, back in
    walk       stepping in the air: hip swings, knee lifts in swing, toes up in swing / down in
               stance, a little hip sway. Eases in and out.
    walkgrow   walking while the leg grows and shrinks again
    poses      photo poses (held --hold s): high knee, karate kick, arabesque, flamingo, side lift,
               hurdle, figure 4, hip twist, leg circles, tall (leg out + grow to the max), foot
               wave, ankle circles, march
Speeds: every joint stays under 80 % of the level's ramp and 50 % of its over-speed fault; the
step period stretches automatically on slower levels (printed before you start). Every target
is checked against the node's limits (ankle: per motor) before anything moves.
--dry-run --config <yaml> prints the plan and checks it without a node.
Ctrl+C = stop: the leg holds, you support it, motors go soft, then off.
"""
import argparse
import datetime
import math
import os
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

GROW_MAX = 85.0      # mm: the HARDWARE cap (nova_robot.yaml max_mm). NEVER raise. Fully out (JP 2026-12-06);
                     # the node also clamps to its own travel and slows to 2 mm/s in the last 3 mm.
MARGIN = 0.08        # rad kept clear of every revolute limit by the planned targets
VEL_RAMP = 0.8       # fraction of the level's max_rate
VEL_FAULT = 0.5      # fraction of joint_velocity_limit (the over-speed fault), ramped levels
VEL_FAULT_PASS = 0.55  # same, policy level (no ramp there): 6 rad/s fault -> 3.3 rad/s.
                       # The real knee did 3.1 rad/s on move_policy.yaml (traj_test 2026-12-03).
SCREW_V = 0.6        # fraction of the leadscrew top speed
DT = 0.02            # 50 Hz like the policy


# ---------------------------------------------------------------------------------- planning
def names(side='right'):
    return dict(H=side + '_hip_pitch', R=side + '_hip_roll', Y=side + '_hip_yaw', K=side + '_knee_pitch',
                AP=side + '_ankle_pitch', AR=side + '_ankle_roll',
                SU=side + '_upperleg_prismatic', SL=side + '_lowerleg_prismatic')


def vel_caps(limits, vel_limit, passthrough=False):
    """{joint: speed the plan may use}: rad/s for joints, mm/s for leadscrews."""
    out = {}
    for n, (lo, hi, rate) in limits.items():
        if n.endswith('_prismatic'):
            out[n] = SCREW_V * rate
        elif passthrough and vel_limit > 0:
            out[n] = VEL_FAULT_PASS * vel_limit
        else:
            out[n] = min(VEL_RAMP * rate, VEL_FAULT * vel_limit) if vel_limit > 0 else VEL_RAMP * rate
    return out


def smooth(x):
    """min-jerk 0..1 (zero speed and acceleration at both ends); peak slope 1.875."""
    x = min(max(x, 0.0), 1.0)
    return x * x * x * (10 - 15 * x + 6 * x * x)


SWING = 0.6          # fraction of the step the foot is in the air (knee bent)


def swing_bump(ph):
    """0 at phase 0 and SWING, 1 in the middle of the swing, 0 in stance (C1)."""
    return math.sin(math.pi * ph / SWING) ** 2 if ph < SWING else 0.0


def stance_bump(ph):
    return math.sin(math.pi * (ph - SWING) / (1 - SWING)) ** 2 if ph >= SWING else 0.0


class Seg:
    def __init__(self, label, dur, fn):
        self.label, self.dur, self.fn = label, dur, fn


def build_show(limits, defaults, caps, ank, start, size=1.0, grow=GROW_MAX, parts=None, period=1.2, hold=1.0):
    """Returns (segments, info). limits {joint: (lo, hi, rate)}, defaults {joint: pose}, caps from
    vel_caps, ank = move.ankle_limits(...) or None, start = {joint: current target}.
    Every segment's fn(t) -> {joint: target} for the joints the plan drives; it starts where the
    previous one ended."""
    J = names()
    parts = [('poses' if p == 'tricks' else p) for p in (parts or ['grow', 'walk', 'walkgrow', 'poses'])]
    have = {k: n for k, n in J.items() if n in limits}
    screws = [have[k] for k in ('SU', 'SL') if k in have]
    revs = [n for k, n in have.items() if k not in ('SU', 'SL')]
    info = {'notes': []}

    def clip(n, x):
        lo, hi, _ = limits[n]
        if n.endswith('_prismatic'):
            return min(max(x, lo), min(hi, GROW_MAX))
        return min(max(x, lo + MARGIN), hi - MARGIN)

    def ankle_ok(p, r, shrink=0.05):
        if not ank or ank.get('mlo') is None:
            return True
        A, lo, hi = ank['A'], ank['mlo'], ank['mhi']
        return all(lo[i] + shrink <= A[i][0] * p + A[i][1] * r <= hi[i] - shrink for i in range(2))

    def pose(**kw):
        """full target dict: base pose + overrides (keys H, R, Y, K, AP, AR, SU, SL)."""
        out = dict(base)
        for k, v in kw.items():
            if k in have:
                out[have[k]] = clip(have[k], v)
        return out

    # base pose for the show: the policy's default pose, knee a little bent, foot near flat
    base = {n: clip(n, defaults.get(n, 0.0)) for n in revs}
    for n in screws:
        base[n] = clip(n, 0.0)
    if 'K' in have:
        base[have['K']] = clip(have['K'], -0.25)
    if 'AP' in have:
        base[have['AP']] = clip(have['AP'], 0.05)
    if 'AR' in have:
        base[have['AR']] = 0.0
    G = min(max(grow, 0.0), GROW_MAX)
    if screws:
        G = min(G, *(limits[n][1] for n in screws))

    segs = []

    def move_to(label, target, hold=0.4, tmin=0.6):
        """min-jerk from the end of the last segment to target (dict), then hold."""
        a = end_of_plan()
        b = dict(a)
        b.update(target)
        dur = tmin
        for n in b:
            d = abs(b[n] - a.get(n, b[n]))
            if d > 0:
                dur = max(dur, 1.875 * d / caps[n] * 1.05)
        segs.append(Seg(label, dur, lambda t, a=a, b=b, dur=dur:
                        {n: a.get(n, b[n]) + (b[n] - a.get(n, b[n])) * smooth(t / dur) for n in b}))
        if hold > 0:
            segs.append(Seg(label, hold, lambda t, b=b: dict(b)))

    def end_of_plan():
        if not segs:
            return dict(start)
        return segs[-1].fn(segs[-1].dur)

    # --- gait (amplitudes x size); the period stretches until every joint is under its cap
    g = dict(H=0.55, K=1.00, AP_up=0.30, AP_down=0.18, R=0.10, Y=0.08, AR=0.06)   # exaggerated (JP)
    g = {k: v * size for k, v in g.items()}

    def gait(t, T, cycles, ease, screw_fn=None):
        ph = (t / T) % 1.0
        e = min(smooth(t / ease), smooth((cycles * T - t) / ease))
        out = dict(base)
        s, c = math.sin(2 * math.pi * ph), math.cos(2 * math.pi * ph)
        if 'H' in have:
            out[have['H']] = base[have['H']] + e * g['H'] * c          # + = back: phase 0 back, 0.5 front
        if 'K' in have:
            out[have['K']] = base[have['K']] - e * g['K'] * swing_bump(ph)   # bends (more negative) in swing
        if 'AP' in have:
            out[have['AP']] = base[have['AP']] + e * (-g['AP_up'] * swing_bump(ph) + g['AP_down'] * stance_bump(ph))
        if 'R' in have:
            out[have['R']] = base[have['R']] + e * g['R'] * s
        if 'Y' in have:
            out[have['Y']] = base[have['Y']] + e * g['Y'] * s
        if 'AR' in have:
            out[have['AR']] = base[have['AR']] - e * g['AR'] * s
        if screw_fn:
            for n in screws:
                out[n] = screw_fn(t)
        return out

    def peak_speed(fn, dur, joints):
        worst = 0.0
        prev = fn(0.0)
        k = int(dur / 0.005)
        for i in range(1, k + 1):
            cur = fn(i * 0.005)
            for n in joints:
                worst = max(worst, abs(cur[n] - prev[n]) / 0.005 / caps[n])
            prev = cur
        return worst    # 1.0 = exactly at the cap

    def fit_period(cycles, ease_cycles, screw_fn_of_T=None):
        T = period
        for _ in range(60):
            sf = screw_fn_of_T(T) if screw_fn_of_T else None
            fn = (lambda t, T=T, sf=sf: gait(t, T, cycles, ease_cycles * T, sf))
            r = peak_speed(fn, cycles * T, list(base))
            if r <= 0.97:
                return T
            T *= max(1.05, r * 1.02)
        raise ValueError('cannot fit the gait under the speed caps')

    # ---- the show
    move_to('start pose', base, hold=1.0, tmin=3.0)

    if 'grow' in parts and screws and G > 1.0:
        move_to('grow', {n: G for n in screws}, hold=1.5, tmin=1.0)
        move_to('shrink', {n: base[n] for n in screws}, hold=1.0, tmin=1.0)

    if 'walk' in parts:
        cycles = 8
        T = fit_period(cycles, 1.5)
        info['period'] = T
        segs.append(Seg('walk', cycles * T, lambda t, T=T, c=cycles: gait(t, T, c, 1.5 * T)))
        segs.append(Seg('walk', 0.8, lambda t: dict(base)))

    if 'walkgrow' in parts and screws and G > 1.0:
        cycles = 10

        def screw_fn_of_T(T):
            up0, up1, dn0, dn1 = 1.5 * T, 4.0 * T, 6.5 * T, 9.0 * T

            def f(t):
                return base[screws[0]] + (G - base[screws[0]]) * (smooth((t - up0) / (up1 - up0))
                                                                  - smooth((t - dn0) / (dn1 - dn0)))
            return f
        T = fit_period(cycles, 1.5, screw_fn_of_T)
        info['period_walkgrow'] = T
        segs.append(Seg('walk + grow', cycles * T,
                        lambda t, T=T, c=cycles, f=screw_fn_of_T(T): gait(t, T, c, 1.5 * T, f)))
        segs.append(Seg('walk + grow', 0.8, lambda t: dict(base)))

    if 'poses' in parts:
        z = size
        bh, bk = base.get(have.get('H'), 0.0), base.get(have.get('K'), 0.0)
        H0 = hold

        def circle(label, ka, kb, ca, cb, ra, rb, laps=2, extra=None):
            """laps circles each way in the (ka, kb) plane around (ca, cb), radii ra, rb."""
            if ka not in have or kb not in have:
                return
            v = min(caps[have[ka]], caps[have[kb]])
            Tc = max(2.0, 2 * math.pi * max(ra, rb) / (0.9 * v))
            fixed = pose(**(extra or {}))
            move_to(label, dict(fixed, **{have[ka]: clip(have[ka], ca + ra), have[kb]: clip(have[kb], cb)}), hold=0.3)
            for d in (+1, -1):
                segs.append(Seg(label, laps * Tc, lambda t, d=d, Tc=Tc, f=fixed: dict(
                    f, **{have[ka]: clip(have[ka], ca + ra * math.cos(2 * math.pi * t / Tc)),
                          have[kb]: clip(have[kb], cb + d * rb * math.sin(2 * math.pi * t / Tc))})))
            move_to(label, base, hold=0.3)

        for _ in range(2):
            move_to('high knee', pose(H=bh - 1.0 * z, K=bk - 1.3 * z, AP=-0.2 * z), hold=H0)
            move_to('high knee', base, hold=0.3)
        for _ in range(2):    # chamber, snap out, chamber, down
            move_to('karate kick', pose(H=bh - 1.0 * z, K=-1.5 * z, AP=-0.1 * z), hold=0.3)
            move_to('karate kick', pose(H=bh - 0.95 * z, K=-0.05, AP=0.3 * z), hold=H0)
            move_to('karate kick', pose(H=bh - 1.0 * z, K=-1.5 * z, AP=-0.1 * z), hold=0.2)
            move_to('karate kick', base, hold=0.3)
        move_to('arabesque', pose(H=bh + 0.7 * z, K=-0.05, AP=0.35 * z, R=-0.1 * z), hold=H0 * 1.5)
        move_to('arabesque', base, hold=0.3)
        move_to('flamingo', pose(H=bh - 0.5 * z, K=-1.6 * z, AP=-0.25 * z, R=-0.15 * z), hold=H0 * 1.5)
        move_to('flamingo', base, hold=0.3)
        move_to('side lift', pose(R=-0.7 * z, K=-0.15), hold=H0)          # - = outward (right leg)
        move_to('hurdle', pose(R=-0.6 * z, H=bh - 0.35 * z, K=-1.1 * z, AP=-0.15 * z), hold=H0)
        move_to('hurdle', base, hold=0.3)
        move_to('figure 4', pose(H=bh - 0.6 * z, K=-1.4 * z, R=-0.5 * z, Y=0.5 * z), hold=H0 * 1.5)
        move_to('figure 4', base, hold=0.3)
        move_to('hip twist', pose(Y=0.6 * z, K=-0.6 * z), hold=0.5)
        move_to('hip twist', pose(Y=-0.6 * z, K=-0.6 * z), hold=0.5)
        move_to('hip twist', base, hold=0.3)
        circle('leg circles', 'H', 'R', bh, -0.3 * z, 0.45 * z, 0.3 * z, extra=dict(K=-0.1))
        if screws and G > 1.0:     # reach up tall: leg out front, then grow to the max
            # toes UP while the leg is out front and grows: pointed toes brushed the floor (JP 2026-12-06)
            move_to('tall', pose(H=bh - 0.8 * z, K=-0.05, AP=-0.3 * z), hold=0.2)
            move_to('tall', dict(pose(H=bh - 0.8 * z, K=-0.05, AP=-0.3 * z), **{n: G for n in screws}), hold=H0 * 1.5)
            move_to('tall', dict(pose(H=bh + 0.5 * z, K=-0.05, AP=0.35 * z), **{n: G for n in screws}), hold=H0)
            move_to('tall', base, hold=0.3)
        if 'AP' in have:
            move_to('foot wave', pose(H=bh - 0.6 * z, K=-0.3), hold=0.2)
            for _ in range(4):
                move_to('foot wave', pose(H=bh - 0.6 * z, K=-0.3, AP=-0.2 * z), hold=0.0, tmin=0.3)
                move_to('foot wave', pose(H=bh - 0.6 * z, K=-0.3, AP=0.3 * z), hold=0.0, tmin=0.3)
            move_to('foot wave', base, hold=0.3)
        if 'AP' in have and 'AR' in have:
            rp, rr = 0.15 * z, 0.15 * z
            c0 = base[have['AP']]
            while not all(ankle_ok(c0 + rp * math.cos(q), rr * math.sin(q))
                          for q in [2 * math.pi * i / 72 for i in range(73)]):
                rp, rr = rp * 0.9, rr * 0.9
            circle('ankle circles', 'AP', 'AR', c0, 0.0, rp, rr)
        for _ in range(4):       # march out
            move_to('march', pose(H=bh - 0.9 * z, K=bk - 1.2 * z, AP=-0.15 * z), hold=0.1)
            move_to('march', base, hold=0.1)

    home = {n: clip(n, defaults.get(n, 0.0)) for n in revs}
    home.update({n: clip(n, defaults.get(n, 0.0)) for n in screws})
    move_to('home', home, hold=1.0, tmin=2.0)
    info['duration'] = sum(sg.dur for sg in segs)
    info['grow'] = G if screws else None
    return segs, info


def check_show(segs, limits, caps, ank, step=0.005):
    """Every target inside the node's limits (+ankle per motor), speeds under the caps, no jumps
    between segments. Returns a list of problems (empty = OK)."""
    bad = []
    prev, prev_label = None, None
    for sg in segs:
        k = max(1, int(sg.dur / step))
        for i in range(k + 1):
            t = sg.dur * i / k
            cur = sg.fn(t)
            for n, x in cur.items():
                lo, hi, _ = limits[n]
                tol = 1e-6
                if not (lo - tol <= x <= hi + tol) or (n.endswith('_prismatic') and x > GROW_MAX + tol):
                    bad.append('%s: %s target %.3f outside %.3f..%.3f at %.2f s' % (sg.label, n, x, lo, hi, t))
            if ank and ank.get('mlo') is not None:
                J = names()
                p, r = cur.get(J['AP']), cur.get(J['AR'])
                if p is not None and r is not None:
                    for m in range(2):
                        v = ank['A'][m][0] * p + ank['A'][m][1] * r
                        if not ank['mlo'][m] <= v <= ank['mhi'][m]:
                            bad.append('%s: ankle motor %d outside its range at %.2f s' % (sg.label, m, t))
            if prev is not None:
                for n in cur:
                    if n in prev:
                        jump = abs(cur[n] - prev[n])
                        if i == 0 and jump > 1e-6:
                            bad.append('%s -> %s: %s jumps by %.4f' % (prev_label, sg.label, n, jump))
                        elif i > 0 and jump / (sg.dur / k) > caps[n] * 1.0001:
                            bad.append('%s: %s at %.2f s moves %.2f/s (cap %.2f)' % (sg.label, n, t, jump / (sg.dur / k), caps[n]))
            prev, prev_label = cur, sg.label
            if len(bad) > 20:
                return bad
    return bad


# ---------------------------------------------------------------------------------- running
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--size', type=float, default=1.0, help='scale of every motion, 0.2..1 (first run: 0.5)')
    ap.add_argument('--grow', type=float, default=GROW_MAX, help='leadscrew mm for the grow parts (max %.0f)' % GROW_MAX)
    ap.add_argument('--period', type=float, default=1.2, help='step period s (stretched if the level is slower)')
    ap.add_argument('--parts', default='grow,walk,walkgrow,poses')
    ap.add_argument('--hold', type=float, default=1.0, help='seconds each photo pose is held (0.3..5)')
    ap.add_argument('--dry-run', action='store_true', help='plan + check only, no node (needs --config)')
    ap.add_argument('--config', help='--dry-run: the bench config to plan for (e.g. state/move_policy.yaml)')
    a = ap.parse_args()
    size = min(max(a.size, 0.2), 1.0)
    parts = [p.strip() for p in a.parts.split(',') if p.strip()]
    unknown = set(parts) - {'grow', 'walk', 'walkgrow', 'poses', 'tricks'}
    if unknown:
        sys.exit('unknown part(s): %s' % ', '.join(sorted(unknown)))
    if a.grow > GROW_MAX:
        print('--grow capped at %.0f mm' % GROW_MAX)

    import move as mv
    if a.dry_run:
        if not a.config:
            sys.exit('--dry-run needs --config <bench config>')
        path = os.path.expanduser(a.config)
        limits = mv.joint_limits(path)
        with open(path) as f:
            cfg = yaml.safe_load(f)
        start = dict(mv.DEFAULTS)
        link = None
    else:
        import nova_link as nl
        mv = nl.mv
        link = nl.Link('showcase')
        cfg, limits, path = link.cfg, link.limits, link.config
        js = link.snap()[3]
        start = None
    J = names()
    missing = [n for k, n in J.items() if n not in limits]
    if missing:
        msg = ('not powered in %s: %s\n  make the configs with  python3 tools/move.py make-config --leadscrews --ankle'
               % (os.path.basename(path), ', '.join(missing)))
        if any(not n.endswith(('_prismatic', '_ankle_pitch', '_ankle_roll')) for n in missing):
            if link:
                link.close()
            sys.exit(msg)
        print('NOTE ' + msg + '\n  (the show runs without them)')
    vel_limit = cfg['safety'].get('joint_velocity_limit', 0.0) or 0.0
    try:
        ank = mv.ankle_limits(cfg, 'right_ankle') if J['AP'] in limits else None
    except Exception:
        ank = None
    level = os.path.basename(path)
    passthrough = cfg['safety'].get('policy_targets') == 'passthrough'
    caps = vel_caps(limits, vel_limit, passthrough)

    def plan(start):
        segs, info = build_show(limits, mv.DEFAULTS, caps, ank, start, size, a.grow, parts, a.period,
                                min(max(a.hold, 0.3), 5.0))
        bad = check_show(segs, limits, caps, ank)
        return segs, info, bad

    if start is None:   # live: plan from the node's current targets (refined after enable below)
        start = {n: (js[n][2] if n in js and math.isfinite(js[n][2]) else mv.DEFAULTS.get(n, 0.0))
                 for n in limits if n in J.values()}
    segs, info, bad = plan(start)
    print('showcase on %s (%s targets): size %.0f %%, ~%.0f s' % (level, 'policy-like' if passthrough else 'ramped',
                                                                 100 * size, info['duration']))
    if 'period' in info or 'period_walkgrow' in info:
        T = info.get('period', info.get('period_walkgrow'))
        print('  step period %.2f s%s' % (T, '' if T <= a.period * 1.01 else
                                          '  (stretched from %.2f by the level\'s speed caps; move_policy.yaml is fastest)' % a.period))
    if info['grow']:
        print('  leadscrews out to %.0f mm' % info['grow'])
    order = []
    for sg in segs:
        if not order or order[-1] != sg.label:
            order.append(sg.label)
    print('  ' + ' -> '.join(order))
    if bad:
        print('PLAN CHECK FAILED (nothing moved):\n  ' + '\n  '.join(bad[:20]))
        if link:
            link.close()
        sys.exit(1)
    print('  plan checked: every target inside the node limits (ankle per motor), speeds under the caps')
    if a.dry_run:
        return

    print('\nLeg HANGING FREE, clear of the stand and of people (the thigh swings up to ~%.0f deg forward and ~%.0f deg back,\n'
          '%.0f deg out to the side). '
          'Ctrl+C = stop.' % (math.degrees(1.0 * size + 0.1), math.degrees(0.7 * size), math.degrees(0.7 * size)))
    ok, why = True, ''
    track = {}
    t_start = time.monotonic()
    try:
        input('Press Enter to start... ')
        link.start([n for n in limits if n in J.values()])
        js = link.snap()[3]
        start = {n: (js[n][2] if n in js and math.isfinite(js[n][2]) else mv.DEFAULTS.get(n, 0.0))
                 for n in limits if n in J.values()}
        segs, info, bad = plan(start)
        if bad:
            raise RuntimeError('plan check failed from the current pose: ' + bad[0])
        last = None
        for sg in segs:
            if sg.label != last:
                print('  ' + sg.label)
                last = sg.label
            t0 = time.monotonic()
            while True:
                t = time.monotonic() - t0
                tgt = sg.fn(min(t, sg.dur))
                link.set(tgt)
                _, mode, ev, js = link.snap()
                if mode != 'ACTIVE':
                    raise RuntimeError('node left ACTIVE (%s): %s' % (mode, ev))
                for n in tgt:
                    if n in js and math.isfinite(js[n][0]) and math.isfinite(js[n][2]):
                        e = abs(js[n][0] - js[n][2])
                        tr = track.setdefault(n, [0.0, 0.0])
                        tr[0] = max(tr[0], e)
                        tr[1] = max(tr[1], abs(js[n][1]))
                if t >= sg.dur:
                    break
                time.sleep(DT)
        print('done: home pose')
    except KeyboardInterrupt:
        ok, why = False, 'stopped by the operator'
        print('\n' + why + ' (the leg holds where it is)')
    except RuntimeError as e:
        ok, why = False, str(e)
        print('\nSTOPPED: %s' % e)
    finally:
        link.finish()
        link.close()
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    lines = ['SHOWCASE  %s  %s  size %.0f %%  %s  %.0f s' % (stamp, level, 100 * size,
                                                            'COMPLETED' if ok else 'STOPPED: ' + why,
                                                            time.monotonic() - t_start)]
    for n in sorted(track):
        unit, k = ('mm', 1.0) if n.endswith('_prismatic') else ('deg', 180 / math.pi)
        lines.append('  %-26s tracking error max %6.2f %s   |effort| max %5.2f N*m'
                     % (n, track[n][0] * k, unit, track[n][1]))
    os.makedirs(nl.OUT, exist_ok=True)
    out = os.path.join(nl.OUT, 'showcase_%s.txt' % stamp)
    with open(out, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print('saved ' + out)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
