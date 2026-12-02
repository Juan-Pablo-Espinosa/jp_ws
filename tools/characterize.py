#!/usr/bin/env python3
"""Measure how each joint of the leg really behaves: friction, damping, inertia, gravity, noise.

Run on the bench, leg hanging free (no external load), with a BENCH config (strong is best: more
speed and torque room; every node protection stays on):
    ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_strong.yaml
    python3 ~/jp_ws/tools/characterize.py [--joints hip_yaw,knee] [--amp 15] [--screw-mm 20] [--plan]

One joint at a time (Enter before each one, anything else = stop); the others hold their default
pose. Every move stays inside the joint's limits (minus 3 deg more), around the default pose:
  1 still     hold 3 s                          -> sensor noise (pos / vel / torque), gravity here
  2 sweeps    constant speed up and down, 5 speeds (slow ... 80 % of the level's max rate)
                                                -> friction vs speed: Coulomb Fs + viscous b
                                                   (up minus down cancels gravity)
  3 shakes    smooth sine waves, 3 frequencies  -> inertia J (needs acceleration)
  leadscrews  0 -> N mm -> 0 at several speeds  -> drag vs speed, breakaway torque, load
Stops a joint and goes back to the default pose if: the node leaves ACTIVE, any FAULT / jammed /
limit-brake event, or the torque stays above 90 % of the cap for 0.2 s.

Then a least-squares fit per joint of
    torque = J * accel + Fs * tanh(vel / 0.05) + b * vel + gravity(q)
Results: ~/jp_ws/state/readings/char_<time>/
    report.txt   everything, readable          params.yaml   numbers for the sim / config
    <joint>.csv  raw 200 Hz data (t, phase, pos, vel, effort, target)
The params are what the policy's sim needs (IsaacLab IdentifiedActuator: friction_static,
friction_dynamic, armature) and give a measured `brake_decel` for the node's limit brake.
--plan only prints what would run (no motion). Leg supported, e-stop in hand.
"""
import argparse
import csv
import datetime
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import nova_link  # noqa: E402

mv = nova_link.mv
EXTRA_MARGIN = math.radians(3.0)   # stay this much further inside the node's limits
ACCEL = 1.5                        # rad/s^2 for sweep starts/stops
SCREW_ACCEL = 20.0                 # mm/s^2
TANH_V = 0.005                     # rad/s: sign(v) smoothing in the friction model. Real Coulomb friction is
                                   # almost a step; 0.05 under-counted it at the 0.05 rad/s sweep (unit test)


# ------------------------------------------------------------------ motion profiles (pure)
def trapezoid(dist, vmax, acc):
    """-> (duration, s(t)) for a rest-to-rest move of `dist` (>=0) at <= vmax, <= acc."""
    if dist <= 1e-9:
        return 0.0, lambda t: 0.0
    ta = vmax / acc
    if acc * ta * ta >= dist:          # never reaches vmax
        ta = math.sqrt(dist / acc)
        vmax = acc * ta
    tc = (dist - acc * ta * ta) / vmax
    T = 2 * ta + tc

    def s(t):
        t = min(max(t, 0.0), T)
        if t < ta:
            return 0.5 * acc * t * t
        if t < ta + tc:
            return 0.5 * acc * ta * ta + vmax * (t - ta)
        r = T - t
        return dist - 0.5 * acc * r * r
    return T, s


def shake(center, amp, freq, dur, ramp=1.0):
    """smooth sine: amplitude fades in / out over `ramp` s (no velocity jump at the ends)."""
    def q(t):
        e = min(1.0, t / ramp, max(0.0, (dur - t) / ramp))
        e = e * e * (3 - 2 * e)
        return center + amp * e * math.sin(2 * math.pi * freq * t)
    return q


def safe_window(lo, hi, base, amp):
    """[a, b] around base, at most +-amp, inside [lo, hi] minus EXTRA_MARGIN."""
    a = max(lo + EXTRA_MARGIN, base - amp)
    b = min(hi - EXTRA_MARGIN, base + amp)
    return a, b


def plan_joint(lo, hi, base, amp, rate, accel_cap):
    """The list of (phase, duration, fn(t)) for one revolute joint."""
    a, b = safe_window(lo, hi, base, amp)
    if b - a < math.radians(4):
        return []
    steps = [('still', 3.0, lambda t, p=base: p)]
    vtop = 0.8 * rate
    speeds = sorted({round(v, 3) for v in (0.05, 0.1, 0.2, 0.4, 0.8) if v <= vtop} | {round(vtop, 3)})[:5]
    T0, s0 = trapezoid(abs(base - a), min(0.2, vtop), ACCEL)        # base -> a (start of sweeps)
    if base - a > 1e-3:
        steps.append(('move', T0 + 0.5, lambda t, s=s0, p=base: p - s(t)))
    for v in speeds:
        T, s = trapezoid(b - a, v, ACCEL)
        steps.append(('sweep+%.3f' % v, T + 0.4, lambda t, s=s, p=a: p + s(t)))
        steps.append(('sweep-%.3f' % v, T + 0.4, lambda t, s=s, p=b: p - s(t)))
    mid, half = 0.5 * (a + b), 0.5 * (b - a)
    T1, s1 = trapezoid(abs(mid - a), min(0.2, vtop), ACCEL)
    steps.append(('move', T1 + 0.5, lambda t, s=s1, p=a: p + s(t)))
    for f in (0.5, 1.0, 1.5):
        w = 2 * math.pi * f
        A = min(0.9 * half, vtop / w, 0.6 * accel_cap / (w * w))
        if A > math.radians(1):
            steps.append(('shake%.1f' % f, 6.0, shake(mid, A, f, 6.0)))
    T2, s2 = trapezoid(abs(base - mid), min(0.2, vtop), ACCEL)
    sg = 1.0 if base >= mid else -1.0
    steps.append(('move', T2 + 0.5, lambda t, s=s2, p=mid, g=sg: p + g * s(t)))
    return steps


def plan_screws(lo, hi, base, mm, vmax):
    a, b = max(lo, base), min(hi, base + mm)
    if b - a < 2:
        return []
    steps = [('still', 2.0, lambda t, p=a: p)]
    for v in sorted({round(x, 1) for x in (1.0, 2.0, 5.0, 10.0, 20.0) if x <= vmax} | {round(vmax, 1)})[:5]:
        T, s = trapezoid(b - a, v, SCREW_ACCEL)
        steps.append(('up%.1f' % v, T + 2.0, lambda t, s=s, p=a: p + s(t)))
        steps.append(('down%.1f' % v, T + 2.0, lambda t, s=s, p=b: p - s(t)))
    return steps


# ------------------------------------------------------------------ analysis (numpy, pure)
def _zp(x, n=11):
    """zero-phase moving average (forward + backward): no lag, so q, v, a and tau stay aligned."""
    import numpy as np
    k = np.ones(n) / n
    f = lambda y: np.convolve(np.pad(y, (n // 2, n // 2), mode='edge'), k, mode='valid')  # noqa: E731
    return f(f(np.asarray(x, float))[::-1])[::-1]


def _smooth(x, n=5):
    import numpy as np
    k = np.ones(n) / n
    return np.convolve(np.pad(x, (n // 2, n // 2), mode='edge'), k, mode='valid')


def friction_model(v, st):
    """Stribeck: Fc + (Fs - Fc) exp(-(v/vs)^2) + b v, odd in v (sign smoothed by tanh)."""
    import numpy as np
    av = np.abs(v)
    return np.tanh(v / TANH_V) * (st['Fc'] + (st['Fs'] - st['Fc']) * np.exp(-(av / st['vs']) ** 2)) + st['b'] * v


def fit_stribeck(fr):
    """fr: [(speed, friction)] -> {Fs breakaway, Fc kinetic (moving), vs, b} or None.
    Stiction: friction HIGHER at low speed than when moving (real knee 2026-12-01: ~1.3 vs ~0.7
    N*m). The simple model Fc + b*v is used unless the data clearly needs stiction: a straight line
    would need a negative b, or stiction halves the error AND is > 15 % of Fc. (A free 4-parameter
    fit on 5 speeds invents stiction that is not there - seen in the simulator.)"""
    import numpy as np
    if len(fr) < 2:
        return None
    sp = np.array([f[0] for f in fr])
    y = np.array([f[1] for f in fr])

    def lsq(X):
        c, *_ = np.linalg.lstsq(X, y, rcond=None)
        return c, float(np.sum((X @ c - y) ** 2))
    (fc, b), e_lin = lsq(np.column_stack([np.ones_like(sp), sp]))
    if b < 0:                                   # decreasing with speed: b = 0 at best
        (fc,), e_lin = lsq(np.ones((len(sp), 1)))
        b, need = 0.0, True
    else:
        need = False
    lin = dict(Fs=float(fc), Fc=float(fc), vs=0.1, b=float(b))
    best = None
    if len(fr) >= 3:
        for vs in (0.03, 0.05, 0.08, 0.12, 0.2, 0.3):
            for cols in ((0, 1, 2), (0, 1)):
                if len(fr) <= len(cols):
                    continue
                X = np.column_stack([np.ones_like(sp), np.exp(-(sp / vs) ** 2), sp])[:, cols]
                c, e = lsq(X)
                f = dict(zip(cols, c))
                if f[0] < 0 or f[1] < 0 or f.get(2, 0.0) < 0:
                    continue
                if best is None or e < best[0]:
                    best = (e, vs, f)
    if best is not None:
        e, vs, f = best
        if (need or e < 0.5 * e_lin) and f[1] > 0.15 * f[0]:
            return dict(Fs=float(f[0] + f[1]), Fc=float(f[0]), vs=float(vs), b=float(f.get(2, 0.0)))
    return lin if lin['Fc'] >= 0 else None


def fit_revolute(rows):
    """rows: [(t, phase, q, v, tau)] -> dict of identified parameters."""
    import numpy as np
    t = np.array([r[0] for r in rows])
    ph = [r[1] for r in rows]
    q = np.array([r[2] for r in rows])
    v = np.array([r[3] for r in rows])
    tau = np.array([r[4] for r in rows])
    ok = np.isfinite(q) & np.isfinite(v) & np.isfinite(tau)
    out = {}
    still = np.array([p == 'still' for p in ph]) & ok
    if still.sum() > 50:
        out['noise_pos_deg'] = float(np.degrees(np.std(q[still])))
        out['noise_vel'] = float(np.std(v[still]))
        out['noise_tau'] = float(np.std(tau[still]))
        out['still_tau'] = float(np.mean(tau[still]))
    # 1) friction from the sweeps: up minus down at the same positions cancels gravity. All
    #    samples of the middle 60 % of the stroke are used (not only those at the "right" speed):
    #    a sticky joint sticks and slips at low speed, and over whole cycles the accelerations
    #    average out (real knee 2026-12-01: commanded 0.05 rad/s, measured -0.1 .. 0.36).
    fr = []
    for p in sorted(set(ph)):
        if not p.startswith('sweep+'):
            continue
        up = np.array([x == p for x in ph]) & ok
        dn = np.array([x == 'sweep-' + p[6:] for x in ph]) & ok
        if up.sum() < 10 or dn.sum() < 10:
            continue
        lo_, hi_ = max(q[up].min(), q[dn].min()), min(q[up].max(), q[dn].max())
        if hi_ - lo_ < 0.02:
            continue
        lo_, hi_ = lo_ + 0.2 * (hi_ - lo_), hi_ - 0.2 * (hi_ - lo_)
        up &= (q >= lo_) & (q <= hi_)
        dn &= (q >= lo_) & (q <= hi_)
        bins = np.linspace(lo_, hi_, 7)
        d = []
        for i in range(6):
            mu = up & (q >= bins[i]) & (q < bins[i + 1])
            md = dn & (q >= bins[i]) & (q < bins[i + 1])
            if mu.sum() >= 3 and md.sum() >= 3:
                d.append((np.mean(tau[mu]) - np.mean(tau[md])) / 2.0)
        if d and up.sum() > 5 and dn.sum() > 5:
            spd = 0.5 * (np.mean(v[up]) - np.mean(v[dn]))      # the speed it really averaged
            fr.append((float(spd), float(np.median(d))))
    out['friction_vs_speed'] = fr
    st = fit_stribeck(fr)
    if st:
        out.update(sweep_Fs=st['Fs'], sweep_Fc=st['Fc'], sweep_vs=st['vs'], sweep_b=st['b'])
    # 2) inertia + gravity (needs acceleration: shakes + sweep starts/stops). Friction is taken from
    #    the sweeps (step 1) and removed first: fitting friction, damping and inertia together
    #    blurs them (tanh(v) and v look alike over a small speed range).
    # Acceleration from differentiated NOISY velocity biases J toward 0 (noise in a regressor);
    # so every signal is filtered the same way (zero-phase, per phase) before the fit.
    qf, vf, af, tf = (np.full_like(q, np.nan) for _ in range(4))
    for p in set(ph):
        m = np.where(np.array([x == p for x in ph]) & ok)[0]
        if len(m) < 30:
            continue
        tt = t[m]
        qf[m] = _zp(q[m])
        vf[m] = _zp(v[m])
        af[m] = np.gradient(_zp(np.gradient(qf[m], tt)), tt)
        tf[m] = _zp(tau[m])
    use = np.isfinite(af) & np.isfinite(tf) & (np.abs(vf) > 0.02) & np.array([p != 'still' for p in ph])
    if use.sum() > 100:
        two_stage = st is not None
        fric = friction_model(vf, st) if two_stage else 0.0 * vf

        def solve(mask):
            X = np.column_stack([af[mask], np.sin(qf[mask]), np.cos(qf[mask])])
            c, *_ = np.linalg.lstsq(X, tf[mask] - fric[mask], rcond=None)
            return c, X
        coef, X = solve(use)
        J, gs, gc = coef
        full = X @ coef + fric[use]
        y = tf[use]
        ss = float(np.sum((y - np.mean(y)) ** 2)) or 1.0
        # J from each shake alone: if they disagree, J is not settled (too little excitation)
        per = []
        for p in sorted({x for x in ph if x.startswith('shake')}):
            m = use & np.array([x == p for x in ph])
            if m.sum() > 100:
                per.append((p, float(solve(m)[0][0])))
        fs, b = (st['Fc'], st['b']) if two_stage else (float('nan'), float('nan'))
        out.update(J=float(J), Fs=fs, b=b, grav=float(math.hypot(gs, gc)),
                   grav_zero_deg=float(math.degrees(math.atan2(gc, -gs))) if abs(gs) + abs(gc) > 1e-6 else 0.0,
                   r2=1.0 - float(np.sum((y - full) ** 2)) / ss, n=int(use.sum()),
                   accel_peak=float(np.max(np.abs(af[use]))), J_per_shake=per,
                   method='two-stage' if two_stage else 'no friction model')
        js = [j for _, j in per]
        if js:                       # the shakes are what excites inertia: their median is J
            out['J'] = float(np.median(js))
        if len(js) >= 2 and out['J'] > 0:
            out['J_spread'] = float((max(js) - min(js)) / out['J'])
    return out


def fit_screw(rows):
    """rows: [(t, phase, mm, mm_s, tau)] -> drag per speed, breakaway, load.
    Steady part = the middle 60 % of the stroke; its MEAN torque is used (a slow screw sticks and
    slips, and over whole cycles the accelerations average out). Breakaway = the torque at the
    moment the screw starts moving (> 0.5 mm/s), not the surge while it accelerates."""
    import numpy as np
    per = []
    brk = []
    phases = sorted({r[1] for r in rows if r[1].startswith('up')}, key=lambda p: float(p[2:]))
    for p in phases:
        spd = float(p[2:])
        res = {}
        for key, seg in (('up', [r for r in rows if r[1] == p]), ('down', [r for r in rows if r[1] == 'down' + p[2:]])):
            seg = [r for r in seg if math.isfinite(r[2]) and math.isfinite(r[4])]
            if len(seg) < 10:
                continue
            for i, r in enumerate(seg):
                if math.isfinite(r[3]) and abs(r[3]) > 0.5:
                    brk.append(float(np.median([abs(x[4]) for x in seg[max(0, i - 1):i + 2]])))
                    break
            lo_, hi_ = min(r[2] for r in seg), max(r[2] for r in seg)
            m0, m1 = lo_ + 0.2 * (hi_ - lo_), hi_ - 0.2 * (hi_ - lo_)
            mid = [r for r in seg if m0 <= r[2] <= m1]
            if len(mid) >= 5 and mid[-1][0] > mid[0][0]:
                res[key] = (float(np.mean([r[4] for r in mid])), abs(mid[-1][2] - mid[0][2]) / (mid[-1][0] - mid[0][0]))
        if 'up' in res and 'down' in res:
            (mu, vu), (md, vd) = res['up'], res['down']
            per.append(dict(speed=spd, tau_up=mu, tau_down=md, drag=abs(mu - md) / 2.0, load=(mu + md) / 2.0,
                            real_speed=(vu + vd) / 2.0, reached=min(vu, vd) > 0.7 * spd))
        else:
            per.append(dict(speed=spd, reached=False))
    return dict(per_speed=per, breakaway=float(np.median(brk)) if brk else float('nan'))


def suggest(res, kp, kd, cap_full):
    """derived numbers: damping ratio with the sim gains, a brake_decel for the limit brake."""
    J = res.get('J')
    if not J or J <= 0:
        return {}
    b = res.get('b', 0.0) if math.isfinite(res.get('b', float('nan'))) else 0.0
    wn = math.sqrt(kp / J) if kp > 0 else float('nan')
    zeta = (kd + b) / (2 * math.sqrt(kp * J)) if kp > 0 else float('nan')
    g = abs(res.get('grav', 0.0))
    dec = 0.5 * max(cap_full - g, 0.0) / J
    return dict(wn=wn, zeta=zeta, brake_decel=min(max(dec, 5.0), 200.0))


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--joints', default='', help='only these (comma list, parts of names); default all powered')
    ap.add_argument('--amp', type=float, default=15.0, help='max excursion from the default pose, deg (5..45)')
    ap.add_argument('--screw-mm', type=float, default=20.0, help='leadscrew stroke, mm (2..40)')
    ap.add_argument('--plan', action='store_true', help='print the plan and exit (no motion)')
    ap.add_argument('--reanalyse', metavar='DIR', help='re-fit the CSVs of an earlier run (no ROS, no motion)')
    a = ap.parse_args()
    if a.reanalyse:
        return reanalyse(a.reanalyse)
    if not 5 <= a.amp <= 45 or not 2 <= a.screw_mm <= 40:
        sys.exit('--amp must be 5..45 deg, --screw-mm 2..40 mm')
    import yaml

    L = nova_link.Link('nova_characterize')
    try:
        run(a, L, yaml)
    finally:
        if not L.closing.is_set():
            L.close()


def run(a, L, yaml):
    caps, full = L.caps(), L.full_caps()
    rot, screws = L.powered(a.joints)
    js = L.snap()[3]
    plans = {}
    for n in rot:
        lo, hi, rate = L.limits[n]
        base = mv.DEFAULTS.get(n, 0.0)
        accel = L.joint_param(n, 'max_accel', 60.0)
        plans[n] = plan_joint(lo, hi, base, math.radians(a.amp), rate, accel)
    if screws:
        lo = max(L.limits[n][0] for n in screws)
        hi = min(L.limits[n][1] for n in screws)
        vmax = min(L.limits[n][2] for n in screws)
        plans['leadscrews'] = plan_screws(lo, hi, max(lo, 0.0), a.screw_mm, vmax)
    print('config %s' % os.path.basename(L.config))
    total = 0.0
    for n, steps in plans.items():
        d = sum(s[1] for s in steps)
        total += d
        print('  %-26s %3d steps  %5.0f s   %s' % (n, len(steps), d,
                                               (', '.join(sorted({s[0].rstrip('0123456789.+-') for s in steps}))) or 'NOTHING (range too small)'))
    print('total motion ~%.0f s (+ your Enter presses)' % total)
    if a.plan:
        return
    if not any(plans.values()):
        sys.exit('nothing to do')
    if input('Leg hanging free, supported, e-stop in hand. Type  yes  to start: ').strip() != 'yes':
        sys.exit('not started')

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    outdir = os.path.join(nova_link.OUT, 'char_' + stamp)
    os.makedirs(outdir, exist_ok=True)
    results = {}
    try:
        L.start(rot + screws)
        hold = dict(L.cmd)

        def run_steps(names, steps):
            """plays the steps on `names` (all get the same profile); -> (rows per joint, why stopped)"""
            rows = {n: [] for n in names}
            cap = min(caps.get(n, 1e9) for n in names)
            hot = 0
            L.events(clear=True)
            for phase, dur, fn in steps:
                with L.lock:
                    L.rec.clear()
                L.recording.set()
                t0 = time.monotonic()
                while True:
                    t = time.monotonic() - t0
                    if t > dur:
                        break
                    L.set({n: fn(t) for n in names})
                    _, mode, _, j = L.snap()
                    if mode != 'ACTIVE':
                        L.recording.clear()
                        return rows, 'node left ACTIVE: %s' % L.snap()[2]
                    bad = [e for e in L.events() if 'FAULT' in e or 'jammed' in e or 'limit brake' in e]
                    if bad:
                        L.recording.clear()
                        return rows, bad[0]
                    if not names[0].endswith('_prismatic'):
                        hot = hot + 1 if any(abs(j[n][1]) > 0.9 * caps.get(n, 1e9) for n in names if n in j) else 0
                        if hot > 40:    # 0.2 s at 5 ms
                            L.recording.clear()
                            return rows, 'torque above 90 %% of the %.0f N*m cap' % cap
                    time.sleep(0.005)
                L.recording.clear()
                with L.lock:
                    data = list(L.rec)
                for r in data:
                    if r[1] in rows:
                        rows[r[1]].append((r[0], phase, r[2], r[3], r[4], r[5]))
            return rows, ''

        def back_home(names):
            js = L.snap()[3]
            for n in names:
                if n in js and math.isfinite(js[n][0]):
                    start, goal = js[n][0], hold[n]
                    if abs(goal - start) > 1e-3:
                        vel = 5.0 if n.endswith('_prismatic') else 0.15
                        acc = SCREW_ACCEL if n.endswith('_prismatic') else ACCEL
                        T, s = trapezoid(abs(goal - start), vel, acc)
                        sg = 1.0 if goal > start else -1.0
                        t0 = time.monotonic()
                        while time.monotonic() - t0 < T + 0.5 and L.snap()[1] == 'ACTIVE':
                            L.set({n: start + sg * s(time.monotonic() - t0)})
                            time.sleep(0.005)
                    L.set({n: goal})

        def save(name, rows):
            with open(os.path.join(outdir, name + '.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'phase', 'position', 'velocity', 'effort', 'target'])
                t0 = rows[0][0] if rows else 0.0
                for r in rows:
                    w.writerow(['%.4f' % (r[0] - t0), r[1], r[2], r[3], r[4], r[5]])

        for n in rot:
            if not plans[n]:
                print('\n[%s] range too small around the default pose, skipped' % n)
                continue
            if input('\n[%s] %.0f s. Enter = measure it, anything else = stop: '
                     % (n, sum(s[1] for s in plans[n]))).strip():
                break
            rows, why = run_steps([n], plans[n])
            back_home([n])
            r = rows[n]
            save(n, r)
            res = fit_revolute([(x[0], x[1], x[2], x[3], x[4]) for x in r]) if len(r) > 50 else {}
            res['stopped'] = why
            kp = L.joint_param(n, 'kp', 0.0, main=True)
            kd = L.joint_param(n, 'kd', 0.0, main=True)
            res.update(suggest(res, kp, kd, full.get(n, caps.get(n, 0.0))))
            res.update(kp=kp, kd=kd, cap_full=full.get(n))
            results[n] = res
            print('  ' + one_line(n, res))
            if L.snap()[1] != 'ACTIVE':
                break
        if screws and plans.get('leadscrews') and L.snap()[1] == 'ACTIVE':
            if not input('\n[leadscrews] %.0f s. Enter = measure them, anything else = stop: '
                         % sum(s[1] for s in plans['leadscrews'])).strip():
                rows, why = run_steps(screws, plans['leadscrews'])
                back_home(screws)
                for n in screws:
                    save(n, rows[n])
                    res = fit_screw([(x[0], x[1], x[2], x[3], x[4]) for x in rows[n]])
                    res['stopped'] = why
                    res['cap'] = caps.get(n)
                    results[n] = res
                    print('  ' + one_line(n, res))
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
    finally:
        L.finish()
        L.close()
        if results:
            write_report(outdir, stamp, os.path.basename(L.config), results, yaml)
            print('\nReport: %s/report.txt   numbers: %s/params.yaml' % (outdir, outdir))


def reanalyse(d):
    """Fit the saved <joint>.csv files again (after an analysis fix) -> report_reanalysed.txt."""
    import glob
    import yaml
    with open(mv.MAIN) as f:
        main_cfg = yaml.safe_load(f)
    results = {}
    for path in sorted(glob.glob(os.path.join(d, '*.csv'))):
        n = os.path.basename(path)[:-4]
        with open(path) as f:
            rows = [(float(r['t']), r['phase'], float(r['position']), float(r['velocity']), float(r['effort']))
                    for r in csv.DictReader(f)]
        m = main_cfg['motors'].get(n, {})
        if n.endswith('_prismatic'):
            res = fit_screw(rows)
            res['cap'] = None
        else:
            res = fit_revolute(rows)
            kp, kd = (m.get('joint') or {}).get('kp', 0.0), (m.get('joint') or {}).get('kd', 0.0)
            res.update(suggest(res, kp, kd, m.get('torque_limit', 0.0)))
            res.update(kp=kp, kd=kd, cap_full=m.get('torque_limit'))
        res['stopped'] = ''
        results[n] = res
        print(one_line(n, res))
    if not results:
        sys.exit('no <joint>.csv in ' + d)
    write_report(d, os.path.basename(d.rstrip('/')) + ' (re-analysed)', 'see report.txt', results, yaml,
                 name='report_reanalysed.txt', params_name='params_reanalysed.yaml')
    print('-> %s/report_reanalysed.txt' % d)


def one_line(n, r):
    if n.endswith('_prismatic'):
        per = [p for p in r.get('per_speed', []) if 'drag' in p]
        s = '%s: breakaway %.2f N*m, drag (N*m @ mm/s) %s' % (n, r.get('breakaway', float('nan')),
                                                 ', '.join('%.2f@%.0f' % (p['drag'], p['speed']) for p in per) or '-')
    else:
        s = '%s: J %.3f kg*m^2, friction moving %.2f / breakaway %.2f N*m, b %.3f N*m*s/rad, gravity %.1f N*m, fit R^2 %.2f' % (
            n, r.get('J', float('nan')), r.get('Fs', float('nan')), r.get('sweep_Fs', float('nan')),
            r.get('b', float('nan')), r.get('grav', float('nan')), r.get('r2', float('nan')))
    return s + ('   STOPPED: ' + r['stopped'] if r.get('stopped') else '')


def write_report(outdir, stamp, cfgname, results, yaml, name='report.txt', params_name='params.yaml'):
    lines = ['characterize %s  config %s' % (stamp, cfgname), '']
    params = {'measured': stamp, 'config': cfgname, 'joints': {}}
    for n, r in results.items():
        lines.append(one_line(n, r))
        if n.endswith('_prismatic'):
            for p in r.get('per_speed', []):
                if 'drag' in p:
                    lines.append('    %5.1f mm/s (got %4.1f): torque up %+.3f  down %+.3f  -> drag %.3f N*m, load %+.3f N*m%s'
                                 % (p['speed'], p['real_speed'], p['tau_up'], p['tau_down'], p['drag'], p['load'],
                                    '' if p['reached'] else '  (too slow: torque cap?)'))
                else:
                    lines.append('    %5.1f mm/s: never reached that speed (torque cap %.2f N*m too low?)' % (p['speed'], r.get('cap') or 0))
            brk = r.get('breakaway', 0.0)
            need = max([brk if math.isfinite(brk) else 0.0] + [abs(p['tau_up']) for p in r.get('per_speed', []) if 'drag' in p]
                       + [abs(p['tau_down']) for p in r.get('per_speed', []) if 'drag' in p])
            lines.append('    -> a torque cap below ~%.2f N*m will stall it (1.5 x the most it needed)' % (1.5 * need))
            params['joints'][n] = dict(breakaway_nm=round(brk, 3) if math.isfinite(brk) else None,
                                       min_torque_cap_nm=round(1.5 * need, 2),
                                       drag_nm={round(p['speed'], 1): round(p['drag'], 3) for p in r.get('per_speed', []) if 'drag' in p})
            continue
        if 'noise_pos_deg' in r:
            lines.append('    still: noise pos %.3f deg, vel %.3f rad/s, torque %.3f N*m; holding torque %+.2f N*m'
                         % (r['noise_pos_deg'], r['noise_vel'], r['noise_tau'], r['still_tau']))
        for s, f in r.get('friction_vs_speed', []):
            lines.append('    sweep %.3f rad/s: friction %.3f N*m' % (s, f))
        if 'sweep_Fs' in r:
            lines.append('    friction (gravity-free, from the sweeps): breakaway %.3f N*m, moving %.3f N*m, '
                         'stiction fades by %.2f rad/s, viscous %.3f N*m*s/rad'
                         % (r['sweep_Fs'], r['sweep_Fc'], r['sweep_vs'], r.get('sweep_b', float('nan'))))
            if r['sweep_Fs'] > 1.3 * r['sweep_Fc']:
                lines.append('    STICTION: it needs %.1fx more torque to start than to keep moving -> slow moves '
                             'stick and slip; the sim (tanh model) cannot show this' % (r['sweep_Fs'] / max(r['sweep_Fc'], 1e-6)))
        if 'zeta' in r:
            lines.append('    with the sim gains kp %.1f kd %.2f: natural freq %.1f rad/s, damping ratio %.2f%s'
                         % (r['kp'], r['kd'], r['wn'], r['zeta'],
                            '  (< 0.6: expect overshoot)' if r['zeta'] < 0.6 else ''))
            lines.append('    limit brake: suggest  brake_decel: %.0f  (0.5 x (full cap %.0f - gravity) / J)'
                         % (r['brake_decel'], r.get('cap_full') or 0))
        if r.get('J_per_shake'):
            lines.append('    inertia per shake: ' + ', '.join('%s %.3f' % (p, j) for p, j in r['J_per_shake'])
                         + ('   (spread %.0f %% of J)' % (100 * r['J_spread']) if 'J_spread' in r else ''))
        ok = r.get('J', -1) > 0 and r.get('Fs', -1) >= 0 and r.get('r2', 0) > 0.5 and r.get('J_spread', 0) < 0.5
        if not ok:
            lines.append('    !! not trustworthy (negative J/Fs, R^2 < 0.5, or the shakes disagree on J by > 50 %): '
                         'friction above is still fine; J needs more excitation (see notebook)')
        jp = dict(inertia_kgm2=r.get('J'), friction_static_nm=r.get('Fs'), friction_viscous_nms=r.get('b'),
                  breakaway_nm=r.get('sweep_Fs'), stribeck_speed_rad_s=r.get('sweep_vs'),
                  gravity_nm=r.get('grav'), fit_r2=r.get('r2'),
                  noise_pos_deg=r.get('noise_pos_deg'), noise_vel_rad_s=r.get('noise_vel'),
                  noise_torque_nm=r.get('noise_tau'), damping_ratio_sim_gains=r.get('zeta'),
                  suggested_brake_decel=r.get('brake_decel'), trustworthy=bool(ok))
        params['joints'][n] = {k: (round(v, 4) if isinstance(v, float) and math.isfinite(v) else v)
                               for k, v in jp.items() if v is not None}
    lines += ['', 'For the policy sim (IsaacLab IdentifiedActuator): friction_static = the MOVING friction, friction_dynamic = b,',
              'activation_vel ~ 0.05-0.1. J is the WHOLE joint (rotor + leg): armature = J minus what the URDF',
              'links already give that joint. Run it twice: numbers that move > 20 % are not settled yet.']
    with open(os.path.join(outdir, name), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    with open(os.path.join(outdir, params_name), 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)


if __name__ == '__main__':
    main()
