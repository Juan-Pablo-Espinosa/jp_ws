#!/usr/bin/env python3
"""Policy-like move test: send a smooth trajectory A -> B in T seconds at 50 Hz (like the policy
does) and measure how the real joint follows it: lag, tracking error, overshoot at the end,
peak speed / acceleration, torque, and whether the limit brake or any fault fired.

    python3 ~/jp_ws/tools/traj_test.py knee 0 -60 1.0           # deg, deg, seconds
    python3 ~/jp_ws/tools/traj_test.py hip_pitch -5 80 1.0 --no-back
    options: --profile minjerk|linear   --hold 1.5   --repeat 3

Start the node with the POLICY bench level to test the final node's behaviour (targets straight
to the PD like the sim, soft stop + limit brake, no ramp) at reduced torque:
    python3 ~/jp_ws/tools/move.py make-config [--leadscrews]
    ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_policy.yaml
With weak/medium/strong it works too, but their target ramp (max_rate) slows fast moves down.

Profiles: minjerk = smooth start and stop (what a good policy does; peak speed 1.875 * D / T);
linear = constant speed with abrupt start/stop (a crude policy: watch the torque spike).
Safety: endpoints are kept 2 deg inside the limits; refused if the profile's peak speed is above
70 % of the over-speed fault; a joint above 95 % torque for 0.3 s, any FAULT or limit-brake
event stops the test and holds. It first goes SLOWLY to A, then waits for Enter.
Limit brake test (knee only): --past-limit lets the END lie up to 45 deg BEYOND the limit, e.g.
    python3 ~/jp_ws/tools/traj_test.py knee -40 40 0.6 --profile linear --past-limit
the knee must stop at its limit (0.5 deg): PASS = never more than 1.5 deg past it.
Report + data: ~/jp_ws/state/readings/traj_<time>/. Leg supported, e-stop in hand.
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
from characterize import trapezoid  # noqa: E402

mv = nova_link.mv
INSIDE = math.radians(2.0)
# --past-limit: the LIMIT BRAKE test. The end target is beyond the joint limit; the node must stop
# the joint AT the limit (soft stop + limit brake). Only for the knee: it straightens onto its
# limit (0.5 deg) with no hard stop right behind it (JP 2026-12-02). PASS = never more than
# PAST_OK beyond the limit (the hard stops of the other joints are 6 deg past their limits).
PAST_LIMIT_JOINTS = ('knee',)
PAST_MAX = math.radians(45.0)
PAST_OK = math.radians(1.5)


def past_limit_verdict(q, lim, side, events):
    """q: measured positions (rad) during + after the move, lim: the limit the target crossed,
    side +1 (upper) / -1 (lower). -> (furthest past the limit in rad, problems)"""
    past = max(0.0, max(side * (x - lim) for x in q)) if len(q) else float('nan')
    probs = []
    if not past <= PAST_OK:
        probs.append('went %.2f deg past the limit (allowed %.1f)' % (math.degrees(past), math.degrees(PAST_OK)))
    probs += ['event: ' + e for e in events if 'FAULT' in e]
    return past, probs


def profile(kind, q0, q1, T):
    """-> (q(t), v(t)) for t in [0, T] (held at q1 afterwards)."""
    D = q1 - q0
    if kind == 'linear':
        return (lambda t: q0 + D * min(max(t / T, 0.0), 1.0),
                lambda t: D / T if 0.0 <= t <= T else 0.0)

    def q(t):
        s = min(max(t / T, 0.0), 1.0)
        return q0 + D * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)

    def v(t):
        s = min(max(t / T, 0.0), 1.0)
        return D / T * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4)
    return q, v


def analyse(rows, q_of, v_of, q0, q1, T, cap):
    """rows: [(t, q, v, tau)] with t = 0 at the trajectory start -> metrics (rad, s, N*m)."""
    import numpy as np
    t = np.array([r[0] for r in rows])
    q = np.array([r[1] for r in rows])
    v = np.array([r[2] for r in rows])
    tau = np.array([r[3] for r in rows])
    ok = np.isfinite(q)
    t, q, v, tau = t[ok], q[ok], v[ok], tau[ok]
    D = q1 - q0
    s = 1.0 if D >= 0 else -1.0
    qd = np.array([q_of(x) for x in t])
    moving = (t >= 0) & (t <= T)
    err = q - qd
    out = dict(D=D, T=T)
    out['max_err'] = float(np.max(np.abs(err[moving]))) if moving.any() else float('nan')
    out['rms_err'] = float(np.sqrt(np.mean(err[moving] ** 2))) if moving.any() else float('nan')
    # lag: shift of the desired curve that best matches the measured one (0 .. 300 ms)
    best = (float('inf'), 0.0)
    for lag in np.arange(0.0, 0.301, 0.005):
        e = q[moving] - np.array([q_of(x - lag) for x in t[moving]])
        best = min(best, (float(np.mean(e ** 2)), float(lag)))
    out['lag'] = best[1]
    after = t > T
    out['overshoot'] = float(max(0.0, np.max(s * (q[after] - q1)))) if after.any() else float('nan')
    tail = t > t[-1] - 0.3
    out['final_err'] = float(abs(np.mean(q[tail]) - q1))
    band = math.radians(1.0)
    settle = float('nan')
    for i in range(len(t)):
        if t[i] >= 0 and np.all(np.abs(q[i:] - q1) <= band):
            settle = float(t[i] - T)
            break
    out['settle_after_end'] = settle
    vs = np.convolve(np.pad(v, (2, 2), mode='edge'), np.ones(5) / 5, mode='valid')
    acc = np.gradient(vs, t)
    out['peak_v'] = float(np.max(np.abs(v)))
    out['peak_v_wanted'] = float(max(abs(v_of(x)) for x in np.linspace(0, T, 200)))
    out['peak_a'] = float(np.max(np.abs(acc[(t >= -0.1) & (t <= T + 0.5)]))) if len(t) > 5 else float('nan')
    out['peak_tau'] = float(np.max(np.abs(tau)))
    out['pct_cap'] = 100.0 * out['peak_tau'] / cap if cap else float('nan')
    out['saturated_s'] = float(np.sum(np.abs(tau) >= 0.97 * cap) * np.median(np.diff(t))) if cap and len(t) > 1 else 0.0
    return out


def verdict(m, events, passthrough, kp, kd):
    """PASS / FAIL on SAFETY: overshoot, faults, limit brake, torque saturation. Lag and the final
    error are physics of the PD (the sim has them too: lag ~ kd / kp, sag = gravity / kp) and the
    policy learned them, so on the policy level they are reported, not judged. On a ramped bench
    level a big lag / final error still fails (those levels should track)."""
    probs = []
    D = abs(m['D'])
    if m['overshoot'] > max(math.radians(1.0), 0.05 * D):
        probs.append('overshoot')
    if not passthrough:
        if m['final_err'] > math.radians(2.0):
            probs.append('final error')
        if m['max_err'] > max(math.radians(5.0), 0.25 * D):
            probs.append('lags far behind')
    elif kp > 0 and m['lag'] > 2.0 * kd / kp + 0.1:
        probs.append('lag %.0f ms, the PD alone explains ~%.0f ms' % (1000 * m['lag'], 1000 * kd / kp))
    if m['saturated_s'] > 0.1:
        probs.append('torque saturated %.2f s' % m['saturated_s'])
    probs += ['event: ' + e for e in events]
    return probs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('joint', help='part of a joint name: knee, hip_pitch, hip_roll, hip_yaw')
    ap.add_argument('start', type=float, help='deg')
    ap.add_argument('end', type=float, help='deg')
    ap.add_argument('seconds', type=float)
    ap.add_argument('--profile', choices=['minjerk', 'linear'], default='minjerk')
    ap.add_argument('--hold', type=float, default=1.5, help='s measured after the end')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--no-back', action='store_true', help='do not run the same move back to the start')
    ap.add_argument('--past-limit', action='store_true',
                    help='LIMIT BRAKE TEST (knee only, policy level): the end may be up to 45 deg BEYOND the '
                         'limit; PASS = the joint stops within 1.5 deg of the limit')
    a = ap.parse_args()
    if not 0.2 <= a.seconds <= 10 or not 1 <= a.repeat <= 10:
        sys.exit('seconds must be 0.2..10, repeat 1..10')

    L = nova_link.Link('nova_traj_test')
    try:
        run(a, L)
    finally:
        if not L.closing.is_set():
            L.close()


def run(a, L):
    rot, _ = L.powered()
    names = [n for n in rot if a.joint in n]
    if len(names) != 1:
        sys.exit('"%s" matches %s; powered joints: %s' % (a.joint, names or 'nothing', ', '.join(rot)))
    n = names[0]
    lo, hi, rate = L.limits[n]
    q0 = min(max(math.radians(a.start), lo + INSIDE), hi - INSIDE)
    q1 = min(max(math.radians(a.end), lo + INSIDE), hi - INSIDE)
    side = 0
    if a.past_limit:
        if not any(k in n for k in PAST_LIMIT_JOINTS):
            sys.exit('--past-limit is only allowed for %s (a joint with no hard stop right behind its limit)'
                     % ', '.join(PAST_LIMIT_JOINTS))
        if not mv.is_passthrough(L.config):
            sys.exit('--past-limit tests the final node (soft stop + limit brake): launch state/move_policy.yaml')
        e = math.radians(a.end)
        side = 1 if e > hi else -1 if e < lo else 0
        if side == 0:
            sys.exit('--past-limit: the end (%.1f deg) is not beyond a limit [%.1f, %.1f]'
                     % (a.end, math.degrees(lo), math.degrees(hi)))
        lim = hi if side > 0 else lo
        if abs(e - lim) > PAST_MAX:
            sys.exit('--past-limit: at most %.0f deg beyond the limit' % math.degrees(PAST_MAX))
        q1 = e
        a.no_back = True   # it ends AT the limit; the run ends there (then soft, then off)
        print('LIMIT BRAKE TEST: target %.1f deg is %.1f deg beyond the %s limit %.1f deg; the joint must stop '
              'within %.1f deg of it' % (a.end, math.degrees(abs(e - lim)), 'upper' if side > 0 else 'lower',
                                         math.degrees(lim), math.degrees(PAST_OK)))
    if abs(q1 - q0) < math.radians(1):
        sys.exit('start and end are the same after keeping 2 deg inside the limits [%.1f, %.1f] deg'
                 % (math.degrees(lo), math.degrees(hi)))
    for want, got in ((a.start, q0), (a.end, q1)):  # (the past-limit end is kept as asked)
        if abs(math.radians(want) - got) > 1e-6:
            print('%.1f deg is outside [%.1f, %.1f] (2 deg inside the limits): using %.1f'
                  % (want, math.degrees(lo) + 2, math.degrees(hi) - 2, math.degrees(got)))
    q_of, v_of = profile(a.profile, q0, q1, a.seconds)
    vpeak = max(abs(v_of(x)) for x in [i * a.seconds / 200 for i in range(201)])
    vfault = (L.cfg.get('safety') or {}).get('joint_velocity_limit', 15.0)
    if vpeak > 0.7 * vfault:
        k = 1.875 if a.profile == 'minjerk' else 1.0
        sys.exit('peak speed %.2f rad/s is above 70 %% of the over-speed fault (%.1f rad/s) of this config.\n'
                 'Slower: at least %.2f s for this distance.' % (vpeak, vfault, k * abs(q1 - q0) / (0.7 * vfault)))
    passthrough = mv.is_passthrough(L.config)
    cap = L.caps().get(n, 0.0)
    kp, kd = L.joint_param(n, 'kp', 0.0), L.joint_param(n, 'kd', 0.0)
    print('config %s (%s)   %s: %.1f -> %.1f deg in %.2f s, %s, peak speed %.2f rad/s (%.0f deg/s), torque cap %.0f N*m'
          % (os.path.basename(L.config), 'final-node behaviour' if passthrough else 'bench ramp', n,
             math.degrees(q0), math.degrees(q1), a.seconds, a.profile, vpeak, math.degrees(vpeak), cap))
    if kp > 0:
        print('PD kp %.1f kd %.2f: expect the joint ~%.0f ms behind the trajectory and to sag by gravity / kp '
              '(1 deg per %.1f N*m) - the sim does the same' % (kp, kd, 1000 * kd / kp, kp * math.radians(1)))
    if not passthrough and vpeak > rate:
        print('NOTE: this config ramps targets at max %.2f rad/s: the move WILL be slowed down.\n'
              '      For the final node behaviour launch state/move_policy.yaml.' % rate)
    if input('Leg supported, e-stop in hand. Type  yes  to start: ').strip() != 'yes':
        sys.exit('not started')

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    outdir = os.path.join(nova_link.OUT, 'traj_' + stamp)
    results = []
    try:
        L.start(rot)
        js = L.snap()[3]
        # slowly to the start
        here = js[n][0]
        Ts, ss = trapezoid(abs(q0 - here), 0.2, 1.0)
        sg = 1.0 if q0 > here else -1.0
        t0 = time.monotonic()
        while time.monotonic() - t0 < Ts + 0.5:
            if L.snap()[1] != 'ACTIVE':
                sys.exit('node left ACTIVE: %s' % L.snap()[2])
            L.set({n: here + sg * ss(time.monotonic() - t0)})
            time.sleep(0.005)
        L.set({n: q0})
        moves = []
        for i in range(a.repeat):
            moves.append(('go%d' % i, q0, q1))
            if not a.no_back:
                moves.append(('back%d' % i, q1, q0))
        for label, qa, qb in moves:
            if input('\n[%s] %.1f -> %.1f deg in %.2f s. Enter = go, anything else = stop: '
                     % (label, math.degrees(qa), math.degrees(qb), a.seconds)).strip():
                break
            qf, vf = profile(a.profile, qa, qb, a.seconds)
            L.events(clear=True)
            with L.lock:
                L.rec.clear()
            time.sleep(0.2)                   # 0.2 s of "before" data
            L.recording.set()
            tstart = time.monotonic() + 0.1
            hot, why = 0, ''
            while True:
                now = time.monotonic()
                t = now - tstart
                if t > a.seconds + a.hold:
                    break
                L.set({n: qf(t)})             # the 50 Hz publisher sends the latest value, like a policy
                _, mode, _, j = L.snap()
                if mode != 'ACTIVE':
                    why = 'node left ACTIVE: ' + L.snap()[2]
                    break
                bad = [e for e in L.events() if 'FAULT' in e or ('limit brake' in e and not side)]
                if bad:
                    why = bad[0]
                    L.set({n: j[n][0]})           # hold where it is
                    break
                hot = hot + 1 if abs(j[n][1]) > 0.95 * cap else 0
                if hot > 60:
                    why = 'torque above 95 %% of the cap for 0.3 s'
                    L.set({n: j[n][0]})
                    break
                time.sleep(0.005)
            L.recording.clear()
            with L.lock:
                data = [r for r in L.rec if r[1] == n]
            rows = [(r[0] - tstart, r[2], r[3], r[4]) for r in data]   # t = 0 at the trajectory start
            os.makedirs(outdir, exist_ok=True)
            with open(os.path.join(outdir, label + '.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'wanted', 'position', 'velocity', 'effort'])
                for r in rows:
                    w.writerow(['%.4f' % r[0], '%.5f' % qf(r[0]), r[1], r[2], r[3]])
            m = analyse(rows, qf, vf, qa, qb, a.seconds, cap) if len(rows) > 20 else None
            events = [e for e in L.events() if 'FAULT' in e or 'limit brake' in e or 'WARNING' in e]
            if why and why not in events:
                events.append(why)
            if m is None:
                print('  no data')
                break
            if side:
                past, probs = past_limit_verdict([r[1] for r in rows if r[0] >= 0], lim, side, events)
                braked = [e for e in events if 'limit brake' in e]
                m['past_limit'] = past
                print('  limit brake test: peak speed %.0f deg/s, furthest %.2f deg past the limit, %s  %s'
                      % (math.degrees(m['peak_v']), math.degrees(past),
                         'brake fired (%d warning(s))' % len(braked) if braked else 'no brake warning',
                         'PASS' if not probs else 'FAIL: ' + '; '.join(probs)))
            else:
                probs = verdict(m, events, passthrough, kp, kd)
                print('  ' + line(m, probs))
            results.append((label, m, probs))
            if why:
                break
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
    finally:
        L.finish()
        if results:
            os.makedirs(outdir, exist_ok=True)
            with open(os.path.join(outdir, 'report.txt'), 'w') as f:
                f.write('traj_test %s  config %s  joint %s  profile %s  T %.2f s  kp %.1f kd %.2f (PD lag ~%.0f ms)\n'
                        % (stamp, os.path.basename(L.config), n, a.profile, a.seconds, kp, kd,
                           1000 * kd / kp if kp else float('nan')))
                for label, m, probs in results:
                    f.write('%-6s %s\n' % (label, line(m, probs)))
                    if 'past_limit' in m:
                        f.write('       LIMIT BRAKE TEST: furthest %.2f deg past the limit (allowed %.1f)\n'
                                % (math.degrees(m['past_limit']), math.degrees(PAST_OK)))
                fails = [r for r in results if r[2]]
                f.write('\n%s: %d of %d moves passed\n' % ('ALL PASS' if not fails else 'FAILURES', len(results) - len(fails), len(results)))
            print('\nReport: %s/report.txt' % outdir)


def line(m, probs):
    d = math.degrees
    return ('move %+.1f deg: lag %3.0f ms, max err %4.1f deg, rms %4.1f, overshoot %4.2f deg, final %4.2f deg, '
            'settle %4.2f s, speed %4.0f/%4.0f deg/s (got/wanted), accel %5.0f deg/s^2, torque %4.1f%% cap  %s'
            % (d(m['D']), 1000 * m['lag'], d(m['max_err']), d(m['rms_err']), d(m['overshoot']), d(m['final_err']),
               m['settle_after_end'], d(m['peak_v']), d(m['peak_v_wanted']), d(m['peak_a']), m['pct_cap'],
               'PASS' if not probs else 'FAIL: ' + '; '.join(probs)))


if __name__ == '__main__':
    main()
