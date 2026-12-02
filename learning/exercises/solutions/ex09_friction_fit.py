#!/usr/bin/env python3
"""SOLUTION - Exercise 9: identify friction and inertia from data, like tools/characterize.py (lesson 8).

The checker makes fake data from a joint whose true values it knows (with sensor noise):
    tau = J * accel + Fs * sign(vel) + b * vel + G * sin(q)      (sign smoothed a little)

1. friction_from_sweeps(sweeps) -> (Fs, b)
     sweeps = {speed: (tau_up, tau_down)}: the mean torque moving UP at +speed and DOWN at -speed
     over the same positions (constant speed, accel 0). (tau_up - tau_down) / 2 = Fs + b * speed
     (gravity cancels). Fit a straight line over the speeds (numpy.polyfit or lstsq).
2. inertia_and_gravity(q, v, a, tau, Fs, b) -> (J, G)
     remove friction, then least squares of  tau - friction = J * a + G * sin(q)
     (numpy.linalg.lstsq with columns [a, sin(q)]).

Run:  python3 ex09_friction_fit.py
"""
import numpy as np


def friction_from_sweeps(sweeps):
    speeds = np.array(sorted(sweeps))
    f = np.array([(sweeps[s][0] - sweeps[s][1]) / 2.0 for s in speeds])
    b, Fs = np.polyfit(speeds, f, 1)          # f = b * speed + Fs
    return float(Fs), float(b)


def inertia_and_gravity(q, v, a, tau, Fs, b):
    y = tau - (Fs * np.tanh(v / 0.05) + b * v)
    X = np.column_stack([a, np.sin(q)])
    (J, G), *_ = np.linalg.lstsq(X, y, rcond=None)
    return float(J), float(G)


# ------------------------------------------------------------------ checks (do not edit)
def _check():
    rng = np.random.default_rng(7)
    J, Fs, b, G = 0.45, 0.8, 0.25, 6.0
    fr = lambda v: Fs * np.tanh(v / 0.005) + b * v  # noqa: E731  (real Coulomb: almost a step)
    sweeps = {}
    for s in (0.05, 0.1, 0.2, 0.4, 0.8):
        qs = np.linspace(-0.3, 0.3, 200)
        up = fr(s) + G * np.sin(qs) + rng.normal(0, 0.05, qs.size)
        dn = -fr(s) + G * np.sin(qs) + rng.normal(0, 0.05, qs.size)
        sweeps[s] = (float(np.mean(up)), float(np.mean(dn)))
    t = np.arange(0, 12, 0.005)
    q = 0.3 * np.sin(2 * np.pi * 0.7 * t) * np.minimum(1, t / 2)
    v = np.gradient(q, t)
    a = np.gradient(v, t)
    tau = J * a + fr(v) + G * np.sin(q) + rng.normal(0, 0.05, t.size)
    try:
        fs, bb = friction_from_sweeps(sweeps)
        j, g = inertia_and_gravity(q, v, a, tau, fs, bb)
    except NotImplementedError:
        print('-> write the TODO functions first')
        return
    ok = True
    for what, got, want, tol in (('Fs (static friction)', fs, Fs, 0.1), ('b (viscous)', bb, b, 0.25),
                                 ('J (inertia)', j, J, 0.1), ('G (gravity)', g, G, 0.05)):
        good = abs(got - want) <= tol * abs(want)
        print('%-24s got %7.3f  true %6.3f  %s' % (what, got, want, 'ok' if good else 'WRONG'))
        ok &= good
    print('\nALL CHECKS PASSED' if ok else '\nnot yet')
    if ok:
        print('Bonus: fit everything at once (columns [a, tanh(v/0.05), v, sin(q)]) with only the shake')
        print('       data. Compare Fs and b with the two-stage result. Why are they worse?')


if __name__ == '__main__':
    _check()
