#!/usr/bin/env python3
"""SOLUTION - Exercise 8: the limit brake (lesson 8).

A joint (hip yaw with a leg: J = 0.6 kg m^2, kp 35, kd 2.17, cap 36 N m) is pushed by the policy
far past its upper limit hi = 0.79 rad. The soft stop alone lets momentum carry it ~0.9 rad past
the limit, into the hard stop (0.105 rad past the limit). Write the brake:

  braking_distance(v, a)         distance needed to stop from speed v at deceleration a
  allowed_speed(d_left, a)       fastest speed from which it can still stop within d_left (>= 0)
  brake(target, q, v, hi, a, cap, kd)  -> (target, v_cmd, kd_cmd) sent to the motor
      only the UPPER limit here (v > 0 toward hi). Two parts, like controller.cpp:
      1. if target > hi - braking_distance(v, a): target = soft_stop(target, q, hi - d) (given)
      2. if v > allowed_speed(hi - q, a) + 0.1: the motor brakes:
             v_cmd = allowed_speed(hi - q, a), kd_cmd = max(kd, min(cap / 1.0, 40))
         otherwise v_cmd = 0, kd_cmd = kd

Run:  python3 ex08_limit_brake.py
"""
import math


def soft_stop(target, q, hi, zone=0.1):        # given (exercise 4), upper side only
    if target > hi:
        return hi + (target - hi) * min(max((hi - q) / zone, 0.0), 1.0)
    return target


def braking_distance(v, a):
    return v * v / (2.0 * a)


def allowed_speed(d_left, a):
    return math.sqrt(2.0 * a * max(d_left, 0.0))


def brake(target, q, v, hi, a, cap, kd):
    if v <= 0:
        return target, 0.0, kd
    d = braking_distance(v, a)
    if target > hi - d:
        target = soft_stop(target, q, hi - d)
    va = allowed_speed(hi - q, a)
    if v > va + 0.1:
        return target, va, max(kd, min(cap / 1.0, 40.0))
    return target, 0.0, kd


# ------------------------------------------------------------------ checks (do not edit)
def _simulate(use_brake, a=30.0, J=0.6, kp=35.0, kd=2.17, cap=36.0, hi=0.79):
    x = v = 0.0
    highest = -9.0
    for k in range(600):                       # 3 s of 5 ms ticks
        t = soft_stop(hi + 3.0, x, hi)         # the policy pushes 3 rad past the limit
        vc, kdc = 0.0, kd
        if use_brake:
            t, vc, kdc = brake(t, x, v, hi, a, cap, kd)
        for _ in range(10):                    # the motor's own loop, 2 kHz
            tau = max(-cap, min(cap, kp * (t - x) + kdc * (vc - v))) - 0.05 * v
            v += tau / J * 0.0005
            x += v * 0.0005
        highest = max(highest, x)
    return highest - hi, x - hi


def _check():
    ok = True

    def expect(what, good, got=''):
        nonlocal ok
        print('%-52s %s %s' % (what, 'ok' if good else 'WRONG', got))
        ok &= good

    try:
        expect('braking distance 3 rad/s at 30 rad/s^2 = 0.15', abs(braking_distance(3.0, 30.0) - 0.15) < 1e-9)
        expect('braking distance does not care about the sign', abs(braking_distance(-3.0, 30.0) - 0.15) < 1e-9)
        expect('allowed speed with 0.15 rad left = 3 rad/s', abs(allowed_speed(0.15, 30.0) - 3.0) < 1e-9)
        expect('allowed speed past the limit = 0', allowed_speed(-0.05, 30.0) == 0.0)
        t, vc, kdc = brake(0.0, 0.0, 0.5, 0.79, 30.0, 36.0, 2.17)
        expect('slow and far from the limit: untouched', (t, vc, kdc) == (0.0, 0.0, 2.17), (t, vc, kdc))
        t, vc, kdc = brake(3.0, 0.70, 3.0, 0.79, 30.0, 36.0, 2.17)
        expect('3 rad/s, 0.09 left: motor brakes, kd 36', abs(kdc - 36.0) < 1e-9 and abs(vc - math.sqrt(2 * 30 * 0.09)) < 1e-6,
               (round(vc, 3), kdc))
        over0, _ = _simulate(False)
        over1, end1 = _simulate(True)
        expect('without the brake it hits the hard stop (%.3f rad past)' % over0, over0 > 0.105)
        expect('with the brake: < 0.06 rad past the limit (%.3f)' % over1, over1 < 0.06)
        expect('and it ends AT the limit, not bouncing (%.3f)' % end1, abs(end1) < 0.01)
    except NotImplementedError:
        print('-> write the TODO functions first')
        return
    print('\nALL CHECKS PASSED' if ok else '\nnot yet')
    if ok:
        print('Bonus: set a = 100 in _simulate. Overrun? Now a = 10: what happens to a fast move that')
        print('       is NOT going to hit the limit? (cost of a too-conservative brake_decel)')


if __name__ == '__main__':
    _check()
