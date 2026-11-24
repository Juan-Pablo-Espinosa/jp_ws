#!/usr/bin/env python3
"""SOLUTION of exercise 4: the soft stop for passthrough targets (lessons 3 + 4).

The policy's q* goes straight to the PD and may lie far outside the joint range (the sim saturates
torque there). Inside the range the node must keep q* EXACTLY. As the joint itself gets within
`zone` of a limit, the part of q* beyond that limit must fade out, so at the limit nothing pushes
further into the hardware stop, and beyond the limit the target pulls back.

    q* above hi:  hi + (q* - hi) * w,   w = clip((hi - q) / zone, 0, 1)      (same idea below lo)

Run:  python3 ex04_soft_stop.py
"""


def soft_stop(q_star, q, lo, hi, zone=0.1):
    if q_star > hi:
        return hi + (q_star - hi) * min(max((hi - q) / zone, 0.0), 1.0)
    if q_star < lo:
        return lo + (q_star - lo) * min(max((q - lo) / zone, 0.0), 1.0)
    return q_star


# ------------------------------------------------------------------ checks (do not edit)
def _check():
    lo, hi = -0.79, 0.32
    ok = True
    try:
        cases = [
            ('target inside the range: unchanged', soft_stop(0.1, 0.0, lo, hi), 0.1),
            ('far target, joint far from limit: unchanged', soft_stop(2.0, 0.0, lo, hi), 2.0),
            ('far target, joint 0.05 from limit: half', soft_stop(2.0, hi - 0.05, lo, hi), hi + (2.0 - hi) * 0.5),
            ('far target, joint AT the limit: = limit', soft_stop(2.0, hi, lo, hi), hi),
            ('far target, joint past the limit: = limit', soft_stop(2.0, hi + 0.1, lo, hi), hi),
            ('below: joint at lower limit', soft_stop(-3.0, lo, lo, hi), lo),
            ('below: joint far away: unchanged', soft_stop(-3.0, 0.0, lo, hi), -3.0),
        ]
        for what, got, want in cases:
            good = abs(got - want) < 1e-9
            print('%-48s %8.3f  %s' % (what, got, 'ok' if good else 'WRONG (expected %.3f)' % want))
            ok &= good
    except NotImplementedError:
        print('-> write soft_stop first')
        return
    print('\nALL CHECKS PASSED' if ok else '\nnot yet')
    if ok:
        print('Bonus: with kp 35 and the joint 0.05 rad from the limit, what torque does the PD ask '
              'for with q* = 2.0? Compare with the 60 N*m cap.')


if __name__ == '__main__':
    _check()
