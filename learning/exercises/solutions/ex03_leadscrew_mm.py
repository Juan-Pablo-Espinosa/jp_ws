#!/usr/bin/env python3
"""SOLUTION of exercise 3: leadscrew length and turn tracking (lesson 4).

    mm = sign * (theta_abs - zero_theta) / (2*pi) * lead_mm          (lead 8 mm per turn)

After a power-off the motor only knows its angle WITHIN one turn (0..2pi). The node saved
theta_abs (all the turns) before. At boot it picks the turn k so that
    reading + 2*pi*k  is closest to the saved theta_abs,
and accepts it only if that is within 0.6 rad; otherwise the screw was moved while off -> UNHOMED.

Run:  python3 ex03_leadscrew_mm.py
"""
import math


def leadscrew_mm(theta_abs, zero_theta, sign, lead_mm=8.0):
    return sign * (theta_abs - zero_theta) / (2 * math.pi) * lead_mm


def resolve_after_boot(saved_theta_abs, reading, tol=0.6):
    """-> the continuous angle (reading + 2*pi*k), or None if it does not match (UNHOMED)."""
    k = round((saved_theta_abs - reading) / (2 * math.pi))
    theta = reading + 2 * math.pi * k
    return theta if abs(theta - saved_theta_abs) <= tol else None


# ------------------------------------------------------------------ checks (do not edit)
def _check():
    ok = True

    def expect(what, got, want, tol=1e-3):
        nonlocal ok
        good = (got is None and want is None) or (got is not None and want is not None and abs(got - want) <= tol)
        print('%-52s %-10s %s' % (what, 'None' if got is None else '%.3f' % got,
                                  'ok' if good else 'WRONG (expected %s)' % want))
        ok &= good

    try:
        z = -0.0001918
        expect('3 turns out, sign +1 -> mm', leadscrew_mm(z + 6 * math.pi, z, +1), 24.0)
        expect('quarter turn, sign -1 -> mm', leadscrew_mm(z - math.pi / 2, z, -1), 2.0)
        saved = z + 6 * math.pi + 2.0          # 24 mm + 2.5 mm, saved before power-off
        reading = (saved % (2 * math.pi))      # what the motor says after power-on (0..2pi)
        expect('power-cycle: same angle comes back', resolve_after_boot(saved, reading), saved)
        expect('power-cycle: reading 0 (bogus) -> UNHOMED', resolve_after_boot(saved, 0.0), None)
        expect('turned 1/3 turn by hand while off -> UNHOMED', resolve_after_boot(saved, reading + 2.0), None)
        expect('small noise 0.05 rad -> still fine', resolve_after_boot(saved, reading + 0.05), saved + 0.05)
    except NotImplementedError:
        print('-> fill in the TODO functions first')
        return
    print('\nALL CHECKS PASSED' if ok else '\nnot yet')
    if ok:
        print('Bonus: why can the node NOT detect a screw turned by exactly one full turn while off?')


if __name__ == '__main__':
    _check()
