#!/usr/bin/env python3
"""SOLUTION of exercise 2: the target ramp (lesson 3). Write rampStep yourself.

The node moves a bench/ramped target toward the goal every 5 ms tick:
  * speed never above vmax, acceleration never above amax
  * it brakes in time and STOPS AT the goal (never past it)
  * goal_v = how fast the goal itself moves: a smoothly moving goal is followed without lag

Hints (this is how controller.cpp does it):
  err   = goal - pos
  brake = the fastest speed from which you can still stop within |err|   (v^2 = 2 a d)
  vdes  = goal_v + sign(err) * brake, clipped to +-vmax
  change vel toward vdes by at most amax*dt, then pos += vel*dt
  if this tick would reach/cross the goal: pos = goal, vel = goal_v

Run:  python3 ex02_ramp.py
"""
import math


def ramp_step(goal, goal_v, vmax, amax, dt, pos, vel):
    """-> (new_pos, new_vel)"""
    err = goal - pos
    adt = amax * dt
    brake = -0.5 * adt + math.sqrt(0.25 * adt * adt + 2.0 * amax * abs(err))  # stop in whole ticks
    vdes = max(-vmax, min(vmax, goal_v + math.copysign(brake, err)))
    vel += max(-adt, min(adt, vdes - vel))
    nxt = pos + vel * dt
    if (goal - pos) * (goal - nxt) <= 0.0:   # reaches/crosses the goal this tick
        return goal, max(-vmax, min(vmax, goal_v))
    return nxt, vel


# ------------------------------------------------------------------ checks (do not edit)
def _check():
    dt, vmax, amax = 0.005, 5.0, 60.0
    ok = True
    try:
        # 1) a jump 0.1 -> 1.5 rad (the "policy lag" case)
        pos, vel, last_p, last_v = 0.1, 0.0, 0.1, 0.0
        peak_v = peak_a = 0.0
        highest = -9.0
        for _ in range(400):
            pos, vel = ramp_step(1.5, 0.0, vmax, amax, dt, pos, vel)
            v = (pos - last_p) / dt                  # measured from POSITION, as the joint sees it
            peak_v = max(peak_v, abs(v))
            peak_a = max(peak_a, abs(v - last_v) / dt)
            last_p, last_v = pos, v
            highest = max(highest, pos)
        for what, good in (('arrives at 1.5', abs(pos - 1.5) < 1e-9),
                           ('never past 1.5 (no overshoot)', highest <= 1.5 + 1e-9),
                           ('speed <= vmax (%.2f)' % peak_v, peak_v <= vmax + 1e-9),
                           ('accel <= ~amax (%.1f)' % peak_a, peak_a <= amax * 1.15)):
            print('%-40s %s' % (what, 'ok' if good else 'WRONG'))
            ok &= good
        # 2) follow a goal moving at 1 rad/s, updated only every 4 ticks (a 50 Hz policy)
        pos, vel, worst = 0.0, 0.0, 0.0
        goal = 0.0
        for i in range(600):
            if i % 4 == 0:
                goal = 1.0 * i * dt
            pos, vel = ramp_step(goal, 1.0, vmax, amax, dt, pos, vel)
            if i > 200:
                worst = max(worst, abs(goal - pos))
        good = worst < 0.03
        print('%-40s %s' % ('follows a moving goal (lag %.3f rad)' % worst, 'ok' if good else 'WRONG (lags)'))
        ok &= good
    except NotImplementedError:
        print('-> write ramp_step first')
        return
    print('\nALL CHECKS PASSED' if ok else '\nnot yet')
    if ok:
        print('Bonus: set goal_v = 0 in check 2 and see how much it lags. Why?')


if __name__ == '__main__':
    _check()
