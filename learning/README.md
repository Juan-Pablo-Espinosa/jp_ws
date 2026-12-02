# NOVA low-level control: the course

Goal: understand every part of `jp_ws` well enough to change it safely. Read a lesson, then do
its exercise. No step needs the robot: everything runs on your laptop/Pi with the simulator in
`sim/` (real controller code + simulated motors, isolated ROS domain).

Nothing in `learning/` is used by the robot, and colcon ignores this folder (`COLCON_IGNORE`), so
you can break anything in here without consequences.

| # | lesson | exercise |
|---|---|---|
| 1 | [The big picture: what runs where, every file](01_big_picture.md) | read the map, answer the quiz questions 1-5 |
| 2 | [CAN and the RobStride protocol](02_can_and_robstride.md) | `exercises/ex01_decode_feedback.py` |
| 3 | [The control loop and the modes](03_control_loop.md) | `exercises/ex02_ramp.py` |
| 4 | [Positions: zero, direction, turns, limits, leadscrews](04_positions.md) | `exercises/ex03_leadscrew_mm.py`, `ex04_soft_stop.py` |
| 5 | [Safety: faults, DAMP, watchdogs, black box](05_safety.md) | `exercises/ex05_blackbox.py` |
| 6 | [ROS 2 interface, the policy, ros2_control](06_ros_and_policy.md) | `exercises/ex06_obs_printer.py` (runs against the simulator) |
| 7 | [Testing: unit tests, simulator, bench](07_testing.md) | `exercises/ex07_cpp_test/` (write a real C++ test) |
| 8 | [Measuring the real leg: friction, inertia, PD lag, the limit brake](08_measuring_the_leg.md) | `exercises/ex08_limit_brake.py`, `ex09_friction_fit.py` |
| - | [quiz.md](quiz.md) | answers at the bottom |

How to work an exercise:
```bash
cd ~/jp_ws/learning/exercises
python3 ex01_decode_feedback.py      # says what is still wrong, or "ALL CHECKS PASSED"
```
Each file has `TODO` parts for you. Stuck? `exercises/solutions/` has one solution (try first).

Ground rules (same as for the real code):
* Never run anything on `can0` / `can1` from here. The simulator uses no CAN at all.
* Always `export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` before using the
  simulator, so nothing talks to a real node.
* When you change the real code later: change one thing, run `colcon test`, then the simulator,
  then `tools/bench_check.py` on the weak config, in that order.
