# 7. Testing: unit tests, simulator, bench

Change -> test in this order. Each level catches what the one before cannot.

## 1. Unit tests (seconds, no ROS, no hardware)
```bash
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash
colcon build && colcon test --packages-select nova_motor_core nova_ros2_control
colcon test-result --verbose      # what failed and why
./build/nova_motor_core/test_controller --gtest_filter='*Prismatic*'   # just some tests
```
`test/fake_bus.*` simulates the motors: they answer CAN frames like real RobStrides and have
simple physics (inertia, friction, torque cap, external torque, `stuck`). A test builds a `Rig`
(config + fake buses + Controller), runs ticks with `r.run(n)`, and checks what happened.
Every bench surprise today became a test (e.g. `PrismaticBogusFirstReadingAfterPowerCutIsRechecked`).

## 2. The simulator (package `src/nova_sim`: the real controller + simulated motors + ROS)
The simulated motors have inertia, friction, gravity and hard stops at the measured ranges; the
true values are printed at start. `learning/sim/*.sh` are shortcuts.
```bash
cd ~/jp_ws/learning/sim && ./build.sh          # once
./run_sim.sh ~/jp_ws/state/move_medium.yaml      # terminal 1
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 ~/jp_ws/tools/move.py                    # terminal 2: works exactly like on the robot
python3 ~/jp_ws/tools/bench_check.py             # or the bench check
```

## 3. The bench (real leg, supported, e-stop in hand)
1. `python3 tools/read_leg.py --once` (read-only: are all motors there?)
2. Node with `state/move_weak.yaml`, then `python3 tools/bench_check.py`
   -> report in `state/readings/bench_*/report.txt`: overshoot, final error, settle, torque.
3. Same with `move_medium.yaml`, then `move_strong.yaml`.
4. Keep the reports: comparing them over time shows wear, loose parts, wrong changes.
5. Full strength (`nova_robot.yaml`) only with the robot on the ground / in a harness:
   `allow_full_strength:=true`.

## 4. One command for all of it, and CI
`scripts/check_all.sh` builds and runs every C++ test, the tool tests (`tools/tests/`) and the
course solutions; `--sim` adds `scripts/sim_smoke.sh`: the simulator driven by the real tools
(lower body bench_check + traj_test, and the upper-body example under `/nova/upper`). GitHub runs
the same on every pull request (`.github/workflows/ci.yml`): red = do not merge.

Exercise: `exercises/ex07_cpp_test/` - write a real C++ unit test against the controller.
