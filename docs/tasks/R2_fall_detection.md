# R2: Fall detection ●● 🔴

> **Status 2026-12-06: done by Claude, simulator only** (JP asked for it ahead of S1). What was built,
> and where it differs from the design below:
> - `src/nova_motor_core/src/fall.cpp` (`FallDetector`, no ROS): tilt from the IMU quaternion, or
>   from the accelerometer when there is no orientation. Tilt > `safety.fall.max_tilt_deg` (60°)
>   for `hold_s` (0.1 s) → `externalFault` → DAMP, **once per fall**; re-armed after `rearm_s`
>   (1 s) upright. Invalid samples restart the timer and never decide anything.
> - It runs in the node's IMU callback (own callback group), not inside `tick()`: the fault lands
>   on the next tick (≤ 5 ms later). The controller stays motor-only.
> - It acts in every powered mode (ENABLING, SOFT_START, STANDBY, ACTIVE), not only ACTIVE. In
>   DISABLED it only logs.
> - **Not done: "IMU invalid while ACTIVE → DAMP".** Today a dead IMU is caught by
>   `nova_health expect_sensors` + `nova_supervisor` (≥ 1 s). A fast IMU watchdog in ACTIVE is a
>   follow-up (ask JP).
> - Tests: `test/test_fall.cpp` (10), `tools/tests/test_fake_imu.py` (3), `scripts/sim_fall.sh`
>   (9 scenarios with `tools/fake_imu.py`). Robot check after S1: tilt the base past 60° by hand in
>   STANDBY → DAMP.

**Suggested: anyone after T0, with JP reviewing. Needs: S1 (IMU) to run for real; the code and tests can be written before. Simulator and unit tests.**

## Why
When a walking robot falls, motors that keep fighting (stiff PD toward a standing pose) break gearboxes and hit people. Mature stacks detect the fall early and go soft (damping), so the robot falls like a sack instead. This must happen in the **200 Hz control loop**, not in a slow node.

## Read first
- [MANUAL §5](../MANUAL.md#5-modes-the-state-machine) and [§6](../MANUAL.md#6-every-safety-layer).
- `Controller::safetyChecks()` in [`src/nova_motor_core/src/controller.cpp`](../../src/nova_motor_core/src/controller.cpp), and how `faultToDamp()` is used.
- The research report's fall-detection section ([`docs/research/reports/`](../research/reports/)).

## Design (agree with JP before coding)
- **Input:** the latest sensors observation (`imu`, `imu_valid`) handed to the controller. Today the controller sees only motors. Add a small, lock-free "latest IMU" input in the node and pass it in each tick.
- **Rule:** upright component of gravity in the base frame < 0.7 (tilt > about 45°), OR tilt rate above a threshold while tilted, for N ticks (e.g. 10 = 50 ms) → **latched DAMP**, with event `FALL detected: tilt X deg`.
- **Only in ACTIVE**, and only when `imu_valid`. If the IMU is invalid while ACTIVE → DAMP too, after a short grace (the policy can't work without it).
- **Config:** `safety.fall_tilt_deg`, `safety.fall_ticks`; `0` disables it (bench).

## Steps
1. **Tests first** in `test/test_controller.cpp` with a fake IMU input:
   - upright stays ACTIVE;
   - slowly tilting past the threshold → DAMP within N ticks;
   - a short spike doesn't trigger;
   - an invalid IMU in ACTIVE → DAMP after the grace;
   - disabled by config → nothing.
2. Implement it in `safetyChecks()`.
3. Wire the IMU into the node (subscribe to the sensors observation; hand the latest value to the controller thread without locks).
4. **Simulator:** add a fake IMU publisher (a Python script publishing `source: sensors`) and show the DAMP when you "tilt" it.

## Done when
- [ ] The unit tests pass, the simulator demo is recorded in the PR, and JP has reviewed it.
- [ ] MANUAL §6 has the new row.

## Watch out
- **Never let fall detection move anything.** It only goes to DAMP.
- The thresholds will need tuning on the robot in the gantry. Start conservative (it trips late), and log every near-trip.
