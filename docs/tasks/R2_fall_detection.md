# R2: Fall detection ●● 🔴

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
