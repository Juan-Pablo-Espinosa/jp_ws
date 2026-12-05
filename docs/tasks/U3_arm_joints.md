# U3: Arm joints: directions, ranges, zeros ●● 🔧

**Suggested: Abby + Paige. Needs: U1, U2. Hardware: yes, with JP. Motors stay limp except in the last steps.**

## Why
The node only enables a joint when it knows three things about it:
- **where its zero is** (calibration);
- **which way is positive** (direction);
- **how far it can go** (the measured range).

Limits always come from the measured hardware, never from the simulator. This is the same procedure that brought up the leg.

## Read first
- [MANUAL §8](../MANUAL.md#8-zeros-directions-and-limits-the-math) (the math) and [§18](../MANUAL.md#18-bringing-up-a-new-joint-or-a-new-limb) (the steps).
- [`docs/BENCH_TESTS.md`](../BENCH_TESTS.md): the leg's version of these tests.

## Steps, per joint, node STOPPED (motors limp)
1. **Native direction** (once per motor type). Run `python3 tools/read_leg.py`, turn the output counter-clockwise by hand, and see whether the raw value increases. Compare with `motor_native_positive` in the config.
2. **Range.** Move the joint by hand to both mechanical ends, slowly. Note `min` / `max` from `read_leg.py`, then fill in `measured_ranges_deg: joint: [one end, other end]`.
3. **Zero**, using the node in DISABLED mode:
   ```bash
   ros2 launch nova_control nova_control.launch.py config_file:=$NOVA_CONFIG namespace:=/nova/upper
   ```
   Pose the joint at its URDF zero (ask JP whether a zeroing tool exists for that joint), then:
   ```bash
   NOVA_NS=/nova/upper novactl calibrate <joint>
   ```
4. **Direction.** Move the joint by hand in the URDF-positive direction: `novactl status` must show it increasing. If not, flip `positive_direction`.
5. **Power-cycle test.** Cut motor power and restore it: the joint must read the same angle.
6. **Restart the node.** The printed limits must make sense: 6° inside both ends.

## Then, with power (JP present, e-stop in hand)
7. `python3 tools/move.py make-config --leadscrews`, then launch with `$NOVA_STATE/move_weak.yaml`.
8. `python3 tools/slow_test.py` for one joint (hold-to-run), then `bench_check.py --joints <joint>` on weak.

## Done when
- [ ] Every arm joint has a measured range, a zero and a verified direction, written in the config with the date and who measured it.
- [ ] `bench_check.py` passes at weak for every joint.

## Watch out
- **Use `joint_limits()` in `tools/move.py`, not your head**, when computing limits for reversed joints. This went wrong once on the leg.
- A motor re-zeroed in motor_studio invalidates its measured range. **Never re-zero a motor itself.**
