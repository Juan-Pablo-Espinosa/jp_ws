# Task guides

One file per task. Give someone the link to the file: it says why the task matters, what to
read first, the steps, how to test without the robot, and when it is done. The list with
status and suggested owners is [`docs/TASKS.md`](../TASKS.md).

**Everyone starts with [T0: onboarding](T0_onboarding.md).** No task below makes sense before it.

## How every task works

1. **Read** the guide and its "Read first" list. Ask JP your questions before you start.
2. **Branch**: `git checkout -b <your-name>/<task-id>-short-name` (for example `abby/U1-arm-inventory`).
3. **Work in small steps.** Each step must still build and pass `scripts/check_all.sh`.
4. **Test without hardware first**: unit tests, then the simulator (always in your own ROS domain:
   `export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).
5. **Hardware steps only with JP** (or the limb's owner) present, e-stop in hand. The guide says which steps need hardware.
6. **Pull request**: the description says what changed, how you tested it (paste the output), and what is left.
   `scripts/check_all.sh --sim` must pass (CI runs it too).
7. **Write it down**: add a dated line in [`docs/NOTEBOOK.md`](../NOTEBOOK.md), and update the
   MANUAL if you changed how something works.

## Labels used in the guides

| label | meaning |
|---|---|
| ● / ●● / ●●● | small (a day or two) / medium (a week) / large (several weeks) |
| 🟢 | new files only (a script, a package): safe to work on alone |
| 🟡 | touches the node, tools or configs: review by JP |
| 🔴 | touches the safety core (`nova_motor_core`): JP reviews every line, tests first |
| 🔧 | needs the robot for some steps (with JP present) |

## The guides

**Onboarding**
- [T0 Onboarding: course, simulator, first review](T0_onboarding.md) ●

**Upper body** (suggested: Abby + Paige)
- [U1 Arm inventory and config](U1_arm_inventory.md) ● 🟡
- [U2 Upper-body Pi setup](U2_upper_body_pi.md) ●● 🔧
- [U3 Arm joints: directions, ranges, zeros](U3_arm_joints.md) ●● 🔧
- [U4 Arm leadscrews](U4_arm_leadscrews.md) ●● 🔧
- [U5 Arm bench baseline](U5_arm_baseline.md) ●● 🔧
- [U6 Body link: arm state to the leg Pi](U6_body_link.md) ●●● 🟢
- [U7 `check_bus.py` for any limb](U7_check_bus_any_limb.md) ● 🟡

**Sensors and reliability** (suggested: Skye)
- [S0 PD gains settled with training](S0_gains.md) ●● 🔧
- [S1 IMU package (BNO085 + ICM-20948)](S1_imu.md) ●●● 🟢 🔧
- [S2 Two-IMU cross-check and noise](S2_imu_crosscheck.md) ●● 🟢
- [S3 Foot contacts](S3_foot_contacts.md) ●● 🟢 🔧
- [S4 Session logging to the SSD](S4_session_logging.md) ●● 🟢
- [S5 systemd watchdog for the node](S5_systemd_watchdog.md) ●● 🟡
- [S6 Wear report](S6_wear_report.md) ● 🟢
- [S7 Kernel CAN driver bug](S7_can_driver.md) ●● 🔧

**Reliability** (anyone after T0)
- R1 Supervisor: **done** 2026-12-04 (`nova_supervisor`, MANUAL §12)
- [R2 Fall detection](R2_fall_detection.md) ●● 🔴
- [R3 Operator "OK to run" station](R3_operator_ok.md) ●● 🟢
- [R4 Hardware e-stop documentation](R4_estop_docs.md) ● 🔧
- [R5 Real-time kernel trial](R5_rt_kernel.md) ●● 🔧
- [R6 canTimeout read-back](R6_cantimeout_readback.md) ● 🔴
- [R7 Decode motor fault bits](R7_fault_bits.md) ●● 🔴
- [R8 Thermal derating](R8_thermal_derating.md) ●● 🔴
- [R9 Motor bus voltage](R9_bus_voltage.md) ● 🟡
- [R10 Stale-action check](R10_stale_actions.md) ● 🔴
- [R11 ONNX runtime benchmark](R11_onnx_benchmark.md) ●● 🟢
- [R12 Time sync between the Pis](R12_time_sync.md) ●● 🔧
- [R13 ros2_control on the arms](R13_ros2_control_arms.md) ●● 🟡

JP's own tasks (policy runtime, ankle, left leg, training) are listed in `docs/TASKS.md` only.
