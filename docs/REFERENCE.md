# NOVA control: detailed reference

> This was the README until 2026-12-02. The README is now the getting-started guide and
> [`MANUAL.md`](MANUAL.md) is the handbook. This file keeps every detail (safety behaviour,
> topics, policy interface, ros2_control). Its "Status and plan" section is historical: the
> current state is in [`NOTEBOOK.md`](NOTEBOOK.md).

One node drives **both legs** of the NOVA humanoid (one CAN channel per leg) at **200 Hz** in
RobStride MIT mode, owns every safety decision, publishes all motor observations and follows
joint position targets. The walking policy runs on a Jetson at 50 Hz and talks to this node over
ROS 2 topics. Independent from `~/gr0x-motor` and `~/gr0x_robot_ws`; do not modify those.

**All commands in one place: [`docs/COMMANDS.md`](COMMANDS.md)** (what each does, the modes, recipes, troubleshooting).

**Learning the system? Start with [`learning/`](../learning/README.md)** (7 lessons, exercises with self-checks, a simulator - no robot needed).

**Team: start with [`CONTRIBUTING.md`](../CONTRIBUTING.md)** (setup, workflow, hardware rules),
[`docs/ARCHITECTURE.md`](ARCHITECTURE.md) (how it fits, interfaces, invariants) and
[`docs/TASKS.md`](TASKS.md) (who could do what). Check everything without hardware:
`scripts/check_all.sh --sim` (CI runs the same on every pull request).

**What is left, the diary, the latest thinking: [`docs/NOTEBOOK.md`](NOTEBOOK.md).** Working
rules for people and Claude: [`CLAUDE.md`](../CLAUDE.md).

**One library, any limb.** This repo's `nova_robot.yaml` is the LOWER body (namespace `/nova`).
The same packages run the upper body on its own Pi with its own config and namespace
(`config/upper_body.example.yaml`, `namespace:=/nova/upper`; tools follow `NOVA_NS`,
`NOVA_CONFIG`, `NOVA_STATE`). The simulator `nova_sim` runs any of them without hardware.

**New here? Read [Status and plan](#status-and-plan-2026-11-24) and [Rules for working on
the hardware](#rules-for-working-on-the-hardware) first (historical, 2026-11-24).** The rest of this file is reference.

```
src/nova_msgs          Actions / Observation messages, JointNames service
src/nova_motor_core    ROS-free C++ core: RobStride protocol, non-blocking SocketCAN, config,
                       ankle kinematics, leadscrew multi-turn, safety state machine (+ unit tests
                       against simulated motors)
src/nova_control       ROS 2 node, THE config file, launch, systemd units, novactl CLI
src/nova_ros2_control  optional ros2_control front-end (same core, same config) - see below
tools/                 bench scripts: read_leg.py, check_bus.py, slow_test.py, move.py
calibration/           joint zero offsets (written by `novactl calibrate`, committed)
state/                 leadscrew positions, generated test configs, recordings (NOT in git)
docs/                  bench test plan, policy-side prompt (motor manuals: local only, not in git)
```

## Hardware map

| id | right leg (can0) | model | role | powered now |
|---|---|---|---|---|
| 9 | right_hip_pitch | RS04 | revolute | yes |
| 10 | right_hip_roll | RS03 | revolute | yes |
| 11 | right_hip_yaw | RS06 | revolute | yes |
| 12 | right upper leadscrew | RS00 | prismatic, 8 mm/turn, 0-85 mm | **no** (not tested yet) |
| 13 | right_knee_pitch | RS04 | revolute | yes |
| 14 | right lower leadscrew | RS00 | prismatic, 8 mm/turn, 0-85 mm | **no** (not tested yet) |
| 15, 16 | right ankle (2 motors -> pitch + roll) | RS02 | ankle | **no** (`enabled: false`) |

The left leg is ids 1-8 on can1 in the same order. It is **not plugged in** and its bus is
`enabled: false`. Host id 0xFD, 1 Mbit/s. On the PiCAN FD Duo, J1/CAN-A is can1 and J2/CAN-B is can0.

Joint directions follow the sim/URDF (seen from the robot):

| joint | positive means |
|---|---|
| hip_pitch | leg goes BACK |
| hip_roll | leg goes INWARD (outward is negative) |
| hip_yaw | toes go OUTWARD |
| knee_pitch | knee straightens (bending is negative; 0 = straight) |
| leadscrews | 0 mm = fully retracted, positive = longer |

## Status and plan (2026-11-24)

### Done and verified on the real right leg
- All 8 right-leg motors answer on can0 (ids 9-16). Feedback is at most 15 ms old, no faults, 27-31 degC.
- Raw ranges of every revolute motor measured by hand -> `measured_ranges_deg` in the config.
- Approximate joint zeros (by eye, from a pose photo) in `calibration/calibration.yaml`.
- Directions set to match the sim.
- Powered moves of hip pitch, roll, yaw and the knee with `tools/move.py` at the weak, medium and strong levels: they follow commands and respect limits.
- **Leadscrews (12, 14) working:** zeroed fully retracted, direction fixed (`ccw`), they keep their position across a power cut, and the 3-turn power-off test passed (23.92 / 23.95 mm). Lower leadscrew trimmed -0.5 mm (`tools/leadscrew_trim.py`). `move.py` `all 0` includes them, `grow <mm> <pct>` moves both smoothly with no overshoot.
- **Soft start from anywhere:** a joint that is off its limits at boot (seen: hip yaw at 57.5 deg) comes back slowly (<= 0.1 rad/s) to the default pose.
- **CAN watchdog:** `nova-can.service` brings CAN up at boot (restart-ms 100); the node detects a stuck TX, says WHY (no ACK = motor power / bus-off / hung driver, from the kernel's CAN state) and asks the root `nova-can-watchdog.service` to re-initialise a hung interface (up to 3 times, then "reboot the Pi").
- **IsaacLab spec applied** to `nova_robot.yaml`: sim gains, torque caps 120/60/36/17 Nm, default pose, policy targets `passthrough` (like the sim). Leadscrew zero = sim zero, but capped to the hardware (85 mm, never raise it).
- **Limits come from the hardware, not the sim:** the measured range always wins over config min/max.
- **Full-strength lock:** `nova_robot.yaml` refuses `enable` unless launched with `allow_full_strength:=true`; bench configs are capped.
- **Acceleration limits** on bench/ramped targets (no 0.1 -> 90 deg jumps); unnecessary DAMPs removed (a slow or jammed leadscrew holds instead of DAMPing the robot).
- `tools/bench_check.py`: repeatable PASS/FAIL hardware check (overshoot, final error, settle, torque). In the sim hip yaw overshoots ~1.4 deg on a 5 deg step with the sim gains - to be measured on the real leg.
- **Limit brake** (2026-12-01): fast moves toward a limit brake in time instead of hitting the hard stop. `characterize.py` (friction / inertia / noise) and `traj_test.py` (policy-like moves), simulator-tested only so far.
- Unit tests: 67, all passing. Course for new people in [`learning/`](../learning/README.md).
- Seen once: at the weak level, lifting the leg made hip pitch lag 20 deg behind its target -> tracking-error fault -> DAMP. Correct behaviour; use medium/strong for test moves.

### Current joint limits (right leg, from the measured hardware ranges)
hip pitch -84.5..+83.5 deg, hip roll -94.8..+18.2 deg, hip yaw -90.0..+90.0 deg (JP 2026-12-01), knee -99.5..+0.5 deg.
Each limit is the MEASURED hardware range minus 6 deg of margin (config min/max only for joints never measured).

### Next steps, in order
1. **`bench_check.py` on the real leg** with `state/move_weak.yaml`, then medium, then strong. Keep the reports (`state/readings/bench_*`). Check the hip yaw overshoot.
   Then `characterize.py` (strong, twice) and `traj_test.py` (policy level). The full ordered list, with who does what, is in [`docs/NOTEBOOK.md`](NOTEBOOK.md#what-is-left-the-full-list-in-order).
2. **Ankle (15, 16).**
   - Map the 2-motor parallel ankle to the sim's pitch/roll joints. Needs a photo or sketch of the linkage and the sim's ankle joint definition.
   - Then check directions, measure ranges and enable the motors.
   - Run the ankle PD in joint space as torque, like the sim (kp 150, kd pitch 4.81 / roll 1.645). Needs the linkage ratios (N_p = 3 / N_r = 1?) confirmed from CAD.
3. **Exact zeros.** Today's zeros are eyeballed. The policy needs the real zero pose to match the sim closely, so build a zeroing jig or a repeatable procedure, then `novactl calibrate`.
4. **PD gains vs the sim.**
   - Don't just raise them.
   - Command the same step in sim and on the real leg, compare the responses, then match the gains (or retrain with the real values).
   - The stiffer gains in `move.py`'s levels are for test moves only; `nova_robot.yaml` keeps the sim gains.
5. **Real-time on the Pi.** The startup report says "not real-time, memory not locked". Do the [real-time setup](#real-time-setup-once) and check `/diagnostics` for `realtime: yes` and low wake-up lateness.
6. **Left leg.** Same steps as the right leg: plug in, enable can1, check communication, measure ranges, set directions, calibrate.
7. **Policy link from the Jetson.**
   - Measure the delay from observation to action: the Jetson must copy the observation `header.stamp` into the action; `/diagnostics` then shows `obs_to_action_latency` (warns above 20 ms).
   - Confirm the observation has everything the policy uses, especially IMU orientation from the sensors node (not verified yet).
   - See `docs/POLICY_PROMPT.md`.
8. **Before walking.**
   - Fall detection.
   - A fault-injection soak test (motor dropout, policy stop, bus errors).
   - First policy runs in a harness.
   - Limit switches for the leadscrews when the hardware exists.

### Known open questions
- In one recording, hip yaw read 364.6 deg raw and ankle motor 15 read -106 deg. This hasn't been explained yet; re-check when doing the ankle.
- Ankle range: the linkage geometry allows much less than the sim (see Open items at the bottom).

## Rules for working on the hardware

- **E-stop in hand, leg supported, nobody in its path** for every powered test. When the motors go to DAMP or off, the leg sinks.
- **Only one program on the CAN bus.** Stop the node before running `read_leg.py` or `check_bus.py`, and stop the old gr0x services and motor_studio. The node and tools refuse to start when they see another program transmitting.
- **Never re-zero a motor itself** (motor_studio or setzero). Zeros live in software (`novactl calibrate`). Re-zeroing a motor makes `measured_ranges_deg` wrong.
- **Change one thing at a time, smallest step first:** 5 deg before 20, weak before medium, one joint before all.
- **After every edit of `nova_robot.yaml`, regenerate the test configs** (`move.py make-config`, `slow_test.py make-config`). Otherwise the tools refuse to run, because the config hash doesn't match.
- **After any surprise, keep the evidence.** Every fault saves a black-box CSV to `state/blackbox/`, and `novactl blackbox` saves one on demand. `tools/` scripts record to `state/readings/`.
- **No hardware tests in CI or by automation.** Software changes are tested with the unit tests (simulated motors) and with an isolated ROS domain (`ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`), never on can0/can1.

## Bench tools (`tools/`)

Source the workspace first (`source ~/jp_ws/install/setup.bash`).

| script | what | moves motors? |
|---|---|---|
| `read_leg.py [--leg right\|left\|both] [--once]` | live table of raw and joint positions, temperatures, faults; records CSV | no: sends only stop and parameter reads |
| `check_bus.py` | finds which ids answer on which bus and how reliably | no |
| `slow_test.py make-config` / `run --joint J --limit 5` | weak sweep of one joint, 0 -> +limit -> -limit -> 0, hold SPACE to move, stops on contact | yes, weak |
| `bench_check.py [--amp 5] [--screw-mm 10] [--joints knee,...]` | safe, repeatable hardware check: small moves around the default pose, measures overshoot / final error / settle time / torque, PASS or FAIL, report in `state/readings/bench_*` | yes, small |
| `characterize.py [--joints knee] [--amp 15] [--screw-mm 20] [--plan]` / `--reanalyse DIR` | measures each joint, leg hanging free: friction (moving + breakaway/stiction + viscous), inertia, gravity, sensor noise, a `brake_decel` for the limit brake; leadscrews: drag vs speed and the torque cap they need. Report + `params.yaml` (numbers for the policy sim) in `state/readings/char_*`. Best on `move_strong.yaml` | yes, ~6 min, inside the limits |
| `traj_test.py JOINT FROM TO SECONDS [--profile minjerk\|linear]` | a policy-like smooth move (e.g. `knee 0 -60 1.0`) sent at 50 Hz; measures lag, error, overshoot, peak speed/accel, torque, limit-brake/fault events. On `move_policy.yaml` = the final node's behaviour at reduced torque | yes |
| `scripts/check_all.sh [--sim]` | build + all C++ tests + tool tests + course solutions (+ the simulator end-to-end smoke test). Run before every pull request | no |
| `ros2 launch nova_sim nova_sim.launch.py [config_file:=...] [namespace:=...]` | the simulator: real controller + simulated motors (inertia, friction, gravity, hard stops; true values printed). ALWAYS with `ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` | no (simulated) |
| `leadscrew_trim.py JOINT MM` | shift a leadscrew's 0 mm point (negative = shorter), node stopped | no |
| `move.py make-config [--leadscrews]`, then `move.py [--speed 10]` | type `knee -10`, `hip_yaw 5`, `upper 5` (mm), `all 0` (every joint and leadscrew), `grow 40 50` (both leadscrews to 40 mm at 50 % of the level's top speed, smooth, together), `show`, `off` | yes |

`move.py` levels (generated to `state/move_<level>.yaml`, right hip + knee only, rest unpowered;
edit the `LEVELS` table at the top of `move.py`):

| level | torque cap hip pitch / roll / yaw / knee | stiffness | targets | lag fault |
|---|---|---|---|---|
| weak | 12 / 12 / 5 / 8 Nm | sim kp/kd | ramped, max 11 deg/s | 20 deg |
| medium | 22 / 15 / 7 / 22 Nm | sim kp/kd | ramped, max 46 deg/s | 23 deg |
| strong | 40 / 20 / 11 / 40 Nm | sim kp/kd | ramped, max 86 deg/s | 26 deg |
| policy | 40 / 20 / 11 / 40 Nm | sim kp/kd | **like the final node**: straight to the PD + soft stop + limit brake | off |

`policy` is for `traj_test.py` / `characterize.py` (smooth trajectories). `move.py` and
`bench_check.py` refuse it: their typed / step targets would reach the PD as steps.

With `--leadscrews` the two right leadscrews are powered too (motor torque cap / top speed:
weak 1.2 Nm / 5 mm/s, medium 1.5 / 15, strong 2.0 / 30; always 2 mm/s within 3 mm of either end,
travel 0..85 mm). With an 8 mm lead, 1 Nm is up to ~785 N of push, so start weak. A
leadscrew that is slower than asked keeps going (warning `overloaded`); one that does not move at all
for 1 s holds where it is and stops pushing (warning `jammed`) - the robot keeps running. An UNHOMED leadscrew
never moves: retract it fully, then `novactl prismatic-zero <name>` with the node running.

```bash
python3 ~/jp_ws/tools/move.py make-config
# terminal 1
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_medium.yaml
# terminal 2
python3 ~/jp_ws/tools/move.py --speed 15
```
Every level keeps all the node's protections: position limits, rate limit, a torque cap written
into each motor, lag and over-speed faults, and DAMP 150 ms after the script stops sending.
`move.py` refuses to run against the full robot config. `slow_test.py`'s contact detection
misses soft obstacles (a cable stretching) and contact in the first ~6 deg after a start or reversal.

## Build

```bash
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash
colcon build && source install/setup.bash
# unit tests (simulated motors, no hardware):
colcon test --packages-select nova_motor_core && colcon test-result --verbose
```

## Changing a joint range

Edit `measured_ranges_deg` in `nova_robot.yaml`: plain motor degrees as `tools/read_leg.py` shows
them (`motor: [one end, other end]`), then restart the node. The limits in radians, around the
calibrated zero and 6 deg inside both ends, are printed at start-up. No rebuild needed.
(If a motor itself is re-zeroed with motor_studio/setzero_test, measure its range again.)

## Run

**Full strength is locked.** `nova_robot.yaml` has `robot.full_strength: true` (sim torque caps,
up to 120 N*m): the node refuses `enable` with it unless launched with
`allow_full_strength:=true` (robot on the ground / in a harness). On the bench always launch a
config from `tools/move.py make-config` (weak / medium / strong, `full_strength: false`).

**Only one program may talk to the motors.** Stop the others first:
`sudo systemctl stop gr0x-motor my-robot 2>/dev/null` and close motor_studio. The node detects
foreign motor commands on the bus and refuses to enable (or drops to DAMP).

```bash
# CAN up with automatic bus-off recovery (the node never needs sudo)
for i in can0 can1; do sudo ip link set $i down; sudo ip link set $i type can bitrate 1000000 restart-ms 100; sudo ip link set $i up; done

ros2 launch nova_control nova_control.launch.py
novactl status            # live table of every motor and joint (alias below)
```
`alias novactl=~/jp_ws/install/nova_control/lib/nova_control/novactl` (put it in ~/.bashrc).

## Operating it

| command | does | allowed from |
|---|---|---|
| `novactl enable` | clear faults, set MIT mode + CAN watchdog + torque cap (read back and verified), enable, **soft-start** to the default pose, then STANDBY | DISABLED, DAMP |
| `novactl arm` | ACTIVE: follow `/nova/actions` | STANDBY |
| `novactl disarm` | STANDBY: hold current targets | ACTIVE |
| `novactl damp` | DAMP (kp=0, kd=damping) | any enabled |
| `novactl disable` | all motors off (limp) | any |
| `novactl estop` / `clear_estop` | latch software e-stop: DAMP, then DISABLED after 3 s | any |
| `novactl clear_faults` | forget fault flags / revive counters | DISABLED, DAMP |
| `novactl blackbox` | save the last 4 s of every joint/motor to `state/blackbox/*.csv` now | any |
| `novactl calibrate [joints]` | current pose = joint zero, saved to `calibration/` | DISABLED |
| `novactl prismatic-zero [joints]` | current leadscrew position = 0 mm | not moving |
| `novactl move right_knee_pitch 0.3` | publish actions (rad / mm) at 50 Hz until Ctrl+C | - |

Modes: `DISABLED -> ENABLING -> SOFT_START -> STANDBY <-> ACTIVE`, any fault -> `DAMP`.

## Topics and services

All names below are for the lower body (namespace `/nova`). Another instance (e.g. the upper
body, `namespace:=/nova/upper`) has the same names under its own namespace. Since 2026-12-01
`joint_states` is also namespaced: `/nova/joint_states` (was `/joint_states`).

| | name | type |
|---|---|---|
| sub | `/nova/actions` | `nova_msgs/Actions`: `name[]`, `position[]`. Revolute in **rad** (joint space, ankle as pitch/roll), prismatic in **mm**. Any subset; missing joints keep their target. **Only revolute targets refresh the 100 ms action watchdog**: a policy sends every joint every step. |
| sub | `/nova/estop` | `std_msgs/Bool` (true = latch) |
| pub | `/nova/observations` | `nova_msgs/Observation`, every tick (200 Hz), `source: "motors"`, stamped at measurement. Joints (pos/vel/effort/target/requested/valid) in `observation_order`, raw motors (pos/vel/torque/temp/fault flags/mode/online/enabled), controller mode. The sensors node publishes the IMU/contacts on the **same topic** with `source: "sensors"`; subscribers keep the latest message per source. |
| pub | `/nova/joint_states` | `sensor_msgs/JointState` (prismatic in metres) for RViz/tools |
| pub | `/diagnostics` | 1 Hz: loop timing, bus stats, one readable status line per motor |
| srv | `/nova/control/{enable,arm,disarm,damp,disable,estop,clear_estop,clear_faults,blackbox}` | `std_srvs/Trigger` |
| srv | `/nova/control/{calibrate_zero,prismatic_set_zero}` | `nova_msgs/JointNames` |

QoS: actions are subscribed best-effort (accepts any publisher); observations are published
reliable/depth 1 (accepted by both reliable and best-effort subscribers).

## Policy interface (what the Jetson must do)

Matches the IsaacLab training (policy model_4250, spec 2026-11-23):
* Publish `/nova/actions` at 50 Hz with **joint targets q\* = default + 0.25 * a** (the Jetson
  applies default and scale). Revolute in rad, leadscrews in **mm** (sim m * 1000; same 0 as the
  sim, real travel 0..85 mm - sim targets above 85 are cut to 85, never raise that cap).
* **Copy the `header.stamp` of the `/nova/observations` message the action was computed from into
  `Actions.header.stamp`.** The node then measures observation -> action latency exactly (same Pi
  clock) and shows it in `/diagnostics` (`obs_to_action_latency`); above 20 ms (the training
  budget) it warns.
* `safety.policy_targets: passthrough`: q\* goes straight to the PD every tick, unclamped and not
  ramped, exactly like the sim (which saturates torque at the cap). Protection: torque caps
  (RS04 120, RS03 60, RS06 36, RS02 17 N*m), a **soft stop** (within `soft_stop_zone` of a joint
  limit the part of q\* beyond it fades out, so nothing pushes into the hardware stop),
  a **limit brake** (below), over-speed / out-of-range faults, `WARNING ... target jumped` for jumps > 0.5 rad. The
  tracking-error fault is off for passthrough targets (a large gap is normal there).
  The bench tools generate configs with `limited` (clamped + ramped targets).
* Gains and default pose in `nova_robot.yaml` are the SIM values; do not tune them on the robot.
* NOT done yet: ankle PD on the Pi in joint space sending motor torque (spec: N_p = 3, N_r = 1,
  to be confirmed from CAD; the ankle motors are off until then). IMU / base velocity / the rest
  of the observation come from the sensors node and the Jetson, not from this node.

## The config file: `src/nova_control/config/nova_robot.yaml`

Everything about the hardware is in this one file: buses, CAN ids, models, `positive_direction:
cw|ccw` per motor, joint ranges, default pose, kp/kd, target rate cap, damping, torque caps,
leadscrew geometry, ankle mapping, observation order. It is validated completely at start-up.
The launch file reads it from the **source tree**, so edit + restart (no rebuild).
Set `enabled: false` on a bus (or a single motor) to run without it.

## Safety behaviour (what the Pi guarantees)

* **Targets**: non-finite values ignored -> clamped to the joint range -> the target moves at most
  `max_rate` rad/s (default 5 rad/s = 0.1 rad per 50 Hz policy step). A request from 0 to 1.5
  is *followed* at that rate, never jumped to. Target velocity sent to the motor is 0, exactly
  like the sim's PD.
* **Acceleration**: every target the robot follows (policy actions, `move.py`, leadscrews) speeds
  up at most `max_accel` (60 rad/s^2 per joint, 100 mm/s^2 per leadscrew) and brakes in time to
  stop exactly AT the requested position, never past it. A smoothly moving policy target is still
  followed without lag (its speed is estimated from successive actions); only a jump is ramped.
  A request that jumps more than `safety.action_jump_warn` (0.5 rad) between two actions is
  logged (`WARNING: ... target jumped`).
* **Leadscrews reach what is asked**: the motor is driven with the reference's speed
  (feed-forward) plus a position correction, so a 20 mm/s moving target is followed within
  ~0.3 mm instead of trailing it by speed / position_gain (5 mm).
* **Torque**: `torque_limit` is written *into* each motor (`limit_torque`) and read back, so
  it caps the PD torque too (the old library only clamped the feed-forward term).
* **Motor watchdog**: `canTimeout` is written into each motor: if the Pi process dies or hangs,
  every motor resets itself after 200 ms.
* **Action watchdog**: ACTIVE without a new action for 100 ms -> DAMP.
* **Faults** (motor fault bits, motor left Run mode, lost feedback for 50 ms, over-temperature,
  joint outside range, tracking error, **over-speed**, leadscrew out of travel, another
  program on the bus) -> the **whole robot** goes to DAMP.
* **Limit brake** (revolute joints, STANDBY/ACTIVE; `safety.limit_brake_decel`, per joint
  `brake_decel`, rad/s^2): a joint moving toward a limit needs v^2 / (2 decel) to stop. Its target
  stops short of the limit by that distance, and if it is faster than it could stop in time the
  motor itself brakes (MIT velocity target = the allowed speed, kd raised). A fast policy move
  ends AT the limit instead of in the hard stop (model: overrun 0.9 rad -> < 0.06 rad; the hard
  stop is 6 deg past the limit). At rest nothing changes. Event `WARNING ... limit brake`.
  **The decel follows the RUNNING torque cap** (2026-12-02): with the measured `inertia` and
  `gravity` of a joint the brake plans with min(`brake_decel`, 0.5 * (torque_limit - gravity) /
  inertia), at least 5 rad/s^2; without them `brake_decel * torque_limit / full torque`. So bench
  levels (low caps) brake earlier by themselves. The startup log prints the value per joint
  (`limit brake plans with ...`). Right leg values measured 2026-12-02 (`nova_robot.yaml`).
* **Over-speed**: a revolute/ankle joint measured faster than `joint_velocity_limit` (15 rad/s)
  for 15 ms, or any motor whose speed reading is pinned at its model maximum (the reading
  saturates there, so the real speed is unknown) -> fault. Catches runaways and wrong
  directions within ~15 ms instead of waiting for the tracking-error check.
* **Black box**: the last 4 s of every joint (pos/vel/effort/target/request) and every motor
  (raw pos/vel/torque/temp/mode/faults/online/drive/command) are always kept in memory. On any
  fault the recording continues 1 s, then it is written to `state/blackbox/<time>_<reason>.csv`
  (newest 50 kept; the FIRST cause is kept, later ones are only counted). The header carries
  the config file hash, so you know exactly which settings were running.
* **Damping** means kp = 0 and kd > 0: the joint does not hold a position but resists motion like
  a viscous brake, so the leg sinks slowly instead of dropping or snapping.
* **Auto-revive**: in DAMP, motors that *faulted* (not lost) are cleared and re-enabled **into
  damping** (up to 5 tries, every 2 s). Going back to stiff control always needs an operator.
* **Stuck CAN bus (CAN watchdog)**: if the node keeps trying to send and nothing goes out for 1 s,
  it reads the CAN controller state from the kernel (what `ip -d link show` prints, no root) and
  logs `WARNING: CAN TX stuck (<cause>)` with what to do; also in `/diagnostics` and as the reason
  `enable` is refused. Causes:
  - **no ACK** (error-passive): no motor acknowledges - motor power off, e-stop, connector. It
    recovers by itself when the motors get power. One reset after 10 s flushes the stale frames
    still queued from before.
  - **bus-off**: the kernel restarts it (restart-ms 100); reset after 3 s if it does not.
  - **driver hung** (controller reports no errors, nothing goes out; `mcp251xfd` after an e-stop on
    2026-11-23, `dmesg`: `BUG! echo_skb ... is occupied`): reset after 2 s, again every 20 s, at
    most 3 times, then `ERROR: ... reboot the Pi`.
  Resets are done by **`nova-can-watchdog.service`** (root; installed by `src/nova_control/systemd/install_services.sh` as a root-owned copy in `/usr/local/sbin`): the node
  drops `/run/nova-can/request-canX`, the service runs the same steps as `nova-can.service` and
  writes `/run/nova-can/status-canX` (shown in the node's warning). If `ip link set down` hangs
  it says `REBOOT NEEDED` and leaves the interface alone; it never reboots by itself. Without the
  service the node says so once. A reset never causes motion: the motors are already limp (their
  own CAN timeout) and the controller faults to DAMP, which only an operator leaves.
* **Power cut / hardware e-stop**: when every motor stops answering, the node goes to DISABLED and
  does nothing until someone calls `enable` again, even after power returns.
* **Boot**: motors stay disabled. Joints must be calibrated and inside their range before
  `enable` is accepted; the robot then soft-starts to the default pose.
* **Position frames**: RobStride motors report 0..2pi after power-on and loop inside +-4pi. The
  node resolves the correct turn using the joint range (revolute), the flat-foot neutral
  (ankles), or the remembered multi-turn angle (leadscrews), and re-resolves after any reboot.

## Leadscrews (prismatic, mm)

* 0 mm = fully retracted, 85 mm max, 8 mm lead -> 10.6 turns. Right leg: the screw grows when the motor turns POSITIVE (`ccw`, bench 2026-11-23); left leg not verified yet (still `cw`)
  (`motor_native_positive: ccw`).
* Control: position loop on the Pi, velocity loop in the motor (MIT kp = 0). This works for any
  number of turns. Speed is capped at 35 mm/s (main config; ~83 % of the RS00's 42 mm/s protocol limit), acceleration 100 mm/s^2, and at 2 mm/s within 3 mm of either end; speed-loop kd 4. The soft start takes every homed leadscrew to `default_mm` (0); joints outside their limits but inside `measured_ranges_deg` come back at most 5.7 deg/s. Slower than asked (load): the reference waits for the screw (`max_lead_mm`), warning `overloaded`. Not moving at all for 1 s while pushing: JAMMED - that leadscrew holds and stops pushing (a pinched hand, a collision), warning `jammed`, retried when the target changes by > 1 mm or after 3 s. Neither sends the robot to DAMP.
* The multi-turn position is saved atomically to `state/prismatic_state.yaml` whenever it
  changes (fsync + rename, safe against power cuts). At boot, saved turns plus the motor's own
  angle give the position back. The screw is not back-drivable, so this holds; if the angle does
  not match (moved by hand while off) the joint becomes UNHOMED and refuses to move.
* First time / after UNHOMED: retract fully, then `novactl prismatic-zero`.
* Fine-tune the 0 mm point (node stopped): `python3 tools/leadscrew_trim.py right_lowerleg_prismatic -0.5` (max 3 mm, keeps a `.before_trim` backup).
* Limit switches (recommended: one normally-closed switch per limb at the retracted end on Pi
  GPIO) are **not implemented yet**; add them when the hardware exists.

## Real-time setup (once)

```bash
echo "$USER - rtprio 95"        | sudo tee    /etc/security/limits.d/nova-rt.conf
echo "$USER - memlock unlimited" | sudo tee -a /etc/security/limits.d/nova-rt.conf
# log out and back in. Optional, lower jitter: add "isolcpus=3" to /boot/firmware/cmdline.txt
```
The systemd unit already sets `LimitRTPRIO` / `LimitMEMLOCK`. `/diagnostics` shows
`realtime: yes/NO`, loop rate, worst wake-up lateness and tick duration.

## Autostart

```bash
sudo ~/jp_ws/src/nova_control/systemd/install_services.sh   # installs, does not enable
sudo systemctl enable --now nova-can.service nova-control.service
journalctl -u nova-control.service -f
```

## Open items

* Bench-verify everything marked VERIFY in the config: see `docs/BENCH_TESTS.md`.
* Gains, default pose, joint names/order from IsaacLab: see `docs/POLICY_PROMPT.md`.
* **Ankle range**: with crank 29.2 mm / follower 63.2 mm the linkage swings only ~0.96 rad of
  pitch in total (shared with roll); the sim allows +-0.87 pitch / +-0.44 roll. Config ranges are
  set to +-0.30 / +-0.20 until the real range is measured. The policy likely needs the real limits.
* Ankle `model: linkage` exists and is tested, but its geometry is still open; `linear` is used.

## ros2_control (optional front-end)

`nova_ros2_control` is a `hardware_interface::SystemInterface` plugin over the SAME core: same
config file, same calibration, same leadscrew memory, same safety rules and black box. Use it
**instead of** `nova_control` (never both - the node refuses to enable when it sees another
program on the bus).

```bash
ros2 launch nova_ros2_control nova_ros2_control.launch.py     # motors stay DISABLED
ros2 control set_hardware_component_state nova active          # enable -> soft start -> ACTIVE
ros2 control switch_controllers --activate position_controller
ros2 topic pub /position_controller/commands std_msgs/msg/Float64MultiArray "{data: [...]}"
ros2 control set_hardware_component_state nova inactive        # disable (limp)
```

* The URDF `<ros2_control>` block is generated from `nova_robot.yaml`
  (`ros2 run nova_ros2_control nova_description` prints it). Joints are in observation order.
  Interfaces are SI: revolute rad, prismatic **metres**.
* Activation is refused (component stays inactive) for the same reasons as `novactl enable`
  (uncalibrated, offline, out of range...). The reasons are in the log.
* Before ACTIVE, the command interfaces are overwritten with the pose being held, so a stale
  controller command is never applied and ACTIVE starts with no jump.
* A fault -> DAMP, visible as `nova_status/mode` = 5 on `/dynamic_joint_states`. It never
  re-arms by itself: `set_hardware_component_state nova inactive`, then `active`.
* Calibration and leadscrew zeroing: use the stand-alone node (`novactl`), then stop it.
* `controllers.yaml` has `lock_memory: false`: set it `true` only after the real-time setup
  (memlock unlimited) - otherwise controller_manager crashes creating threads.
