# jp_ws - NOVA lower-body control (Raspberry Pi 5, ROS 2 Jazzy)

One node drives **both legs** of the NOVA humanoid (one CAN channel per leg) at **200 Hz** in
RobStride MIT mode, owns every safety decision, publishes all motor observations and follows
joint position targets. The walking policy runs on a Jetson at 50 Hz and talks to this node over
ROS 2 topics. Independent from `~/gr0x-motor` and `~/gr0x_robot_ws`; do not modify those.

**New here? Read [Status and plan](#status-and-plan-2026-11-22) and [Rules for working on
the hardware](#rules-for-working-on-the-hardware) first.** The rest of this file is reference.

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

## Status and plan (2026-11-22)

### Done and verified on the real right leg
- All 8 right-leg motors answer on can0 (ids 9-16). Feedback is at most 15 ms old, no faults, 27-31 degC.
- Raw ranges of every revolute motor measured by hand -> `measured_ranges_deg` in the config.
- Approximate joint zeros (by eye, from a pose photo) in `calibration/calibration.yaml`.
- Directions set to match the sim.
- Leadscrews zeroed fully retracted, about 10 mm before the hardware collides.
- Powered moves of hip pitch, roll, yaw and the knee with `tools/move.py` at the weak, medium and strong levels: they follow commands and respect limits.
- `tools/slow_test.py` ran a +-5 deg hip yaw sweep cleanly, peak 0.64 Nm.
- Seen once: at the weak level (sim gains, kp 30), lifting the leg made hip pitch lag 20 deg behind its target, which triggered the tracking-error fault -> DAMP. That is correct behaviour. The fix for test moves is higher stiffness (the medium/strong levels).

### Current joint limits (right leg, from the node's startup report)
hip pitch -84.5..+83.5 deg, hip roll -45.3..+18.2 deg, hip yaw +-45.3 deg, knee -99.5..+0.5 deg.
Each limit is the tighter of the config min/max and the measured range minus 6 deg of margin.

### Next steps, in order
1. **Leadscrews (12, 14).** *Waiting on this now.* A power-cycle test, read-only:
   1. node off, `python3 tools/read_leg.py --once`;
   2. e-stop 5 s, release;
   3. `read_leg.py --once` again;
   4. compare motors 12 and 14.
   - Angle unchanged: turn tracking via `state/prismatic_state.yaml` is safe. Run `novactl prismatic-zero` with both leadscrews retracted, add leadscrew moves (mm) to `move.py`, and test 2 / 5 / 10 mm.
   - Angle lost: build a gentle homing (retract at tiny torque until contact, then zero) that runs at each startup.
2. **Ankle (15, 16).**
   - Map the 2-motor parallel ankle to the sim's pitch/roll joints. Needs a photo or sketch of the linkage and the sim's ankle joint definition.
   - Then check directions, measure ranges and enable the motors.
3. **Exact zeros.** Today's zeros are eyeballed. The policy needs the real zero pose to match the sim closely, so build a zeroing jig or a repeatable procedure, then `novactl calibrate`.
4. **PD gains vs the sim.**
   - Don't just raise them.
   - Command the same step in sim and on the real leg, compare the responses, then match the gains (or retrain with the real values).
   - The stiffer gains in `move.py`'s levels are for test moves only; `nova_robot.yaml` keeps the sim gains.
5. **Real-time on the Pi.** The startup report says "not real-time, memory not locked". Do the [real-time setup](#real-time-setup-once) and check `/diagnostics` for `realtime: yes` and low wake-up lateness.
6. **Left leg.** Same steps as the right leg: plug in, enable can1, check communication, measure ranges, set directions, calibrate.
7. **Policy link from the Jetson.**
   - Measure the delay from observation to action.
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
| `move.py make-config`, then `move.py [--speed 10]` | type `knee -10`, `hip_yaw 5`, `all 0`, `show`, `off` | yes |

`move.py` levels (generated to `state/move_<level>.yaml`, right hip + knee only, rest unpowered;
edit the `LEVELS` table at the top of `move.py`):

| level | torque cap hip pitch / roll / yaw / knee | stiffness | max speed | lag fault |
|---|---|---|---|---|
| weak | 12 / 12 / 5 / 8 Nm | kp x1 (sim) | 11 deg/s | 20 deg |
| medium | 22 / 15 / 7 / 22 Nm | kp x2 | 46 deg/s | 23 deg |
| strong | 40 / 20 / 11 / 40 Nm | kp x3 | 86 deg/s | 26 deg |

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

| | name | type |
|---|---|---|
| sub | `/nova/actions` | `nova_msgs/Actions`: `name[]`, `position[]`. Revolute in **rad** (joint space, ankle as pitch/roll), prismatic in **mm**. Any subset; missing joints keep their target. |
| sub | `/nova/estop` | `std_msgs/Bool` (true = latch) |
| pub | `/nova/observations` | `nova_msgs/Observation`, every tick (200 Hz), `source: "motors"`, stamped at measurement. Joints (pos/vel/effort/target/requested/valid) in `observation_order`, raw motors (pos/vel/torque/temp/fault flags/mode/online/enabled), controller mode. The sensors node publishes the IMU/contacts on the **same topic** with `source: "sensors"`; subscribers keep the latest message per source. |
| pub | `/joint_states` | `sensor_msgs/JointState` (prismatic in metres) for RViz/tools |
| pub | `/diagnostics` | 1 Hz: loop timing, bus stats, one readable status line per motor |
| srv | `/nova/control/{enable,arm,disarm,damp,disable,estop,clear_estop,clear_faults,blackbox}` | `std_srvs/Trigger` |
| srv | `/nova/control/{calibrate_zero,prismatic_set_zero}` | `nova_msgs/JointNames` |

QoS: actions are subscribed best-effort (accepts any publisher); observations are published
reliable/depth 1 (accepted by both reliable and best-effort subscribers).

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
* **Torque**: `torque_limit` is written *into* each motor (`limit_torque`) and read back, so
  it caps the PD torque too (the old library only clamped the feed-forward term).
* **Motor watchdog**: `canTimeout` is written into each motor: if the Pi process dies or hangs,
  every motor resets itself after 200 ms.
* **Action watchdog**: ACTIVE without a new action for 100 ms -> DAMP.
* **Faults** (motor fault bits, motor left Run mode, lost feedback for 50 ms, over-temperature,
  joint outside range, tracking error, **over-speed**, leadscrew stall/out of travel, another
  program on the bus) -> the **whole robot** goes to DAMP.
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
* **Power cut / hardware e-stop**: when every motor stops answering, the node goes to DISABLED and
  does nothing until someone calls `enable` again, even after power returns.
* **Boot**: motors stay disabled. Joints must be calibrated and inside their range before
  `enable` is accepted; the robot then soft-starts to the default pose.
* **Position frames**: RobStride motors report 0..2pi after power-on and loop inside +-4pi. The
  node resolves the correct turn using the joint range (revolute), the flat-foot neutral
  (ankles), or the remembered multi-turn angle (leadscrews), and re-resolves after any reboot.

## Leadscrews (prismatic, mm)

* 0 mm = fully retracted, 85 mm max, 8 mm lead -> 10.6 turns. The motor grows turning negative
  (`positive_direction: cw` with `motor_native_positive: ccw`).
* Control: position loop on the Pi, velocity loop in the motor (MIT kp = 0). This works for any
  number of turns. Speed is capped at 5 mm/s, and at 1 mm/s within 3 mm of either end. A stall
  for 1 s -> fault.
* The multi-turn position is saved atomically to `state/prismatic_state.yaml` whenever it
  changes (fsync + rename, safe against power cuts). At boot, saved turns plus the motor's own
  angle give the position back. The screw is not back-drivable, so this holds; if the angle does
  not match (moved by hand while off) the joint becomes UNHOMED and refuses to move.
* First time / after UNHOMED: retract fully, then `novactl prismatic-zero`.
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
