# NOVA Control Manual

The complete handbook for the NOVA humanoid's control library: what every part is, why it is
built that way, and **what to do in every situation**. Read Part I once to understand the
system; use Part II when you are at the robot; look things up in Part III.

> **Before you touch hardware**, read the [golden rules](#golden-rules) and the
> [playbooks](#17-situation-playbooks-if-x-happens-do-y). Every number in this manual was measured
> or decided on a date; when the robot changes, update the number here and in `docs/NOTEBOOK.md`.

| You want... | Go to |
|---|---|
| to get it running for the first time | [`README.md`](../README.md) (getting started), then [Hardware setup](#15-hardware-setup-from-a-blank-pi) |
| every command with its options | [`docs/COMMANDS.md`](COMMANDS.md) |
| a guided course with exercises | [`learning/`](../learning/README.md) |
| to know what is left / the diary | [`docs/NOTEBOOK.md`](NOTEBOOK.md) |
| a task to work on | [`docs/TASKS.md`](TASKS.md) |
| interfaces and invariants for developers | [`docs/ARCHITECTURE.md`](ARCHITECTURE.md) |
| what other humanoid teams do, with sources | [`docs/research/reports/`](research/reports/) |

---

## Contents

**Part I: Understand**
1. [The robot and its computers](#1-the-robot-and-its-computers)
2. [The leg, joint by joint](#2-the-leg-joint-by-joint)
3. [The motors: RobStride in MIT mode](#3-the-motors-robstride-in-mit-mode)
4. [The software: packages and the 200 Hz loop](#4-the-software-packages-and-the-200-hz-loop)
5. [Modes: the state machine](#5-modes-the-state-machine)
6. [Every safety layer](#6-every-safety-layer)
7. [Configuration files](#7-configuration-files)
8. [Zeros, directions and limits: the math](#8-zeros-directions-and-limits-the-math)
9. [Leadscrews](#9-leadscrews)
10. [Soft stop and the limit brake](#10-soft-stop-and-the-limit-brake)
11. [CAN and the CAN watchdog](#11-can-and-the-can-watchdog)
12. [The health monitor (heartbeat)](#12-the-health-monitor-heartbeat)
13. [The simulator](#13-the-simulator)
14. [Measuring the leg: what the numbers mean](#14-measuring-the-leg-what-the-numbers-mean)

**Part II: Do**

15. [Hardware setup from a blank Pi](#15-hardware-setup-from-a-blank-pi)
16. [A bench session, start to finish](#16-a-bench-session-start-to-finish)
17. [Situation playbooks: if X happens, do Y](#17-situation-playbooks-if-x-happens-do-y)
18. [Bringing up a new joint or a new limb](#18-bringing-up-a-new-joint-or-a-new-limb)
19. [Changing a limit, a gain or a torque cap](#19-changing-a-limit-a-gain-or-a-torque-cap)
20. [Before the first policy run](#20-before-the-first-policy-run)

**Part III: Reference**

21. [Measured numbers](#21-measured-numbers-right-leg)
22. [PD gains: do we need to tune them?](#22-pd-gains-do-we-need-to-tune-them)
23. [ros2_control: where we stand](#23-ros2_control-where-we-stand)
24. [File map](#24-file-map)
25. [Glossary](#25-glossary)
26. [Lessons learned the hard way](#26-lessons-learned-the-hard-way)

---

## Golden rules

1. **One program per CAN bus.** Two programs commanding the same motors is undefined and dangerous.
2. **E-stop in hand, limb supported, nobody in its path** for every powered test.
3. **Simulator first, then weak, then medium, then strong.** One joint before all, 5° before 20°.
4. **Never full strength on the bench** (`allow_full_strength:=true` is for the harness only).
5. **Never raise the leg leadscrew max (85 mm).** Never re-zero a motor itself (motor_studio): zeros live in software.
6. **Limits come from the measured hardware**, never from the simulator.
7. **After any surprise, keep the evidence**: black box (`state/blackbox/`), reports (`state/readings/`), and a line in the notebook.
8. **Change one thing at a time** and regenerate the bench configs after every config edit.

---

# Part I: Understand

## 1. The robot and its computers

```mermaid
flowchart TB
  J["Jetson<br/>vision, language: NOT real-time"]
  subgraph LP["Lower-body Pi 5 · namespace /nova"]
    S["sensors node<br/>IMU, foot contacts (planned, S1)"]
    P["leg policy .onnx<br/>50 Hz (planned)"]
    C["nova_control<br/>200 Hz, owns the legs' safety"]
  end
  subgraph UP["Upper-body Pi 5 · namespace /nova/upper"]
    CU["nova_control<br/>200 Hz, owns the arms' safety"]
  end
  J -- "walk velocity, mode" --> P
  J -- "arm goals" --> CU
  S -- "IMU" --> P
  S -- "IMU (fall detection)" --> C
  C -- "joints, mode" --> P
  P -- "joint targets" --> C
  C -- "can0: right leg, ids 9-16<br/>can1: left leg, ids 1-8" --> LM[("16 leg motors")]
  CU -- "can0 / can1: arms, ids 17+" --> AM[("arm motors")]
```

**2 Pis, 2 control nodes, 4 CAN buses.** Each Pi calls its own buses `can0`/`can1`; they are
different physical wires. Arm motor ids start at 17, so a config loaded on the wrong Pi can never
command a leg motor (a unit test enforces it).

**Why it is split this way:**
- **Real-time stays on the Pis.** The sensors, the policy and the motors sit together, so latency is low and steady, and walking never depends on how busy the Jetson is.
- **Each Pi owns its motors.** Nothing else ever sends CAN frames to them. One owner means one place where safety is decided.
- **One library, any limb.** What a Pi drives is ONLY its config file plus its ROS namespace. There is no limb-specific code in the core.

## 2. The leg, joint by joint

Right leg on `can0` (the left leg is ids 1-8 on `can1`, same order, not plugged in yet).

| id | joint | motor | peak torque | role | range (measured, after 6° margin) |
|---|---|---|---|---|---|
| 9 | `right_hip_pitch` | RS04 | 120 N·m | revolute | −84.5° … +83.5° |
| 10 | `right_hip_roll` | RS03 | 60 N·m | revolute | −94.8° … +18.2° |
| 11 | `right_hip_yaw` | RS06 | 36 N·m | revolute | −90.0° … +90.0° |
| 12 | `right_upperleg_prismatic` | RS00 | 17 N·m | leadscrew, 8 mm/turn | 0 … 85 mm |
| 13 | `right_knee_pitch` | RS04 | 120 N·m | revolute | −99.5° … +0.5° |
| 14 | `right_lowerleg_prismatic` | RS00 | 17 N·m | leadscrew, 8 mm/turn | 0 … 85 mm |
| 15, 16 | right ankle (2 motors → pitch + roll) | RS02 | 17 N·m | parallel linkage | enabled 2026-12-06; per-motor limits (RL_TRAINING_NOTES §2) |

**Directions** follow the simulator/URDF, seen from the robot:

| joint | positive means |
|---|---|
| hip pitch | leg goes BACK |
| hip roll | leg goes INWARD |
| hip yaw | toes go OUTWARD |
| knee | straightens (0 = straight, bending is negative) |
| leadscrews | longer (0 mm = fully retracted) |

**The knee** straightens onto its limit at +0.5° with no hard stop right behind it, so it is the
only joint we deliberately drive past a limit in a test (the limit-brake test, §10).

**The ankle** is a 2-motor parallel linkage. The linkage geometry allows much less motion than
the simulator (about 0.96 rad of pitch in total, shared with roll), so the config limits it to
±0.30 / ±0.20 rad until it is measured. Its PD must run in joint space as torque (task J3).

**Mapping the ankle (`tools/ankle_explore.py`).** Run it with the node stopped and the motors limp. Move the foot by hand through everything it can do, and it records both encoders. Its report gives:
- provisional zeros (foot flat);
- each motor's range;
- how the motors couple for pitch and for roll, checked against the config's signs;
- the motor-per-foot-angle matrix (`ankle_linear`), fitted from poses where you type the measured foot angle;
- the foot's workspace.

It changes nothing: you copy the numbers into the config yourself.

## 3. The motors: RobStride in MIT mode

Every joint motor is a RobStride quasi-direct-drive actuator (motor + small planetary gearbox,
back-drivable). We use **MIT mode**: each command frame carries five numbers and the **motor
itself** runs the PD loop at high rate:

```
torque = kp · (p_target − p) + kd · (v_target − v) + t_ff        (clipped at the motor's torque limit)
```

What this means in practice:
- **The stiffness lives in the motor.** The Pi only sends targets and gains at 200 Hz, and the motor closes the loop much faster. This is why a stiff loop never rings: a Pi-side loop at 200 Hz did ring on a light joint (lesson §26).
- **We normally send `v_target = 0`**, like the simulator's PD. Only the limit brake sends a non-zero velocity, to slow a joint down near a limit.
- **The torque limit is written INTO the motor** (`limit_torque`) at enable and read back. That way it caps the PD torque too, not just the feed-forward.
- **The motor has its own watchdog** (`canTimeout`, written at enable: 200 ms). If the Pi goes silent, every motor resets (goes limp) by itself.
- **The motor sends ranges, not units.** Command and feedback are 16-bit values scaled by the model's hardware ranges, e.g. RS04 ±15 rad/s, ±120 N·m, kp 0-5000, kd 0-100. Configured limits are only used to clamp values, never to pack them. (The old library mixed these up: a 1 rad/s limit was sent as 15 rad/s. Ours does not; see `protocol.cpp`.)
- **Position after power-on** is reported in 0…2π, and the motor wraps within ±4π. The node works out which turn the joint is on from its range (revolute joints), the flat-foot pose (ankle) or the remembered multi-turn angle (leadscrews).
- **First frame after power-on.** A motor that just powered on reports raw 0 in its very first frame. You will see "outside range" or "position jumped … re-resolving" once; the node handles it.

## 4. The software: packages and the 200 Hz loop

| package | what | ROS? |
|---|---|---|
| `nova_motor_core` | protocol, CAN, config loader + validation, **the controller (all logic)**, black box, simulated motors for tests | **no** |
| `nova_control` | the ROS node (threads, topics, services, files), the configs, `novactl`, `nova_health`, systemd units | yes |
| `nova_sim` | the simulator: the real controller + simulated motors | yes |
| `nova_ros2_control` | optional ros2_control front-end over the same core | yes |
| `nova_msgs` | `Observation`, `Actions`, `JointNames` | yes |
| `tools/` | Python bench tools | yes |

**Why the core has no ROS:**
- It is unit-tested against simulated motors in milliseconds (100 C++ tests).
- Every front-end (the node, ros2_control, the simulator) runs the exact same safety code.

**Inside the node: the threads and one control tick:**
```mermaid
flowchart LR
  A["/nova/actions<br/>/nova/control/* services"] --> EX["executor threads"]
  IMU["/nova/observations<br/>source sensors (IMU)"] --> FD["fall detector<br/>(own callback group)"]
  subgraph CT["control thread · 200 Hz · SCHED_FIFO · pinned to core 3"]
    direction TB
    t1["read every CAN frame, decode feedback"] --> t2["CAN watchdog: is anything going out?"]
    t2 --> t3["operator requests: enable, arm, damp ..."] --> t4["safety checks: lost feedback, faults,<br/>temperature, range, over-speed"]
    t4 --> t5["mode logic: soft start, standby, active, damp"]
    t5 --> t6["targets: clamp + ramp (bench) or passthrough (policy)<br/>→ soft stop → limit brake · leadscrew position loop"]
    t6 --> t7["MIT frames out"]
  end
  EX -- "inbox (never waits)" --> CT
  FD -- "externalFault" --> CT
  t7 --> CAN[("CAN bus → motors")]
  CT -- "snapshot" --> PT["publish thread"]
  PT --> O["/nova/observations every tick<br/>/joint_states · /diagnostics 1 Hz"]
  PT --> F["state/prismatic_state.yaml"]
  CT -- "on a fault" --> BB["black-box thread<br/>state/blackbox/*.csv"]
```

**Topics and services** (lower body; the upper body uses the same names under `/nova/upper`):

| | name | notes |
|---|---|---|
| sub | `/nova/actions` | `nova_msgs/Actions`: joint targets, rad (revolute) and mm (leadscrews). **Send every joint every step**: only revolute targets refresh the 100 ms action watchdog |
| sub | `/nova/estop` | `std_msgs/Bool`, true = latch the software e-stop |
| pub | `/nova/observations` | every tick, stamped at measurement: joints, motors, mode, last event |
| pub | `/nova/joint_states` | for RViz (prismatic in metres) |
| pub | `/diagnostics` | 1 Hz: `/nova/controller` (loop timing, real-time, config hash), `/nova/bus/*`, `/nova/motor/*` |
| pub | `/nova/health` | from `nova_health`: one robot-wide OK/WARN/ERROR (§12) |
| srv | `/nova/control/{enable,arm,disarm,damp,disable,estop,clear_estop,clear_faults,blackbox}` | `std_srvs/Trigger` |
| srv | `/nova/control/{calibrate_zero,prismatic_set_zero}` | `nova_msgs/JointNames` |

## 5. Modes: the state machine

```mermaid
stateDiagram-v2
  direction LR
  [*] --> DISABLED
  DISABLED --> ENABLING: enable
  DAMP --> ENABLING: enable
  ENABLING --> SOFT_START: caps written and read back
  SOFT_START --> STANDBY: default pose reached
  STANDBY --> ACTIVE: arm
  ACTIVE --> STANDBY: disarm
  ENABLING --> DAMP: fault
  SOFT_START --> DAMP: fault, damp, e-stop
  STANDBY --> DAMP: fault, damp, e-stop
  ACTIVE --> DAMP: fault, no actions 100 ms, fall, e-stop
  DAMP --> DISABLED: disable, or 3 s after an e-stop
  STANDBY --> DISABLED: disable
  ACTIVE --> DISABLED: disable
```
Any mode → DISABLED on `disable`, and when **all** motors go silent (power cut / hardware e-stop).

| mode | motors | what it does |
|---|---|---|
| DISABLED | off (limp) | reads positions; waits for `enable` |
| ENABLING | being enabled | MIT mode, CAN timeout, torque cap written + read back |
| SOFT_START | stiff | every joint goes slowly (≤ 5.7°/s) to the default pose, even from outside its limits |
| STANDBY | stiff | holds the default pose; ignores revolute targets (leadscrews still move) |
| ACTIVE | stiff | follows `/nova/actions` |
| DAMP | kp = 0, kd > 0 | soft: resists motion like a brake, the leg sinks slowly; **never** leaves by itself |

**DAMP is the safe state.** Every fault anywhere sends the **whole robot** there. Faults never
clear themselves into motion. Auto-revive only re-enables a *faulted* motor **into damping**.

## 6. Every safety layer

From the outermost (hardware) to the innermost. **Each has a test or a tool guard.**

```mermaid
flowchart LR
  subgraph fast["inside nova_control · checked every 5 ms"]
    W1["no new targets for 100 ms<br/>(ACTIVE)"]
    W2["motor silent 50 ms, fault bits,<br/>too hot, out of range, over-speed"]
    W3["fall: base tilt over 60° for 0.1 s"]
  end
  subgraph slow["outside · about 1 s"]
    H["nova_health<br/>reports only"] --> SV["nova_supervisor<br/>can only call damp"]
    HB["heartbeats: operator OK,<br/>Jetson, policy ..."] --> SV
  end
  OP["operator: novactl damp / estop"]
  W1 & W2 & W3 --> D(["DAMP<br/>motors soft, leg sinks slowly,<br/>only the operator leaves it"])
  SV --> D
  OP --> D
  M["each motor: no CAN frame for 200 ms"] --> L(["that motor goes limp by itself"])
  E["hardware e-stop button"] --> PC(["motor power cut,<br/>no software involved"])
```

| layer | triggers on | does | where |
|---|---|---|---|
| hardware e-stop (power cut) | button | motors lose power → node goes DISABLED, stays there after power returns | wiring; `controller.cpp` |
| motor CAN timeout | no frame for 200 ms (Pi dead/hung) | motor resets (limp) by itself | written at enable |
| motor torque cap | any command | torque never above the cap (written into the motor, read back) | ENABLING |
| full-strength lock | `nova_robot.yaml` without `allow_full_strength:=true` | `enable` refused | config + launch |
| config validation | any bad value | node refuses to start, says which | `config.cpp` |
| calibration / range check | joint uncalibrated or outside its range at enable | `enable` refused | `motorUsable()` |
| soft start | every enable | slow move to the default pose | mode logic |
| action watchdog | ACTIVE, no new revolute target for 100 ms (150 bench) | DAMP | `controller.cpp` |
| lost feedback | enabled motor silent 50 ms | fault → DAMP | safety checks |
| motor fault bits | over-current, over-temp, encoder, under-voltage… | fault → DAMP | safety checks |
| temperature | ≥ 70 °C warn, ≥ 85 °C fault | warn / DAMP | safety checks |
| out of range | joint 0.15 rad beyond its range | fault → DAMP | safety checks |
| over-speed | > 15 rad/s for 15 ms, or speed reading pinned at the model max | fault → DAMP | safety checks |
| tracking error | bench levels: target − position too large | fault → DAMP | safety checks |
| target clamp + ramp | bench levels | targets kept in range, speed ≤ max_rate, accel ≤ 60 rad/s² | targets |
| soft stop | any mode with targets | the part of a target beyond a limit fades out within 0.1 rad of it | targets |
| limit brake | moving toward a limit too fast to stop | target stops short by v²/2a; motor brakes itself | §10 |
| another program on the bus | foreign MIT frames for our motors | refuse enable / DAMP | frame decode |
| CAN watchdog | nothing goes out for 1 s | says why; asks the root service to reset a hung interface | §11 |
| leadscrew guards | overloaded / jammed / out of travel / unhomed | slow down / hold / fault / refuse to move | §9 |
| black box | any fault | last 4 s + 1 s after, every joint + motor → CSV | `state/blackbox/` |
| fall detection | base tilt > 60° for 0.1 s (IMU from the sensors node; no IMU = inactive) | fault → DAMP, once per fall; re-arms after 1 s upright | `fall.cpp`, `safety.fall` |
| health monitor | anything unhealthy anywhere | one robot-wide ERROR on `/nova/health` (reports, never commands) | §12 |
| supervisor | health ERROR > 1 s, health silent, a heartbeat silent (operator, Jetson…) | DAMP (its only power); blocks re-enabling while it lasts | §12 |
| bench tool guards | unsafe config (full strength, stale, steps on the policy level) | the tool refuses to run | `tools/` |

**Fall detection** (2026-12-06, `fall.cpp`, `safety.fall` in the config):
```mermaid
stateDiagram-v2
  direction LR
  [*] --> ARMED
  ARMED --> OVER: tilt above 60°
  OVER --> ARMED: back below 60° within 0.1 s
  OVER --> FALLEN: 0.1 s above → fault → DAMP (once)
  FALLEN --> ARMED: upright (below 50°) for 1 s
```
Invalid IMU samples (imu_valid false, bad quaternion, free fall) restart the timers and never
decide anything. No IMU = nothing happens. In DISABLED it only logs. Test without the IMU:
`tools/fake_imu.py`, `scripts/sim_fall.sh`.

## 7. Configuration files

| file | what | in git? |
|---|---|---|
| `src/nova_control/config/nova_robot.yaml` | **everything about the lower body**: buses, ids, models, directions, measured ranges, joint limits, gains, default pose, torque caps, safety, leadscrews, ankle, observation order | yes |
| `src/nova_control/config/upper_body.example.yaml` | the arms (placeholder values) | yes |
| `calibration/calibration.yaml` | joint zeros (raw motor angle at joint zero) | yes |
| `state/prismatic_state.yaml` | leadscrew multi-turn positions (written atomically by the node) | **no** |
| `state/move_{weak,medium,strong,policy}.yaml` | bench configs generated by `move.py make-config` | no |
| `state/readings/`, `state/blackbox/` | reports, raw data, black boxes | no |

**`nova_robot.yaml` is the full robot** (full strength, locked). On the bench always run a
generated bench config. The bench configs are copies of `nova_robot.yaml` with:
- torque caps lowered (the level table);
- target speed and acceleration capped;
- targets `limited` (clamped and ramped), except `policy`, which keeps `passthrough` like the final robot;
- every motor of the other side unpowered.

They carry the main config's hash: **edit `nova_robot.yaml` → the bench configs are stale →
the tools refuse them → run `move.py make-config --leadscrews` again.**

The launch file reads configs from the **source tree**: edit + restart, no rebuild.

## 8. Zeros, directions and limits: the math

```
joint angle  = sign · (motor angle − zero)          sign = +1 (ccw) or −1 (cw)
limits       = from measured_ranges_deg [a, b] (raw motor degrees), 6° margin each side:
               sign·(a + 6 − zero) … sign·(b − 6 − zero)     (swapped if sign = −1)
```
Example, hip yaw: zero 177.43°, `cw` (sign −1), range [81.43, 273.43] → limits −90.00 … +90.00°.

- **Zeros** are measured by putting the joint in its zero pose and running `novactl calibrate <joint>`. Today's zeros were posed by eye: good to a few degrees. A zeroing jig would make them exact (not a task yet).
- **Directions** are checked by hand: move the joint in its URDF-positive direction and its reading must increase.
- **Ranges** are measured by moving each joint by hand to both mechanical ends (`read_leg.py`). The measured range always wins over config min/max.
- **Use the code, not your head.** `mv.joint_limits()` in `tools/move.py` does this math. Doing it by hand with a reversed joint went wrong once (lesson §26).

## 9. Leadscrews

The upper and lower leg lengths are set by leadscrews driven by RS00 motors:
- 8 mm per turn, 0-85 mm (≈ 10.6 turns).
- Not back-drivable: they keep their position when powered off.

**What happens to each leadscrew when the node starts:**
```mermaid
flowchart TD
  S["node starts: reads state/prismatic_state.yaml"] --> Z{"ever zeroed<br/>and homed?"}
  Z -- no --> U["UNHOMED: refuses to move"]
  Z -- yes --> M{"position typed by hand?<br/>(leadscrew_set.py)"}
  M -- yes --> N["takes the motor turn nearest to the typed mm,<br/>prints typed vs real, clears the flag → HOMED"]
  M -- no --> V{"last save taken<br/>while still?"}
  V -- "no: it was moving<br/>(crash / power cut)" --> U
  V -- yes --> C{"saved angle and motor angle<br/>agree within 0.6 rad?"}
  C -- yes --> H["HOMED: saved turn + the motor's own angle"]
  C -- "no: turned while off" --> U
  U --> FIX["fix (node stopped): leadscrew_set.py screw mm<br/>or retract fully + novactl prismatic-zero"]
```

- **Control**: a position loop on the Pi and a speed loop in the motor (MIT kp = 0). This works for any number of turns.
- **Speed**: capped at 35 mm/s in the main config and 5 / 15 / 30 mm/s for weak / medium / strong. Always 2 mm/s within 3 mm of either end. Acceleration ≤ 100 mm/s².
- **Torque caps**: weak 1.2, medium 1.5, strong 2.0 N·m.
  - Measured drag: upper 0.67-0.84 N·m, lower about 0.5 N·m.
  - Below about 1.37 N·m the upper screw stalls at speed; 0.4 N·m jammed them.
  - With an 8 mm lead, 1 N·m pushes up to about 785 N: treat them with respect.
- **Memory**: the multi-turn position is saved atomically to `state/prismatic_state.yaml` whenever it changes. At boot, saved turns + the motor's angle give the position back (the motor's angle always wins inside a turn; the saved number only picks the turn).
  - Saved positions are marked **still** or **moving**. The file says "moving" as soon as a move starts. If the last save was taken while moving (the node or the power stopped mid-move), the turn count may be whole turns off: the screw starts **UNHOMED** (2026-12-06).
  - If the saved and real angles don't match by more than 0.6 rad (screw turned while off): **UNHOMED**.
  - UNHOMED refuses to move. Fix: `tools/leadscrew_set.py <screw> <mm>` (type its measured position; the node takes the nearest turn) or retract + `prismatic-zero` (COMMANDS §10).
  - The screw is not back-drivable (bench): it does not slide under load while off. A limit switch at the retracted end (homing at every start) is still planned before walking.
- **Guards**:
  - **Slower than asked** ("overloaded"): the reference waits for the screw.
  - **Not moving for 1 s while pushing** ("jammed"): it holds and stops pushing, then retries.
  - **Out of travel**: fault.
  - The robot does not go to DAMP for a slow or jammed screw.
- **Zeroing**: retract fully → `novactl prismatic-zero <name>`. To fine-tune by a few mm: `tools/leadscrew_trim.py` with the node stopped.
- **85 mm is the hardware max and must never be raised** (fully extended is close to crashing).

## 10. Soft stop and the limit brake

A policy can ask for anything. Two layers make sure a joint arrives AT its limit, never in the hard stop 6° behind it:

1. **Soft stop.** Within `soft_stop_zone` (0.1 rad) of a limit, the part of the target beyond the limit fades out. Nothing pushes into the stop at rest.
2. **Limit brake.** A joint moving at speed v toward a limit needs v²/(2·a) to stop.
   - **The target is pulled back** to stop short of the limit by that braking distance.
   - **If the joint is already faster** than it could stop in time, the **motor brakes**: MIT velocity target = the allowed speed, and kd raised (capped at 40).
   - **Stiff braking runs in the motor's own fast loop**, not on the Pi, so it doesn't ring.

**The deceleration it plans with** (since 2026-12-02) follows the torque cap that is actually
running:
```
a = min( brake_decel (ceiling) ,  0.5 · (torque_cap − gravity) / inertia )   , at least 5 rad/s²
```
`inertia` and `gravity` are measured by `characterize.py`, and **the largest inertia seen** is
used: a too-small inertia makes the brake start too late (a unit test with a 10× heavier plant overran).
Bench levels (low caps) therefore brake earlier by themselves. The startup log prints the value
per joint (`limit brake plans with …`).

| level | hip pitch | hip roll | hip yaw | knee |
|---|---|---|---|---|
| weak | 5 | 5 | 39 | 6.6 rad/s² |
| strong / policy | 17.8 | 5 | 60 | 60 rad/s² |

**Proven on the real leg (2026-12-02):** hip yaw 0 → 87° in 0.6 s (163°/s peak) stopped 3.1°
before its limit, with no overshoot. **The decisive test, a target beyond the limit**, is
the knee test:
```bash
python3 tools/traj_test.py knee -40 40 0.6 --profile linear --past-limit   # policy level
```
PASS needs ≤ 1.5° past the limit. `--past-limit` is allowed only for the knee.

| run | peak speed | furthest past the +0.5° limit | verdict |
|---|---|---|---|
| simulator, 0.6 s | 131°/s | 0.14° | PASS |
| simulator, 0.4 s | 191°/s | 0.29° | PASS |
| **real knee, 0.6 s (2026-12-03)** | 135°/s | **0.27°** | **PASS** |
| **real knee, 0.4 s (2026-12-03)** | 178°/s | **0.47°** | **PASS** |

A target 39.5° beyond the limit, at policy speed, and the knee stopped within half a degree.

## 11. CAN and the CAN watchdog

- **Bus**: 1 Mbit/s classic CAN, one bus per limb.
  - Brought up at boot by `nova-can.service` with `restart-ms 100`, so the kernel recovers from bus-off by itself.
  - Host id 0xFD.
- **Everything non-blocking**: a full TX queue drops the frame and counts it. The loop never stalls on I/O.
- **Stuck TX**: if the node keeps trying to send and nothing goes out for 1 s, it reads the controller state from the kernel (netlink, what `ip -d link show` prints) and says WHY:

| cause | means | what happens |
|---|---|---|
| **no ACK** (error-passive) | no motor acknowledges: motor power off, e-stop, connector | recovers by itself when the motors get power; one reset after 10 s flushes stale frames |
| **bus-off** | wiring / termination / short | kernel restarts it in 100 ms; reset after 3 s if not |
| **driver hung** | controller reports no errors, nothing goes out (mcp251xfd bug) | reset after 2 s, every 20 s, max 3, then "reboot the Pi" |

- **Resets** are done by the root service `nova-can-watchdog` (the node never runs as root):
  - The node drops `/run/nova-can/request-canX`.
  - The service runs the same steps as `nova-can.service` and writes `/run/nova-can/status-canX`.
  - If `ip link set down` hangs, it writes `REBOOT NEEDED` and leaves that bus alone. It never reboots by itself.
- **A reset never causes motion**: the motors are already limp (their own timeout) and the controller is in DAMP.

**Known driver bug.** There is an open Raspberry Pi 5 kernel regression in `mcp251xfd`
(raspberrypi/linux#6644): under load the driver logs `mcp251xfd_handle_tefif() returned -22` or
`can_put_echo_skb: BUG! echo_skb 0 is occupied`, then traffic stops. **This Pi logged exactly
that** (`echo_skb … occupied`, in `mcp251xfd_handle_tefif`) on 2026-12-02 at 17:48. Our watchdog
handles it, but the real fix is a kernel without the regression. That is task S7.

## 12. The health monitor (heartbeat)

`nova_health` (one per Pi) is the robot-wide heartbeat. It **reports and never commands**: the
controller already makes every safety decision, and a slow, non-real-time monitor must never
fight it.

```bash
ros2 run nova_control nova_health --print
ros2 run nova_control nova_health --ros-args -p instances:="['/nova','/nova/upper']" -p expect_sensors:=true
ros2 topic echo /nova/health
```

```mermaid
flowchart LR
  N1["/nova/observations<br/>(every control node)"] --> H["nova_health<br/>2 Hz · reports only"]
  SN["sensors node<br/>(expect_sensors)"] --> H
  PI["the Pi: under-voltage, CPU temperature,<br/>disk, CAN REBOOT NEEDED"] --> H
  H -- "/nova/health: OK / WARN / ERROR" --> SV["nova_supervisor"]
  H --> DG["/diagnostics → rqt_robot_monitor"]
  HB["heartbeats (std_msgs/Header)<br/>/operator/ok, /jetson/heartbeat ..."] --> SV
  SV -- "ERROR over 1 s · health silent 2 s ·<br/>a heartbeat silent" --> DA(["/nova/control/damp"])
```

| watches | ERROR when | WARN when |
|---|---|---|
| each control node (`instances`) | no observations for 0.5 s (dead/hung), motor lost, motor fault bits, motor ≥ 80 °C, bus error | < 150 Hz, DAMP, motor ≥ 70 °C, feedback > 30 ms old, not real-time, wake-up > 1 ms late |
| sensors (`expect_sensors`) | silent 0.2 s, IMU invalid | < 150 Hz |
| the Pi | **under-voltage now**, CPU ≥ 82 °C, CAN `REBOOT NEEDED` | under-voltage happened, CPU ≥ 75 °C, < 2 GB disk, load > 90 % |

Outputs:
- `/nova/health`: one `DiagnosticStatus` at 2 Hz, carrying the worst problems. Its arrival is the monitor's own heartbeat.
- `/diagnostics`: one entry per component, for `rqt_robot_monitor`.

**Rule for anything that starts motion** (a policy, the Jetson, a UI): read `/nova/health`, and refuse to start or stop asking when it is ERROR or missing.

### The supervisor: acting on health and heartbeats

`nova_supervisor` (one per Pi) is the part that **acts**, and it can do exactly one thing: call `<ns>/control/damp`. It never enables, arms or moves anything; a unit test checks that the only service it knows is `damp`.

```bash
ros2 run nova_control nova_supervisor                                   # health only
ros2 run nova_control nova_supervisor --ros-args \
    -p heartbeats:="['/operator/ok:0.3', '/jetson/heartbeat:0.5']"      # + heartbeats (std_msgs/Header)
ros2 topic echo /nova/supervisor                                        # its verdict + every input's age
```

| it DAMPs the robot when... | default |
|---|---|
| `/nova/health` is ERROR for longer than `health_error_s` | 1.0 s |
| `/nova/health` is silent for `health_timeout_s` (the monitor died) | 2.0 s |
| a heartbeat is silent longer than its own timeout, or never arrived | per topic |

- **When it acts.** Only while an instance is stiff (SOFT_START, STANDBY, ACTIVE). In DISABLED or DAMP there is nothing to stop.
- **Startup grace.** For `startup_grace_s` (3 s) after it starts, missing inputs are tolerated.
- **After a trip,** the operator re-enables as usual. If the problem is still there, the soft start is DAMPed again at once, so **you cannot run while it lasts**.
- **Heartbeats** are any `std_msgs/Header` topic. A heartbeat that stops is the safe way to build a software e-stop: the operator station sends "OK to run" while a button is held (task R3).
- **Its own heartbeat** is `/nova/supervisor` (2 Hz).
- **Where its checks stop.** The fast checks stay in the 200 Hz controller (action watchdog, faults, limits, fall detection). The supervisor adds the slow, robot-wide ones.
- **How it was tested.** `tools/tests/test_supervisor.py` (logic) and `scripts/sim_supervisor.sh`, which drives 8 scenarios against the real controller in the simulator. Both run in `check_all.sh --sim` and CI.

> **2026-12-02 finding:** the lower-body Pi logged **111 under-voltage events** since boot
> (Dec 1), still happening that night. Fix the Pi's power: the official 27 W (5 V / 5 A) supply,
> or a 5 V / 5 A DC-DC from the robot battery, with short thick wires. Under-voltage on a Pi
> causes SD-card corruption, USB/SPI glitches and resets, and may explain some CAN trouble.

## 13. The simulator

`nova_sim` runs **the real controller** against simulated motors. The simulated plant has inertia, Coulomb and viscous friction, stiction, gravity, and hard stops at the measured ranges. It uses the same topics and services, so every tool works on it.

```bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # EVERY terminal (isolation)
ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/state/move_policy.yaml
```

- At start it prints the true plant (so you can check `characterize.py` against known values) and the same startup report as the real node.
- It matches the real knee lag (140 vs 145 ms). It is a check, not the truth: **limits never come from it**.
- `scripts/sim_smoke.sh` drives three end-to-end scenarios; CI runs it on every push.

## 14. Measuring the leg: what the numbers mean

| number | formula / meaning | ours |
|---|---|---|
| **PD lag** | ≈ kd / kp: how far the joint trails a moving target | hip pitch 0.24 s, knee 0.094 s, yaw 0.062 s |
| **gravity sag** | gravity torque / kp: how far a joint hangs below its target | knee 4.3° at −80°, hip pitch ~11° at 80° |
| **damping ratio ζ** | (kd + b) / (2·√(kp·J)): < 1 can overshoot, > 1 is sluggish | pitch 1.5, roll 2.0, yaw 0.8, knee 1.0 |
| **stiction** | breakaway / moving friction: > 1 → slow moves stick and slip | 1.5-2.2× on every joint |
| **braking decel** | 0.5 · (cap − gravity) / J | §10 |

The PD lag and the gravity sag are **physics of the gains**. The simulator has them too, and the policy
learns them. On the policy level they are reported, not failed. The policy trains with the same
gains, so changing gains means retraining (§22).

**Tools:**
- `bench_check.py`: PASS/FAIL health of every joint (overshoot, final error, settle, torque).
- `characterize.py`: friction, inertia, gravity and noise per joint, plus leadscrew drag. Run it **twice**: numbers that move by more than 20 % are not settled.
- `traj_test.py`: policy-like moves (lag, tracking, overshoot, torque, events); `--past-limit` for the knee brake test.

---

# Part II: Do

## 15. Hardware setup from a blank Pi

> Items marked **[JP: fill in]** need a photo or a measured fact from the robot.

**Bill of materials (per Pi):**
- Raspberry Pi 5 (8 GB), active cooler, 64 GB+ SD card (or the 2 TB USB-C SSD for logs).
- PiCAN FD Duo ISO HAT (2 × MCP2518FD, isolated), 40 MHz oscillator.
- **Pi power: 5 V / 5 A** (official 27 W supply, or a 5 V / 5 A DC-DC from the battery). **Separate from the motor supply.**
- Motor supply **[JP: fill in voltage / current, fuse]**, through the **hardware e-stop**. The e-stop cuts motor power and is **independent of the Pi** (confirmed by JP, 2026-12-03). The Pi has its own power source.
- CAN cables (twisted pair CAN-H/CAN-L + GND), **120 Ω termination at both ends** of each bus (the PiCAN has a jumper for its end; the last motor or a terminator plug at the other end **[JP: confirm]**).

**Step 1: OS.** Raspberry Pi Imager → Ubuntu Server 24.04 LTS 64-bit. Set hostname, user and SSH.

**Step 2: PiCAN.** Add to `/boot/firmware/config.txt` (exactly what the leg Pi has):
```
dtparam=spi=on
dtoverlay=mcp251xfd,spi0-0,oscillator=40000000,interrupt=25
dtoverlay=mcp251xfd,spi0-1,oscillator=40000000,interrupt=05
```
Reboot, then check:
```bash
ip -br link show type can
dmesg | grep mcp251xfd
```
You should see both interfaces, and `successfully initialized` twice.
**Mapping:** `spi0.1 → can0` = J2/CAN-B = right leg; `spi0.0 → can1` = J1/CAN-A = left leg.

**Step 3: ROS 2 Jazzy** (ros-base) from packages.ros.org, plus `python3-numpy python3-yaml python3-colcon-common-extensions`.

**Step 4: the workspace.**
```bash
git clone https://github.com/Juan-Pablo-Espinosa/jp_ws.git ~/jp_ws
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
scripts/check_all.sh --sim            # must end ALL CHECKS PASSED
```

**Step 5: services and permissions.**
```bash
sudo src/nova_control/systemd/install_services.sh          # installs, enables nothing
sudo systemctl enable --now nova-can.service nova-can-watchdog.service
echo "$USER - rtprio 95"        | sudo tee    /etc/security/limits.d/nova-rt.conf
echo "$USER - memlock unlimited" | sudo tee -a /etc/security/limits.d/nova-rt.conf   # then log out/in
```

**Step 6: first contact** (motors powered, nothing enabled):
```bash
python3 tools/check_bus.py --skip-power      # every expected id answers?
python3 tools/read_leg.py --once             # positions + temperatures
```

**Step 7: bring up the joints**: [§18](#18-bringing-up-a-new-joint-or-a-new-limb).

**Upper-body Pi:** the same steps with its own config (`upper_body.yaml`, ids 17+), its own
`NOVA_STATE`, and `namespace:=/nova/upper`. Plus the wired Ethernet link to the lower-body Pi
(task U6).

## 16. A bench session, start to finish

```bash
# 0. code changed? (node stopped)
cd ~/jp_ws && scripts/check_all.sh && source install/setup.bash
# 1. nothing else on the bus, CAN healthy, watchdog running
ip -s -d link show can0 ; systemctl is-active nova-can-watchdog
ps aux | grep -E "nova_control|gr0x" | grep -v grep
# 2. bench configs fresh (after any nova_robot.yaml edit)
python3 tools/move.py make-config --leadscrews --ankle
# 3. health monitor in its own terminal
ros2 run nova_control nova_health --print
# 4. node with the level you need (motor power ON first)
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml
# 5. the tool (move.py / bench_check / characterize / traj_test / ankle_test / showcase):
#    which level each one needs: docs/COMMANDS.md section 0
# 6. end: tool 'off' (leg supported) → Ctrl+C the node → motor power off
```
Write down the report paths and add a line to `docs/NOTEBOOK.md`.

## 17. Situation playbooks: if X happens, do Y

**Startup**

| situation | do |
|---|---|
| `CAN TX stuck (no ACK)` at launch | motor power is off / e-stop pressed / connector. Power the motors; it recovers. Then restart the node |
| `CAN TX stuck (driver hung)` | wait: the watchdog resets it (`journalctl -u nova-can-watchdog`). `REBOOT NEEDED` → reboot the Pi. Check `dmesg \| grep mcp251` and note it (kernel bug, §11) |
| `CAN watchdog service not running` | `sudo systemctl enable --now nova-can-watchdog` |
| `memory not locked`, `NOT real-time` | fine on the bench; for policy runs do the real-time setup (§15 step 5) |
| "outside range" / "position jumped … re-resolving" right after motor power-on | normal once (first frame after boot reports 0). If it repeats: check the zero and the range |
| `UNHOMED` leadscrew | retract it fully, `novactl prismatic-zero <name>` |
| tool says the config is **stale** | `move.py make-config --leadscrews`, restart the node |
| `enable` refused: `offline` | power, cable, id: `check_bus.py --skip-power` (node stopped) |
| `enable` refused: `not calibrated` | §8: pose the joint, `novactl calibrate <joint>` (DISABLED) |
| `enable` refused: `outside its range` | move the joint by hand into its range, or fix the zero/range |
| `another program on the bus` | stop it (old gr0x services, motor_studio, a second node) |

**While moving**

| situation | do |
|---|---|
| anything looks wrong | **e-stop first**, think later. Then `novactl blackbox` |
| robot went to DAMP | `novactl status` shows the reason; the black box is in `state/blackbox/`. Fix the cause, then `enable` |
| `no action for 100/150 ms` | the publisher stopped or sends only leadscrew targets: send every revolute joint every step |
| `lag fault` (bench) | the joint can't follow: too weak (level), blocked, or too fast. Look at the leg, then a stronger level only if weak passes |
| `over-speed` | something drove the joint fast: wrong direction? runaway? Check direction before anything else |
| `limit brake` warning | the brake caught a fast approach to a limit: expected in brake tests, a policy smell otherwise |
| a leadscrew `jammed` / `overloaded` | obstacle, or the torque cap is too low for that speed (§9); it holds safely |
| a joint sags several degrees | gravity / kp: normal with the sim gains (§14) |
| motor ≥ 70 °C | stop and let it cool; check for a joint fighting gravity at a pose for long |
| `/nova/health` ERROR: under-voltage | fix the Pi's power supply before continuing |

**After an e-stop or a crash**

| situation | do |
|---|---|
| hardware e-stop pressed | node goes DISABLED and stays. Release, check the leg, `enable` again (soft start) |
| CAN dead after an e-stop, `ip link set down` hangs | reboot the Pi (driver bug) |
| every CAN program hangs, Ctrl+C does nothing, tools print nothing | the SPI/CAN driver crashed. Check `journalctl -k -b \| tail -30` for `bus-off` storms and an `spi` kernel trace, then reboot. Known trigger: transmitting on a port with **nothing plugged in** (2026-12-04, check_bus on the empty can1). Keep unused ports down: `sudo ip link set can1 down` |
| the leg hit something | black box + photo + notebook line; re-run `bench_check` on weak before anything else |

## 18. Bringing up a new joint or a new limb

1. **Config**: the motor in the config (bus, id, model, role) with `enabled: true`. Arm ids are 17+.
2. **Communication**: `check_bus.py`, `read_leg.py --once`: the id answers, temperatures are sane.
3. **Native direction** (once per motor type): turn the output CCW by hand; raw increases → `ccw`.
4. **Zero**: pose the joint at its URDF zero → `novactl calibrate <joint>`.
5. **Direction**: move it in URDF-positive → reading increases, else flip `positive_direction`.
6. **Range**: both mechanical ends by hand with `read_leg.py` → `measured_ranges_deg`.
7. **Power-cycle test**: the same angle after cutting and restoring motor power.
8. **Slow test**: `slow_test.py` (hold-to-run, weak).
9. **bench_check**: weak → medium → strong.
10. **characterize** twice, then put `inertia`, `gravity` and `brake_decel` in the joint's config.
11. **traj_test** on the policy level, then `--past-limit` (knee-like joints only).

For a new limb (the arms): copy `upper_body.example.yaml`, run with
`NOVA_NS=/nova/upper NOVA_CONFIG=… NOVA_STATE=~/jp_ws/state/upper`, and use `namespace:=/nova/upper`
on the node. No code changes.

## 19. Changing a limit, a gain or a torque cap

| change | how | then |
|---|---|---|
| joint range | edit `measured_ranges_deg` (raw degrees) | restart; check the printed limits |
| torque cap | `torque_limit` per motor (full robot) or the `LEVELS` table in `move.py` (bench) | `make-config`, weak first |
| gains kp/kd | the joint's entry in `nova_robot.yaml` | **the policy must be retrained with them** (§22) |
| limit brake | `brake_decel` (ceiling), `inertia`, `gravity` per joint | startup log shows the new decel; `traj_test` near the limit |
| safety timings | `safety:` block | unit tests (`scripts/check_all.sh`), simulator, weak |

Always: `scripts/check_all.sh` → `move.py make-config --leadscrews` → simulator → weak on the robot. Note it in the notebook.

## 20. Before the first policy run

All hardware numbers the training needs (signs, measured limits, the ankle map, gains, friction,
what to randomize): [`RL_TRAINING_NOTES.md`](RL_TRAINING_NOTES.md).

- [ ] Gains, action scale, default pose and observation order are **identical** in training and on the robot. Ideally one file is read by both.
- [ ] Policy run on the Pi with ONNX Runtime: inference time measured (expect < 1 ms for an MLP), its own core below the control thread.
- [ ] The observation builder is checked element by element against IsaacLab with recorded data (joint order, scales, last action, gait clock).
- [ ] Sim2sim: the deploy code runs the policy in MuJoCo before the robot.
- [ ] The actuator model in training has the measured friction (static = breakaway, dynamic = moving), armature, torque-speed limits and a command delay. Latency is randomized around the measured `obs_to_action_latency`.
- [ ] Safety wrapper: NaN → damping, action clipping, every joint every step, `/nova/health` OK.
- [ ] IMU running (task S1), published in the base frame. Fall detection (R2) is done and simulator-tested (`scripts/sim_fall.sh`); check it on the robot with the real IMU: tilt the base by hand past 60° with the leg in STANDBY → DAMP.
- [ ] Real-time setup done; `/diagnostics` shows `realtime: yes`.
- [ ] The Pi's power is fixed (no under-voltage).
- [ ] First runs: hanging in the gantry, then feet touching, then supported standing.

Details and sources: `docs/research/reports/`.

---

# Part III: Reference

## 21. Measured numbers (right leg)

Characterized 2026-12-02 (two runs; `state/readings/char_20261202-*`).

| joint | inertia J (kg·m²) | friction moving / breakaway (N·m) | gravity (N·m) | noise pos / vel / torque |
|---|---|---|---|---|
| hip pitch | 0.49-0.51 (largest 0.73) | 0.88-0.90 / 1.10-1.52 | 14.0 | 0.003° / 0.047 rad/s / 0.07 N·m |
| hip roll | 0.31-0.33 (scattered, largest 0.74) | 0.44-0.45 / 0.95-1.36 | 16.3-16.5 | 0.009° / 0.074 / 0.12 |
| hip yaw | 0.033-0.049 (largest 0.056) | 0.26-0.27 / 0.38-0.39 | 0.6 | 0.006° / 0.078 / 0.03 |
| knee | 0.157-0.166 (largest 0.221) | 0.77-0.78 / 1.38-1.39 | 5.0-5.1 | 0.006° / 0.036 / 0.06 |
| upper leadscrew | - | drag 0.67-0.84 (1-20 mm/s) | - | - |
| lower leadscrew | - | drag 0.47-0.54 | - | - |
| ankle (at the foot) | not measured | pitch 0.95 / roll 0.94 moving at 7 °/s (2026-12-06 sweep) | offset −0.17 / −0.02 | tracking median 0.4° / 0.2° |

Viscous damping b ≈ 0 on every joint. Tracking at the policy level (traj_test): yaw lag
85-90 ms, knee 95-140 ms, hip pitch 145-295 ms (gravity side slower).

## 22. PD gains: do we need to tune them?

**Short answer:** not on the robot alone. **The policy only works with the gains it was trained
with.** The gains today are the simulator's (hip pitch kp 75 / kd 18, roll 35 / 13.2, yaw 35 /
2.17, knee 75 / 7.05). Tuning them on the hardware without retraining makes the robot behave
differently from what the policy learned.

What the data says:
- The yaw ratio kd/kp = 0.062 matches a common design rule (mjlab: kp = J·ω², kd = 2ζ·J·ω with ω = 10 Hz, ζ = 2, giving kd/kp ≈ 0.064).
- The knee is a bit more damped (0.094).
- **Hip pitch is about 4× more damped (0.24).** That is part of its 145-295 ms lag.

**So:** pick the gains once, **before the final training**, from the measured inertia (§21)
and that rule. Train with them, deploy the same numbers, and keep them in one file both sides read.
Skye's tuning work fits exactly here: propose gains with `traj_test` evidence, so they go into
training (task S0).

## 23. ros2_control: where we stand

- **We have it**: `nova_ros2_control` is a ros2_control `SystemInterface` over the same core, with the same config, safety and black box. It builds in CI. It has **not** been run on the robot yet.
- **The main path stays the custom node.** The research agrees:
  - Berkeley Humanoid Lite (CAN motors, RL) and rl_sar use custom loops.
  - ros2_control has no built-in fault/DAMP state machine. Our safety must stay in the core either way.
  - The latency win comes from running the policy on the Pi, not from ros2_control.
- **Use ros2_control for the arms**, when they need MoveIt and standard controllers. There is a community RobStride ros2_control driver (`robstride_ros2`), built the same way: a ROS-free driver plus a thin adapter.
- How to run it: [`REFERENCE.md`](REFERENCE.md#ros2_control-optional-front-end).

## 24. File map

```
src/nova_motor_core/   src/controller.cpp (all logic) · protocol.cpp · can_transport.cpp · config.cpp · fall.cpp
                       test/test_controller.cpp (behaviour tests) · test/test_fall.cpp · test/fake_bus.* (simulated motors)
src/nova_control/      src/nova_control_node.cpp · config/nova_robot.yaml · launch/ · systemd/
                       scripts/novactl · scripts/nova_health
src/nova_sim/          the simulator node + launch
src/nova_ros2_control/ the ros2_control front-end
tools/                 move · bench_check · characterize · traj_test · read_leg · check_bus · slow_test ·
                       leadscrew_trim · leadscrew_set · ankle_explore · ankle_test · showcase · fake_imu · nova_link (shared harness) · tests/
scripts/               check_all.sh · sim_smoke.sh · sim_supervisor.sh · sim_fall.sh
docs/                  MANUAL (this) · COMMANDS · ARCHITECTURE · TASKS · NOTEBOOK · BENCH_TESTS · research/
learning/              the course (lessons, exercises, quiz)
calibration/           joint zeros          state/  runtime data (not in git)
```

## 25. Glossary

| term | meaning |
|---|---|
| MIT mode | motor command with p, v, kp, kd, t_ff; the motor runs the PD |
| QDD | quasi-direct drive: strong motor, low gear ratio, back-drivable |
| DAMP | kp = 0, kd > 0: soft, resists motion, the safe state |
| passthrough | policy targets go straight to the PD (like the simulator), with soft stop + limit brake |
| limited | bench targets: clamped + speed/accel-ramped |
| soft start | slow move to the default pose after enable |
| stiction | it takes more torque to start moving than to keep moving |
| armature | reflected rotor inertia added to a joint in simulation |
| black box | the last seconds of every joint/motor, saved on a fault |
| config hash | fingerprint of the running config; the tools match it |
| no ACK / bus-off | CAN states: nobody acknowledges / the controller left the bus after errors |
| namespace | `/nova` (lower body), `/nova/upper` (arms): the same node, different instances |

## 26. Lessons learned the hard way

- **Stiff loops belong in the motor**: a Pi-side braking wall at 200 Hz rang on a light joint.
- **Watch the direction sign** when computing limits by hand (the hip yaw is reversed); use `joint_limits()`.
- **Weak torque can jam leadscrews**: 0.4 N·m stalled them; they need about 1.2 N·m.
- **Only revolute targets refresh the action watchdog**: a tool that held only leadscrews DAMPed.
- **"TX stuck" is usually no ACK, not a dead driver**: a socket opened late misses the state change, so ask the kernel.
- **Stiction breaks naive friction fits**: two-stage fit (sweeps for friction, shakes for inertia).
- **A config inertia that is too small makes the brake late**: always use the largest measured.
- **The decel must follow the running torque cap**: bench caps can't brake like full strength.
- **The Pi's own power matters**: 111 under-voltage events went unnoticed until the health monitor read them.
