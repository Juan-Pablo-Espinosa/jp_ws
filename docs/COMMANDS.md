# NOVA command reference

Every command: **what it does, what it needs to work, how to run it, its arguments, and how to
change it.** The WHY behind the safety behaviour is in [MANUAL](MANUAL.md); every detail in
[REFERENCE](REFERENCE.md); hardware procedures in [BENCH_TESTS](BENCH_TESTS.md).

**Golden rules:** one program per CAN bus · weak level first · leg supported, e-stop in hand ·
the simulator ALWAYS in its own ROS domain (77) · never full strength on the bench ·
never transmit on a CAN port with nothing plugged in.

Contents:
[0 Which config for which tool](#0-which-config-for-which-tool-read-this-first) ·
[1 Every terminal](#1-every-terminal) ·
[2 Checks (nothing moves)](#2-checks-before-you-start-nothing-moves) ·
[3 Bench configs](#3-bench-configs-movepy-make-config) ·
[4 The node](#4-the-node) ·
[5 Modes + novactl](#5-modes-and-novactl) ·
[6 Tools that move the leg](#6-tools-that-move-the-leg) ·
[7 Ankle tools](#7-ankle-tools) ·
[8 Read-only tools](#8-read-only-tools-motors-never-enabled) ·
[9 Health + supervisor](#9-health-monitor-and-supervisor) ·
[10 Calibration](#10-calibration-and-zeros) ·
[11 Simulator](#11-simulator-no-hardware) ·
[12 Tests](#12-tests-and-checks) ·
[13 Services](#13-system-services-systemd) ·
[14 Upper body](#14-other-limbs-upper-body) ·
[15 Recipes](#15-recipes-common-sessions) ·
[16 When something is wrong](#16-when-something-is-wrong)

---

## 0. Which config for which tool (read this first)

Almost every tool needs **the node running** in one terminal, with a **bench config** made by
`move.py make-config`. The flags you give `make-config` decide which motors are powered:

| flags | powers |
|---|---|
| *(none)* | right hip pitch / roll / yaw + knee |
| `--leadscrews` | + both right leadscrews |
| `--ankle` | + the right ankle (2 motors) |
| `--leadscrews --ankle` | **the whole right leg** (what the showcase needs) |

Each run writes four levels: `state/move_{weak,medium,strong,policy}.yaml` (section 3).

```mermaid
flowchart TD
  Q{"what are you doing?"}
  Q -- "reading motors, checking the bus,<br/>setting a leadscrew by hand" --> STOP["node STOPPED<br/>read_leg · check_bus · ankle_explore<br/>leadscrew_set · leadscrew_trim"]
  Q -- "moving joints by hand,<br/>checking each joint" --> WMS["weak → medium → strong<br/>move.py · bench_check.py"]
  Q -- "measuring friction / inertia" --> ST["strong<br/>characterize.py"]
  Q -- "fast moves like the policy" --> PO["policy<br/>traj_test.py · showcase.py"]
  Q -- "ankle sign test" --> AT["ankle_test.yaml<br/>(ankle_test.py make-config)"]
  WMS & ST & PO --> MC["first: move.py make-config<br/>+ --leadscrews / --ankle for those motors"]
```

| tool | node config | make-config flags | leg |
|---|---|---|---|
| `move.py` (by hand) | weak / medium / strong (**not** policy) | any | supported |
| `bench_check.py` | weak → medium → strong (**not** policy) | `--leadscrews` for the screws | supported |
| `characterize.py` | **strong** | `--leadscrews` for the screws | hanging free |
| `traj_test.py` | **policy** | any | hanging free |
| `showcase.py` | **policy** (fastest; strong/medium = slower) | **`--leadscrews --ankle`** | hanging free |
| `ankle_test.py` (sign test) | **`ankle_test.yaml`** (its own: `ankle_test.py make-config`) | – | hanging free |
| `ankle_test.py sweep` | `ankle_test.yaml` or any level | `--ankle` | hanging free |
| `ankle_test.py demo` | medium (or faster) | `--ankle` | hanging free |
| `slow_test.py` | its own (`slow_test.py make-config`) | – | supported |
| `read_leg.py`, `check_bus.py`, `ankle_explore.py`, `leadscrew_set.py`, `leadscrew_trim.py` | **node STOPPED** (they talk to the bus or edit its state file) | – | any |
| `novactl`, `nova_health`, `nova_supervisor` | node running (any config) | – | any |

**After every edit of `nova_robot.yaml`:** run `make-config` again with the same flags and restart
the node. Tools refuse a stale config (they compare the config hash the node reports).

## 1. Every terminal

```bash
cd ~/jp_ws
source install/setup.bash          # after every build, in every new terminal
```

Real robot: default ROS domain (0). **Simulator:** `export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
in EVERY terminal that talks to the simulator (otherwise your tools could reach the real robot).

| variable | what | default |
|---|---|---|
| `NOVA_NS` | which node the tools talk to | `/nova` (lower body); `/nova/upper` for the arms |
| `NOVA_CONFIG` | that node's full config | `src/nova_control/config/nova_robot.yaml` |
| `NOVA_STATE` | where bench configs + readings go | `~/jp_ws/state` |
| `NOVA_READINGS` | where reports go | `$NOVA_STATE/readings` |

## 2. Checks before you start (nothing moves)

| command | what it tells you |
|---|---|
| `ip -br link show type can` | can0 / can1 exist and are UP |
| `ip -s -d link show can0` | CAN state (ERROR-ACTIVE = good, ERROR-PASSIVE = nobody ACKs, BUS-OFF), error counters, TX/RX packets |
| `ip -s link show can0` twice, a few s apart | counters moving with no node running = **someone else is on the bus**: stop |
| `ps aux \| grep -E "nova\|gr0x" \| grep -v grep` | no other node / script running |
| `systemctl is-active nova-can nova-can-watchdog nova-control gr0x-can gr0x-motor` | expected: active, active, inactive, inactive, inactive |
| `journalctl -k -b \| grep -i mcp251 \| tail` | CAN driver errors (`BUG! echo_skb` = driver dead -> reboot) |
| `cat /run/nova-can/status-can0` | last thing the CAN watchdog did (missing file = it never had to) |
| `python3 tools/check_bus.py --skip-power` | which motor ids answer (node stopped; section 8) |
| `python3 tools/read_leg.py --once` | positions / states of every motor (node stopped; section 8) |

## 3. Bench configs (`move.py make-config`)

**Does:** writes the four bench levels from `nova_robot.yaml`: lower torque caps, slower,
bench safety (DAMP after 150 ms without actions), only the motors you ask for powered.
**Needs:** nothing running. **Output:** `state/move_{weak,medium,strong,policy}.yaml` + a printout
of every powered motor's cap and speed.

```bash
python3 tools/move.py make-config --leadscrews --ankle    # whole right leg (most common)
python3 tools/move.py make-config --leadscrews            # leg without the ankle
python3 tools/move.py make-config --side left             # left leg (prefix of motor names)
```

| argument | default | what |
|---|---|---|
| `--leadscrews` | off | also power that side's two leadscrews |
| `--ankle` | off | also power that side's ankle (2 motors) |
| `--side` | `right` | motor-name prefix to power (`left`, `right_arm`, ...) |

| level | torque caps hip pitch/roll/yaw, knee (N·m) | ankle motors | max speed | leadscrews | targets |
|---|---|---|---|---|---|
| `weak` | 12 / 12 / 5 / 8 | 3 N·m | 11 °/s | 1.2 N·m, 5 mm/s | clamped + ramped |
| `medium` | 22 / 15 / 7 / 22 | 6 | 46 °/s | 1.5 N·m, 15 mm/s | clamped + ramped |
| `strong` | 40 / 20 / 11 / 40 | 10 | 86 °/s | 2.0 N·m, 30 mm/s | clamped + ramped |
| `policy` | like strong | 10 | 172 °/s | like strong | **passthrough**: like the final robot (targets straight to the PD; soft stop + limit brake). For smooth trajectories only (`traj_test`, `characterize`, `showcase`); `move.py` and `bench_check` refuse it |

**To change a level:** edit the `LEVELS` dict at the top of `tools/move.py` (torque, rate, lag
fault, speed fault, leadscrew torque/speed per level; comments explain each). Never above the caps
in `nova_robot.yaml`: the tool takes the smaller one. Joints of other limbs get 10 / 20 / 33 / 33 %
of their cap.

## 4. The node

**Does:** the 200 Hz controller: talks to the motors, enforces every limit and safety layer,
follows `/nova/actions` when ACTIVE. **Needs:** CAN up, motor power on, nothing else on the bus.

```bash
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml
```
| argument | default | what |
|---|---|---|
| `config_file:=` | `nova_robot.yaml` (full strength) | **on the bench always a `state/*.yaml` config** |
| `namespace:=` | `/nova` | `/nova/upper` for the arms |
| `allow_full_strength:=` | `false` | `nova_robot.yaml` is refused without `true`. **Never on the bench** |

Stop it with **Ctrl+C** (it stops every motor). It starts in DISABLED: nothing moves until
something calls `enable`. **To change** limits, gains, caps: `src/nova_control/config/nova_robot.yaml`
(MANUAL §19), then `scripts/check_all.sh` and `make-config` again.

**A good startup log:**
- one line per motor: `bus/id model +dir torque_limit zero` (`[inactive]` = not powered in this config)
- limits per joint, `(measured_ranges_deg = the hardware)` for measured joints; the ankle prints its per-motor limits
- `right_*_prismatic: persisted HOMED theta_abs=...` (leadscrews know where they are)
- `NOVA control up at 200 Hz - mode DISABLED`
- **fine on the bench:** `memory not locked`, `control thread is NOT real-time` (real-time setup: NOTEBOOK "What is left" #10)
- **not fine:** `CAN TX stuck (...)` (section 16); `UNHOMED` on a leadscrew you use (section 10)

## 5. Modes and `novactl`

```
DISABLED --enable--> ENABLING --> SOFT_START (slowly to the default pose) --> STANDBY --arm--> ACTIVE
   ^                                                                            ^  <--disarm--   |
   +----------------------------- disable --------------------------------------+                 |
any fault / estop / action timeout --> DAMP (kp=0: soft, the leg sinks slowly) --(operator)--> enable / disable
```
- **STANDBY**: holds the default pose, ignores revolute targets (leadscrews still move).
- **ACTIVE**: follows `/nova/actions`. No new action for 100 ms (150 on bench configs) -> DAMP.
- **DAMP** is only left by an operator (`enable` or `disable`). Faults never clear into motion.

The tools call enable + arm for you and damp/disable at the end. `novactl` (another terminal,
node running) is for doing it by hand and for watching:

| command | when | what |
|---|---|---|
| `ros2 run nova_control novactl status` | any time | live mode, motors, joints (Ctrl+C quits). `--once` = one print |
| `novactl enable` | DISABLED, DAMP | clear faults, write torque caps into the motors (read back), enable, soft start -> STANDBY |
| `novactl arm` / `disarm` | STANDBY / ACTIVE | follow actions / hold the default pose |
| `novactl damp` | any | soft, the leg sinks slowly: **support it** |
| `novactl disable` | any | motors off (limp): **support the leg** |
| `novactl estop` / `clear_estop` | any | software e-stop latch -> DAMP; clear it before enabling again |
| `novactl clear_faults` | DAMP | clear motor faults (stays soft) |
| `novactl blackbox` | any | save the last seconds of every joint to `state/blackbox/` (automatic on faults) |
| `novactl move knee -0.5 --seconds 3` | ACTIVE | publish targets (rad / mm) for a few seconds. Prefer `move.py` |

Plain ROS: `ros2 service call /nova/control/enable std_srvs/srv/Trigger` (and arm, damp, ...);
`ros2 topic echo /nova/observations`; `ros2 topic echo /diagnostics`; `ros2 topic hz /nova/observations` (~200).

## 6. Tools that move the leg

All of them: node running with the config from section 0, leg as listed there, e-stop in hand.
**Ctrl+C** in a tool = the leg holds, you support it, Enter, motors soft, then off. If a tool
dies, the node damps after the action timeout.

### `move.py`: move joints by hand
**Does:** you type a joint and a value, the leg goes there slowly. **Needs:** node on weak /
medium / strong (refuses policy). **Output:** none (`show` prints).
```bash
python3 tools/move.py [--speed 10]
```
| argument | default | what |
|---|---|---|
| `--speed` | 10 | °/s for rotary joints (never faster than the level allows) |

| type | does |
|---|---|
| `knee -20` · `hip_yaw 30` · `hip_pitch 10` · `hip_roll -5` | joint to that angle, deg (any unique part of the name) |
| `ankle_pitch 10` · `ankle_roll -8` | ankle (config made with `--ankle`); + pitch = toes down, + roll = CCW from behind |
| `upper 20` · `lower 20` | one leadscrew to mm (0 = retracted, max 85) |
| `grow 40 50` | both leadscrews to 40 mm together at 50 % of the level's top speed |
| `all 0` | every joint to 0 and leadscrews to 0 (`all 10` = joints 10°, screws 10 mm) |
| `home` | the default pose (the policy's start pose) |
| `show` | positions / torques |
| `off`, `q`, Ctrl+C | soft, then off (support the leg) |

### `bench_check.py`: PASS/FAIL health check
**Does:** small steps on every powered joint; measures overshoot, final error, settle time, peak
torque, faults. **Needs:** node on weak, then medium, then strong (each must pass first).
**Output:** `state/readings/bench_<time>/report.txt` + CSVs.
```bash
python3 tools/bench_check.py
python3 tools/bench_check.py --joints knee,hip_yaw --amp 10 --screw-mm 20
```
| argument | default | what |
|---|---|---|
| `--joints` | all powered | comma list, parts of names |
| `--amp` | 5 | step size, deg (max 15) |
| `--screw-mm` | 10 | leadscrew move, mm (max 30) |
| `--hold` | 2.5 | seconds measured per move |

**To change** pass/fail thresholds: constants at the top of `tools/bench_check.py`.

### `characterize.py`: friction, inertia, gravity, noise
**Does:** slow sweeps, shakes and holds per joint; fits friction (moving + breakaway), inertia,
gravity, sensor noise, a `brake_decel`, leadscrew drag. **Needs:** node on **strong**, leg hanging
free. Run twice: numbers that change > 20 % are not settled. **Output:**
`state/readings/char_<time>/report.txt` + `params.yaml` (for the sim / RL notes).
```bash
python3 tools/characterize.py --plan                  # prints what it would do, no motion
python3 tools/characterize.py --joints knee
python3 tools/characterize.py --joints prismatic      # the leadscrews
python3 tools/characterize.py --reanalyse state/readings/char_<time>   # re-fit old data, no ROS
```
| argument | default | what |
|---|---|---|
| `--joints` | all powered | comma list (`prismatic` = the leadscrews) |
| `--amp` | 15 | max excursion from the default pose, deg (5..45) |
| `--screw-mm` | 20 | leadscrew stroke, mm (2..40) |
| `--plan` | – | print the plan, no motion |
| `--reanalyse DIR` | – | re-fit an earlier run (no ROS, no motion) |

### `traj_test.py`: policy-like moves
**Does:** one smooth (or crude) move like a policy would send; reports lag, tracking error,
overshoot, peak speed/accel, torque, limit-brake events. Goes SLOWLY to the start first and waits
for Enter. **Needs:** node on **policy** (= the final node's behaviour at reduced torque), leg
hanging free. **Output:** `state/readings/traj_<time>/report.txt` + CSV.
```bash
python3 tools/traj_test.py knee -5 -60 1.0                       # joint start end seconds (deg)
python3 tools/traj_test.py hip_pitch -5 80 1.0 --no-back
python3 tools/traj_test.py hip_yaw -40 40 0.6 --profile linear   # crude policy: torque spike?
python3 tools/traj_test.py knee -40 40 0.6 --profile linear --past-limit   # limit-brake test
```
| argument | default | what |
|---|---|---|
| `joint start end seconds` | – | part of a joint name (knee, hip_pitch, hip_roll, hip_yaw); degrees; duration |
| `--profile` | `minjerk` | `linear` = crude policy (speed jumps) |
| `--hold` | 1.5 | seconds measured after the end |
| `--repeat` | 1 | how many times |
| `--no-back` | – | do not run the move back to the start |
| `--past-limit` | – | knee only: the end may lie up to 45° BEYOND the limit (limit-brake test; PASS = stopped ≤ 1.5° past). Start at 0.6 s, then 0.4 s. MANUAL §10 |

### `showcase.py`: whole-leg show for photos and video
**Does:** plays the policy's role (50 Hz actions) with a pre-planned show:
- **grow**: both leadscrews fully out to 85 mm together, then back in
- **walk**: big, exaggerated stepping in the air (thigh ±31°, knee lifts 57°, toes up in the swing)
- **walkgrow**: stepping while the leg grows and shrinks
- **poses**: photo poses held `--hold` s: high knee, karate kick, arabesque, flamingo, side lift,
  hurdle, figure 4, hip twist, leg circles, tall (leg out front, toes up, grow fully), foot wave,
  ankle circles, march
- then home

The whole plan is checked before anything moves: every target inside the node's limits (ankle
per motor), speeds under the level's caps, leadscrews never past 85 mm, no jumps.

**Needs:** configs from **`move.py make-config --leadscrews --ankle`**, node on
**`move_policy.yaml`** (step 1.7 s, ~2.5 min; on strong / medium the same show runs slower). Leg
**hanging free, clear of the stand** (thigh up to ~63° forward, ~40° back, ~40° out).
**Output:** `state/readings/showcase_<time>.txt` (tracking error + effort per joint).
```bash
python3 tools/move.py make-config --leadscrews --ankle
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_policy.yaml
python3 tools/showcase.py --size 0.5           # first time: half size, check clearances
python3 tools/showcase.py                      # full show
python3 tools/showcase.py --grow 0             # no growing (walk + poses, ~90 s)
python3 tools/showcase.py --parts poses --hold 2      # only the poses, 2 s each for photos
python3 tools/showcase.py --parts walk,walkgrow       # only the walking, for video
```
| argument | default | what |
|---|---|---|
| `--size` | 1.0 | scale of every motion, 0.2..1 |
| `--grow` | 85 | leadscrew mm for the grow parts; `0` = no growing; never above 85 |
| `--hold` | 1.0 | seconds each photo pose is held (0.3..5) |
| `--parts` | `grow,walk,walkgrow,poses` | any of them, in that order |
| `--period` | 1.2 | wanted step period, s (stretched automatically if the level is slower) |
| `--dry-run --config <yaml>` | – | plan + check only, no node, nothing moves |

**To change it** (`tools/showcase.py`, then `--dry-run` first: it refuses anything out of limits):
- the walk: `g = dict(H=..., K=..., ...)` in `build_show` (amplitudes in rad); `SWING` = part of the
  step with the foot in the air
- the poses: the `if 'poses' in parts:` block. Each line is
  `move_to('name', pose(H=..., K=..., AP=...), hold=...)` with H = hip pitch (+ = back),
  R = hip roll (− = outward), Y = hip yaw, K = knee (− = bent), AP = ankle pitch (+ = toes down),
  AR = ankle roll, SU / SL = leadscrews (mm)
- speed: `VEL_RAMP`, `VEL_FAULT`, `VEL_FAULT_PASS`, `SCREW_V` (fractions of the level's limits)
- `GROW_MAX = 85`: the hardware cap. **Never raise it.**

### `slow_test.py`: find a range carefully (hold-to-run)
**Does:** hold SPACE to move one joint slowly, release = stop; stops by itself on contact. For
measuring ranges, not tests. **Needs:** its own weak config, node on it.
**Output:** `state/readings/slow_<time>_<joint>.csv`.
```bash
python3 tools/slow_test.py make-config            # writes state/weak_test.yaml
python3 tools/slow_test.py run --joint right_knee_pitch --limit 5 [--speed 3]
```
| argument | default | what |
|---|---|---|
| `--joint` | – (required) | full joint name |
| `--limit` | 5 | degrees each way (start small) |
| `--speed` | 3 | °/s |
| `--scale` | 1.0 | multiply the weak torque caps (0.3..2) |
| `--leg` | right | |

## 7. Ankle tools

The right ankle is measured, sign-checked and enabled (2026-12-06). Conventions: **+ pitch = toes
down**, **+ roll = foot turns CCW seen from behind** (right foot: outside edge up). Limits are per
motor (pitch −22.4..+25.0°, roll ±20° alone; combined poses less). Background: RL_TRAINING_NOTES.

### `ankle_explore.py`: map the ankle by hand
**Does:** motors limp, you move the foot by hand and mark poses with the angles you read (free
text: "30 deg toes up", "15 ccw"). Gives zeros, motor ranges, the fitted `ankle_linear` matrix,
the foot workspace. **Needs:** **node STOPPED**, motor power on. **Output:**
`state/readings/ankle_<time>/` (samples.csv, marks.csv, notes.txt, report.txt).
```bash
python3 tools/ankle_explore.py [--ankle left_ankle]
python3 tools/ankle_explore.py analyze state/readings/ankle_<time>   # redo the report
```
Keys: `f` flat · `1` pitch-only sweep · `2` roll-only sweep · `3` free sweep · `p` mark a pose +
type the angles · `m` note · `q` quit.

### `ankle_test.py`: sign test, sweep, demo
**Does / needs / output:**

| command | does | needs | output |
|---|---|---|---|
| `ankle_test.py make-config` | writes `state/ankle_test.yaml`: ONLY the 2 ankle motors, 3 N·m, ~9°/s, starts/ends flat | nothing running | the file |
| `ankle_test.py [--deg 5]` | **sign test**: pitch ±deg, roll ±deg (max 8); asks after each move if the foot went the right way; wrong → soft + which signs to flip | node on `ankle_test.yaml` | `readings/ankle_test_*.txt` |
| `ankle_test.py sweep [--speed 8] [--size 0.9]` | slow pitch-only + roll-only passes (friction at the foot), then the edge of the range both ways (tracking, binding) | `ankle_test.yaml` or a level made with `--ankle` | `readings/ankle_sweep_*.txt/.csv` |
| `ankle_test.py demo [--speed 30] [--size 0.6]` | nods, rolls, circles, figure 8 | medium (or faster) made with `--ankle` (ankle_test.yaml caps 7°/s) | `readings/ankle_demo_*.txt/.csv` |

`--speed` °/s at the foot (capped at 80 % of the level's ramp); `--size` = fraction of the allowed
range; `--ankle left_ankle` for the other side. **To change** the sign test's caps:
`TORQUE`, `RATE`, `LAG`, `MAX_DEG` at the top of `tools/ankle_test.py`.

## 8. Read-only tools (motors never enabled)

| command | does | needs |
|---|---|---|
| `python3 tools/read_leg.py` | live table of motor positions (raw deg), state, temperature. Keys `m` note, `z` reset min/max, `q` quit. `--once`, `--leg right\|left\|both`, `--rate 20`, `--pure-read`. Records to `state/readings/<time>/` | **node stopped** |
| `python3 tools/check_bus.py` | which ids answer on which bus, how reliably; asks you to cycle power. `--skip-power`, `--expect right\|left\|both`, `--bus can1` (on purpose only) | **node stopped**; only buses **enabled in the config**. **Never probe a port with nothing plugged in** (crashed the CAN driver on 2026-12-04, MANUAL §17) |
| `ros2 run nova_control novactl status` | the node's view | node running |

## 9. Health monitor and supervisor

| command | does | needs |
|---|---|---|
| `ros2 run nova_control nova_health --print` | **robot health**: every control node, motors, sensors, Pi temperature, under-voltage, disk, CAN watchdog. Publishes `/nova/health` (2 Hz) + `/diagnostics`. Never commands anything. Both bodies: `--ros-args -p instances:="['/nova','/nova/upper']"`; with the IMU node: `-p expect_sensors:=true` | node running |
| `ros2 topic echo /nova/health` | the one-line verdict (OK / WARN / ERROR + worst problems) | nova_health running |
| `ros2 run nova_control nova_supervisor` | **DAMPs the robot** when `/nova/health` is ERROR > 1 s or silent, or a heartbeat stops. Heartbeats: `--ros-args -p heartbeats:="['/operator/ok:0.3']"`. Status on `/nova/supervisor`. Can only call `damp` | node + nova_health running |
| `python3 tools/fake_imu.py fall` | **fake IMU** to test fall detection without the real one: publishes `/nova/observations` source `sensors` at 200 Hz with a scripted base tilt. Scenarios: `still [--tilt DEG]`, `lean`, `spike`, `invalid`, `fall`, `getup` (`--list` says what each must do). `--accel-only` = no orientation. Prints the controller mode at the end | node or simulator running. **Refuses domain 0 (real robot) unless `--real`**: it DAMPs the leg; never run it next to a real IMU node |

**Fall detection** (in the node itself, not the supervisor): base tilt above `safety.fall.max_tilt_deg`
(60°) for `hold_s` (0.1 s) → DAMP, once per fall, re-armed after `rearm_s` (1 s) upright. Change the
numbers in `nova_robot.yaml` → `safety.fall`, then `make-config` again. Without an IMU it does nothing;
a silent IMU is caught by `nova_health -p expect_sensors:=true` + the supervisor.

Details and thresholds: MANUAL §12.

## 10. Calibration and zeros

| command | does | needs |
|---|---|---|
| `novactl calibrate right_knee_pitch` | current pose = zero for that joint | node in DISABLED, joint held at its zero pose |
| `novactl prismatic-zero right_upperleg_prismatic` | current position = 0 mm | node running, leadscrew fully retracted (as defined) |
| `python3 tools/leadscrew_trim.py right_lowerleg_prismatic -0.5` | shift a leadscrew's 0 by a few mm (− = shorter) | **node stopped**; max 3 mm per call |
| `python3 tools/leadscrew_set.py right_upperleg_prismatic 42` | **tell the node where an UNHOMED leadscrew is**, in mm from its 0 (ruler, within ~3 mm). At the next start the node takes the motor turn nearest to your number; the motor's angle gives the exact position, and the startup log prints both | **node stopped**; backup `.before_set` |

Zeros live in software: never re-zero a motor in motor_studio. Changing a joint range:
REFERENCE "Changing a joint range" (edit `measured_ranges_deg`, then `make-config`).
**UNHOMED leadscrew** (it refuses to move). Two causes, the startup log says which:
- *"last saved while it MOVED (crash or power cut?)"*: the node or the power stopped during a
  leadscrew move, so the saved turn count may be whole turns off.
- *"does not match the remembered position"*: it turned while off.

Fix (node stopped): measure it and `leadscrew_set.py <screw> <mm>`, or retract it fully and
`novactl prismatic-zero <screw>`. Then move it slowly on weak before trusting it.

## 11. Simulator (no hardware)

**Does:** the real controller against simulated motors (inertia, friction, gravity, hard stops).
Same topics, same tools; never touches CAN or `state/prismatic_state.yaml`.
```bash
# EVERY terminal:
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && source install/setup.bash
ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/state/move_medium.yaml   # terminal 1
python3 tools/move.py                                                                       # terminal 2
```
Any tool works the same way (e.g. `move_policy.yaml` + `showcase.py`). Shortcut:
`learning/sim/run_sim.sh` (sets the domain). Upper body:
`ros2 launch nova_sim nova_sim.launch.py namespace:=/nova/upper config_file:=<arm bench config>`.

## 12. Tests and checks

| command | what | time |
|---|---|---|
| `scripts/check_all.sh` | build + C++ tests (100) + Python tool tests (84) + syntax + course solutions | ~2 min |
| `scripts/check_all.sh --sim` | + simulator smoke test (domain 78), supervisor (79) and fall detection (76) | +4 min |
| `scripts/sim_supervisor.sh` | supervisor scenarios in the simulator (domain 79) | ~1 min |
| `scripts/sim_fall.sh` | fall detection with the fake IMU, 9 scenarios in the simulator (domain 76) | ~1.5 min |
| `colcon build --packages-select nova_control` | rebuild one package | |
| `colcon test --packages-select nova_motor_core && colcon test-result --verbose` | C++ tests only | |
| `python3 -m unittest discover -s tools/tests -v` | Python tool tests only | ~15 s |

**Stop the real node before building** (the build replaces the files it runs from). CI on GitHub
runs `check_all.sh --sim` on every push / pull request.

## 13. System services (systemd)

| service | what | state today |
|---|---|---|
| `nova-can` | brings can0/can1 up at boot, 1 Mbit/s, auto bus-off restart | enabled |
| `nova-can-watchdog` | resets a hung CAN interface when the node asks (root) | enabled |
| `nova-control` | the node at boot (full config) | installed, **disabled** (start by hand for now) |
| `gr0x-can`, `gr0x-motor` | Skye's old stack | disabled on purpose: leave them |

```bash
systemctl status nova-can-watchdog --no-pager
journalctl -u nova-can-watchdog -f          # what the CAN watchdog did
sudo systemctl restart nova-can             # re-init both CAN buses (node stopped first)
sudo src/nova_control/systemd/install_services.sh   # (re)install units after changes; enables nothing
```

## 14. Other limbs (upper body)

Same library, own Pi, own config, own namespace:
```bash
export NOVA_NS=/nova/upper NOVA_CONFIG=$HOME/jp_ws/src/nova_control/config/upper_body.yaml NOVA_STATE=$HOME/jp_ws/state/upper
python3 tools/move.py make-config --side right_arm --leadscrews
ros2 launch nova_control nova_control.launch.py namespace:=/nova/upper config_file:=$NOVA_STATE/move_weak.yaml
python3 tools/move.py              # now talks to /nova/upper
```

## 15. Recipes (common sessions)

**A. Start of a bench day**
```bash
scripts/check_all.sh && source install/setup.bash          # if the code changed (node stopped)
ip -s -d link show can0 ; systemctl is-active nova-can-watchdog
python3 tools/move.py make-config --leadscrews --ankle      # if nova_robot.yaml changed
ros2 run nova_control nova_health --print                   # own terminal
```

**B. Move the leg by hand**
```bash
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml   # T1
python3 tools/move.py                                                                          # T2
```

**C. Health check, increasing strength:** node on weak → `bench_check.py` → Ctrl+C the node →
medium → `bench_check.py` → strong → `bench_check.py`. Keep the three report paths.

**D. Measure the leg:** node on strong → `characterize.py --joints <j>` per joint, twice →
`--joints prismatic`.

**E. Final-node behaviour:** node on `move_policy.yaml` → `traj_test.py ...`.

**F. Show it off:** `make-config --leadscrews --ankle` → node on `move_policy.yaml` →
`showcase.py --size 0.5`, then `showcase.py`.

**G. After changing a limit / gain in `nova_robot.yaml`:** stop the node → `scripts/check_all.sh` →
`make-config` (same flags) → try it in the simulator (section 11) → weak on the robot.

**H. Anything new:** simulator first, then weak on the bench.

## 16. When something is wrong

| you see | means | do |
|---|---|---|
| tool: `nova_robot.yaml changed after move_*.yaml was made` | the bench config is stale | `make-config` again (same flags), restart the node |
| tool: `not powered in move_*.yaml: ...` | the config lacks those motors | `make-config` with `--leadscrews` / `--ankle` (section 0) |
| tool: `the node runs the FULL-STRENGTH robot config` | node started without a bench config | restart it with `config_file:=$HOME/jp_ws/state/move_<level>.yaml` |
| tool: `no /nova/observations` | node not running / other namespace or domain | start the node; check `NOVA_NS`, `ROS_DOMAIN_ID` |
| `CAN TX stuck (no ACK)` | no motor acknowledges | motor power on? e-stop released? connector? It recovers by itself |
| `CAN TX stuck (bus-off)` | wiring / termination / short | the kernel restarts it; if it repeats, check wiring |
| `CAN TX stuck (driver hung)` | mcp251xfd driver stuck | the CAN watchdog resets it (`journalctl -u nova-can-watchdog`); if `REBOOT NEEDED`: reboot |
| `CAN watchdog service not running` | `nova-can-watchdog` not active | `sudo systemctl enable --now nova-can-watchdog` |
| `another program on the bus` | two programs on one CAN | stop the other one (section 2) |
| `enable` refused: `offline` | motor not answering | power, bus, id (`check_bus.py --skip-power`, node stopped) |
| `enable` refused: `not calibrated` / `UNHOMED` | no zero for that joint / leadscrew | section 10 |
| mode goes to DAMP | fault, e-stop or no actions | `novactl status` shows the reason; `/diagnostics`; `state/blackbox/` |
| `lag fault` | joint can't follow (blocked, too weak) | look at the leg; lower speed; higher level only if weak passes |
| ankle: `outside its range (ankle linkage near its singular pose?)` | an ankle motor got pushed past its range | support the foot, `enable` again (soft start brings it back) |
| leadscrews don't move at weak | torque too low to break loose | weak is 1.2 N·m since 2026-12-02; report it |
| `sudo ip link set can0 down` hangs | driver dead | reboot the Pi |
