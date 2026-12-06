# NOVA command reference

Every command, what it does, and how to combine them. For the WHY behind the safety behaviour see
`docs/MANUAL.md` (and every detail in `docs/REFERENCE.md`); for hardware procedures `docs/BENCH_TESTS.md`.

**Golden rules:** one program per CAN bus · weak level first · limb supported, e-stop in hand ·
the simulator ALWAYS in its own ROS domain (77) · never full strength on the bench.

Contents: [1 Every terminal](#1-every-terminal) · [2 Check before you start](#2-check-before-you-start-safe-nothing-moves) ·
[3 Bench configs](#3-bench-configs-movepy-make-config) · [4 The node](#4-the-node) ·
[5 Modes + novactl](#5-modes-and-novactl) · [6 Tools that move the leg](#6-tools-that-move-the-limb) ·
[7 Read-only tools](#7-read-only-tools) · [8 Calibration](#8-calibration-and-zeros) ·
[9 Simulator](#9-simulator-no-hardware) · [10 Tests](#10-tests-and-checks) ·
[11 Services](#11-system-services-systemd) · [12 Upper body](#12-other-limbs-upper-body) ·
[13 Recipes](#13-recipes-common-combinations) · [14 When something is wrong](#14-when-something-is-wrong)

---

## 1. Every terminal

```bash
cd ~/jp_ws
source install/setup.bash          # after every build, in every new terminal
```

Real robot: default ROS domain (0). Simulator: `export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
in EVERY terminal that talks to the simulator (otherwise your tools could reach the real robot).

| variable | what | default |
|---|---|---|
| `NOVA_NS` | which node the tools talk to | `/nova` (lower body); `/nova/upper` for the arms |
| `NOVA_CONFIG` | that node's full config | `src/nova_control/config/nova_robot.yaml` |
| `NOVA_STATE` | where bench configs + readings go | `~/jp_ws/state` |

## 2. Check before you start (safe, nothing moves)

| command | what it tells you |
|---|---|
| `ip -br link show type can` | can0 / can1 exist and are UP |
| `ip -s -d link show can0` | CAN state (ERROR-ACTIVE = good, ERROR-PASSIVE = nobody ACKs, BUS-OFF), error counters, bus-off count since boot, TX/RX packets |
| `ip -s link show can0` twice, a few s apart | counters moving with no node running = **someone else is on the bus**: stop |
| `ps aux \| grep -E "nova\|gr0x" \| grep -v grep` | no other node / script running |
| `systemctl is-active nova-can nova-can-watchdog nova-control gr0x-can gr0x-motor` | expected: active, active, inactive, inactive, inactive |
| `dmesg \| grep -i mcp251 \| tail` | CAN driver errors (`BUG! echo_skb` = driver dead -> reboot) |
| `cat /run/nova-can/status-can0` | last thing the CAN watchdog did (missing file = it never had to) |
| `python3 tools/check_bus.py --skip-power` | which motor ids answer on which bus (query frames only) |
| `python3 tools/read_leg.py --once` | positions / states of every motor; never enables anything |

## 3. Bench configs (`move.py make-config`)

```bash
python3 tools/move.py make-config --leadscrews      # writes state/move_{weak,medium,strong,policy}.yaml
python3 tools/move.py make-config --side left        # left leg instead (prefix of motor names)
```
Run it again after **every** edit of `nova_robot.yaml` (the tools refuse stale configs: they
compare the config hash the node reports).

| level | joint torque caps (hip pitch/roll/yaw, knee) | max speed | leadscrews | targets |
|---|---|---|---|---|
| `weak` | 12 / 12 / 5 / 8 N m | 11 deg/s | 1.2 N m, 5 mm/s | clamped + ramped |
| `medium` | 22 / 15 / 7 / 22 | 46 deg/s | 1.5 N m, 15 mm/s | clamped + ramped |
| `strong` | 40 / 20 / 11 / 40 | 86 deg/s | 2.0 N m, 30 mm/s | clamped + ramped |
| `policy` | like strong | 172 deg/s | like strong | **passthrough** (like the final robot: straight to the PD, soft stop + limit brake). Only for `traj_test` / `characterize`; `move.py` and `bench_check` refuse it |

Joints not in the table (other limbs) get 10 / 20 / 33 / 33 % of their cap. Everything not of
that side is unpowered.

## 4. The node

```bash
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml
```
| argument | default | |
|---|---|---|
| `config_file:=` | `nova_robot.yaml` (full strength) | use a bench config on the bench |
| `namespace:=` | `/nova` | `/nova/upper` for the arms |
| `allow_full_strength:=` | `false` | `nova_robot.yaml` is refused without `true`. **Never on the bench** |

Stop it with **Ctrl+C**: it stops every motor in shutdown. It starts in DISABLED: nothing moves
until something calls `enable`.

**What a good startup log looks like:**
- one line per motor: `bus/id model +dir torque_limit zero` (`[inactive]` = not powered in this config)
- limits per joint, `(measured_ranges_deg = the hardware)` for measured joints
- `right_*_prismatic: persisted HOMED theta_abs=...` (leadscrews know where they are)
- `NOVA control up at 200 Hz - mode DISABLED`
- **fine on the bench:** `memory not locked`, `control thread is NOT real-time` (real-time setup is a later task)
- **not fine:** `CAN TX stuck (...)`: read the cause (section 14); `UNHOMED` on a leadscrew you use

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

`move.py`, `bench_check`, `characterize`, `traj_test` call enable + arm for you and damp/disable at
the end. `novactl` (in another terminal) is for doing it by hand and for watching:

| command | when | what |
|---|---|---|
| `ros2 run nova_control novactl status` | any time | live mode, motors, joints (Ctrl+C quits). `--once` = one print |
| `novactl enable` | DISABLED, DAMP | clear faults, write torque caps into the motors (read back), enable, soft-start to default pose -> STANDBY |
| `novactl arm` | STANDBY | -> ACTIVE (follow actions) |
| `novactl disarm` | ACTIVE | -> STANDBY (hold default pose) |
| `novactl damp` | any | soft, the leg sinks slowly: **support it** |
| `novactl disable` | any | motors off (limp): **support the leg** |
| `novactl estop` / `clear_estop` | any | software e-stop latch -> DAMP; clear it before enabling again |
| `novactl clear_faults` | DAMP | clear motor faults (stays soft) |
| `novactl blackbox` | any | save the last seconds of every joint to `state/blackbox/` (automatic on faults) |
| `novactl move knee -0.5 --seconds 3` | ACTIVE | publish targets (rad / mm) for a few seconds. Prefer `move.py` |

Plain ROS equivalents: `ros2 service call /nova/control/enable std_srvs/srv/Trigger` (and arm,
damp, ...); `ros2 topic echo /nova/observations`; `ros2 topic echo /diagnostics`;
`ros2 topic hz /nova/observations` (should be ~200).

## 6. Tools that move the limb

All need the node running with a bench config. Each one: limb supported, e-stop in hand. If the
tool dies, the node damps after the action timeout.

### `move.py`: move joints by hand
```bash
python3 tools/move.py [--speed 10]
```
| type | does |
|---|---|
| `knee -20` / `hip_yaw 30` / `hip_pitch 10` / `hip_roll -5` | joint to that angle, deg (any unique part of the name) |
| `upper 20` / `lower 20` | one leadscrew to mm (0 = retracted, max 85) |
| `grow 40 50` | both leadscrews to 40 mm together at 50 % of the level's top speed |
| `all 0` | every joint to 0 and leadscrews to 0 (`all 10` = joints 10 deg, screws 10 mm) |
| `home` | the default pose (the policy's start pose) |
| `show` | positions / torques |
| `off`, `q`, Ctrl+C | soft, then off (support the leg) |

### `bench_check.py`: PASS/FAIL health check
```bash
python3 tools/bench_check.py                          # every powered joint, +-5 deg, screws 10 mm
python3 tools/bench_check.py --joints knee,hip_yaw --amp 10 --screw-mm 20
```
Measures overshoot, final error, settle time, peak torque, faults. Report:
`state/readings/bench_<time>/report.txt`. Weak -> medium -> strong, each must pass first.

### `characterize.py`: friction, inertia, gravity, noise
```bash
python3 tools/characterize.py --plan                   # prints what it would do, no motion
python3 tools/characterize.py --joints knee            # one joint (run twice: numbers must agree within ~20 %)
python3 tools/characterize.py --joints prismatic       # the leadscrews
python3 tools/characterize.py --reanalyse state/readings/char_<time>   # re-fit old data, no ROS
```
Best on `move_strong.yaml`, leg hanging free. Gives `params.yaml` for the sim and a measured
`brake_decel`.

### `traj_test.py`: policy-like moves
```bash
python3 tools/traj_test.py knee -5 -60 1.0                       # joint start end seconds (deg)
python3 tools/traj_test.py hip_pitch -5 80 1.0 --no-back
python3 tools/traj_test.py hip_yaw -40 40 0.6 --profile linear   # crude policy: torque spike?
python3 tools/traj_test.py knee -5 -60 1.0 --repeat 3 --hold 2
python3 tools/traj_test.py knee -40 40 0.6 --profile linear --past-limit   # limit-brake test
```
On `move_policy.yaml` = the final node's behaviour at reduced torque. Reports lag, tracking
error, overshoot, peak speed/accel, torque, limit-brake events. Goes SLOWLY to the start first and
waits for Enter.

`--past-limit`: the target goes BEYOND the joint limit on purpose (knee only: it straightens
onto +0.5° with no hard stop right behind). Limit-brake events are expected and do not abort.
PASS = the joint stopped no more than 1.5° past its limit. Policy level, e-stop in hand; start
at 0.6 s, then 0.4 s. Background: MANUAL §10.

### `slow_test.py`: find a range carefully (hold-to-run)
```bash
python3 tools/slow_test.py make-config
python3 tools/slow_test.py run --joint right_knee_pitch --limit 5 [--speed 5]
```
Hold SPACE to move, release = stop. Stops by itself on contact. For measuring ranges, not tests.

## 7. Read-only tools

| command | what |
|---|---|
| `python3 tools/read_leg.py` | live table of motor positions (raw deg), state, temp. `m` = note, `z` = reset min/max, `q` = quit. `--once`, `--leg right\|left\|both`, `--pure-read`. **Node must be stopped** (one program per bus) |
| `python3 tools/check_bus.py` | which ids answer on which bus, how reliably; asks you to cycle power. Checks only the buses **enabled in the config** (today can0). `--skip-power`, `--bus can1` (on purpose only), `--expect right`. **Never probe a port with nothing plugged in**: on 2026-12-04 that crashed the CAN driver (MANUAL §17) |
| `ros2 run nova_control novactl status` | node's view (node running) |
| `python3 tools/ankle_explore.py` | **map the ankle by hand** (motors limp, node stopped): `f` flat, `1` pitch-only sweep, `2` roll-only sweep, `3` free sweep, `p` mark a pose + type the foot angles, `q` quit → report with provisional zeros, motor ranges, coupling vs the config, fitted `ankle_linear`, foot workspace. `--ankle left_ankle`; `ankle_explore.py analyze <dir>` redoes the report |
| `python3 tools/ankle_test.py make-config` | write `state/ankle_test.yaml`: ONLY the right ankle's two motors powered, 3 N·m cap, 9°/s, starts/ends with the foot flat |
| `python3 tools/ankle_test.py [--deg 5]` | **powered ankle sign test** (node running `ankle_test.yaml`): pitch ±deg, roll ±deg (max 8), asks after each move whether the foot went the right way (+ pitch = toes down, + roll = CCW seen from behind). Wrong → motors soft + which signs to flip. Result in `state/readings/ankle_test_*.txt` |
| `python3 tools/ankle_test.py sweep [--speed 8] [--size 0.9]` | **ankle envelope + friction map**: slow pitch-only and roll-only back-and-forth (friction at the foot), then the edge of the allowed range both ways (tracking, highest efforts, binding check). Any bench config that powers the ankle. Report + CSV in `state/readings/ankle_sweep_*` |
| `python3 tools/ankle_test.py demo [--speed 30] [--size 0.6]` | **showcase**: nods, rolls, circles both ways, figure 8. 30°/s needs `move_medium.yaml` made with `--ankle` (`ankle_test.yaml` caps it at 7°/s) |
| `python3 tools/move.py make-config --ankle [--leadscrews]` | bench levels that ALSO power the right ankle (weak/medium/strong = 3/6/10 N·m per motor, the level's speed). Then `move.py`: `ankle_pitch 10`, `ankle_roll -8`, `show`, `home`, `all 0` |
| `ros2 run nova_control nova_supervisor` | **supervisor**: DAMPs the robot when `/nova/health` is ERROR > 1 s or silent, or a heartbeat stops. Heartbeats: `--ros-args -p heartbeats:="['/operator/ok:0.3']"`. Status on `/nova/supervisor`. Can only call `damp`. MANUAL §12 |
| `ros2 run nova_control nova_health --print` | **robot health** (heartbeat): every control node, motors, sensors, Pi temperature, under-voltage, disk, CAN watchdog. Publishes `/nova/health` (2 Hz) + `/diagnostics`. Never commands anything. Both bodies: `--ros-args -p instances:="['/nova','/nova/upper']"`; with the IMU node: `-p expect_sensors:=true`. MANUAL §12 |
| `ros2 topic echo /nova/health` | the one-line robot verdict (OK / WARN / ERROR + worst problems) |

## 8. Calibration and zeros

| command | what | when |
|---|---|---|
| `novactl calibrate right_knee_pitch` | current pose = zero for that joint | node in DISABLED, joint held at its zero pose |
| `novactl prismatic-zero right_upperleg_prismatic` | current position = 0 mm | leadscrew fully retracted (as defined) |
| `python3 tools/leadscrew_trim.py right_lowerleg_prismatic -0.5` | shift a leadscrew's 0 by a few mm | **node stopped**; max 3 mm per call |

Never re-zero a motor in motor_studio: zeros live in software. Changing a joint range: docs/REFERENCE.md
"Changing a joint range" (edit `measured_ranges_deg`, then `move.py make-config`).

## 9. Simulator (no hardware)

The real controller against simulated motors (inertia, friction, gravity, hard stops). Same
topics, same tools.

```bash
# every terminal:
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && source install/setup.bash
ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/state/move_medium.yaml   # terminal 1
python3 tools/move.py                                                                       # terminal 2
```
Shortcut: `learning/sim/run_sim.sh` (sets the domain). Upper-body example:
`ros2 launch nova_sim nova_sim.launch.py namespace:=/nova/upper config_file:=<arm bench config>`.

## 10. Tests and checks

| command | what | time |
|---|---|---|
| `scripts/check_all.sh` | build + 79 C++ tests + Python tool tests + syntax + course solutions | ~2 min |
| `scripts/check_all.sh --sim` | + simulator end-to-end smoke test (domain 78) | +2 min |
| `colcon build --packages-select nova_control` | rebuild one package | |
| `colcon test --packages-select nova_motor_core && colcon test-result --verbose` | C++ tests only | |
| `python3 -m unittest discover -s tools/tests -v` | Python tool tests only | 3 s |

**Stop the real node before building** (the build replaces the files it runs from). CI on GitHub
runs `check_all.sh --sim` on every push / pull request.

## 11. System services (systemd)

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

## 12. Other limbs (upper body)

Same library, own Pi, own config, own namespace. Example:
```bash
export NOVA_NS=/nova/upper NOVA_CONFIG=$HOME/jp_ws/src/nova_control/config/upper_body.yaml NOVA_STATE=$HOME/jp_ws/state/upper
python3 tools/move.py make-config --side right_arm --leadscrews
ros2 launch nova_control nova_control.launch.py namespace:=/nova/upper config_file:=$NOVA_STATE/move_weak.yaml
python3 tools/move.py              # now talks to /nova/upper
```

## 13. Recipes (common combinations)

**A. First thing of a bench day**
```bash
scripts/check_all.sh && source install/setup.bash        # if the code changed
ip -s -d link show can0 ; systemctl is-active nova-can-watchdog
python3 tools/move.py make-config --leadscrews            # if nova_robot.yaml changed
```

**B. Move the leg by hand** (terminal 1 node, terminal 2 move, optional terminal 3 status)
```bash
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml
python3 tools/move.py
ros2 run nova_control novactl status
```

**C. Health check, increasing strength**: node on weak -> `bench_check.py` -> Ctrl+C node ->
medium -> `bench_check.py` -> strong -> `bench_check.py`. Keep the three report paths.

**D. Measure the leg**: node on strong -> `characterize.py --joints <j>` for each joint, twice ->
`--joints prismatic`.

**E. Final-node behaviour**: node on `move_policy.yaml` -> `traj_test.py ...`.

**F. After changing a limit / gain in `nova_robot.yaml`**: stop node -> `scripts/check_all.sh` ->
`move.py make-config --leadscrews` -> try it in the simulator (section 9) -> weak on the robot.

**G. Try anything new safely**: simulator first (section 9), then weak on the bench.

## 14. When something is wrong

| you see | means | do |
|---|---|---|
| `CAN TX stuck (no ACK)` | no motor acknowledges | motor power on? e-stop released? connector? It recovers by itself |
| `CAN TX stuck (bus-off)` | wiring / termination / short | the kernel restarts it; if it repeats, check wiring |
| `CAN TX stuck (driver hung)` | mcp251xfd driver stuck | the CAN watchdog resets it (`journalctl -u nova-can-watchdog`); if `REBOOT NEEDED`: reboot |
| `CAN watchdog service not running` | `nova-can-watchdog` not active | `sudo systemctl enable --now nova-can-watchdog` |
| `another program on the bus` | two programs on one CAN | stop the other one (section 2) |
| tool says config is **stale** | `nova_robot.yaml` changed | `move.py make-config --leadscrews`, restart the node |
| `enable` refused: `offline` | motor not answering | power, bus, id (`check_bus.py --skip-power`, node stopped) |
| `enable` refused: `not calibrated` / `UNHOMED` | no zero for that joint / leadscrew | section 8 |
| mode goes to DAMP | fault, e-stop or no actions | `novactl status` shows the reason; `ros2 topic echo /diagnostics`; `state/blackbox/` |
| `lag fault` | joint can't follow (blocked, too weak) | look at the leg; lower speed; higher level only if weak passes |
| leadscrews don't move at weak | torque too low to break loose | weak is 1.2 N m since 2026-12-02; report it |
| `sudo ip link set can0 down` hangs | driver dead | reboot the Pi |
