# First-hardware bench tests (in this order)

Works for ANY limb: for the arms set `NOVA_NS=/nova/upper NOVA_CONFIG=<arm config>
NOVA_STATE=~/jp_ws/state/upper` in every terminal (docs/ARCHITECTURE.md section 3). After the
steps below, the scripted checks are: `tools/bench_check.py` (PASS/FAIL), `tools/characterize.py`
(friction / inertia / noise, run twice), `tools/traj_test.py` on the `policy` level (docs/REFERENCE.md "Bench
tools"). Try every step in the simulator first (`ros2 launch nova_sim nova_sim.launch.py`).

Rules for every test: one leg only, leg hanging free on the gantry, hardware e-stop in hand,
low torque limits (the config defaults), `novactl status` open in a second terminal,
`ros2 topic echo /diagnostics` in a third. Stop at the first surprise. After ANY surprise run `novactl blackbox` (or look in
`state/blackbox/`: every fault saves one automatically) and keep the csv - it shows the last
4 s of every joint and motor.

## 0. Preparation
- [ ] Old programs stopped: `sudo systemctl stop gr0x-motor my-robot`, motor_studio closed.
- [ ] CAN up with `restart-ms 100` (README).
- [ ] Only the connected leg's bus is `enabled: true` in `nova_robot.yaml`.
- [ ] Real-time permissions set (README), `/diagnostics` shows `realtime: yes`.

## 1. Communication (motors powered, node running, NOTHING enabled)
- [ ] `novactl status`: all 8 motors `on = Y`, `flt = 0`, `mode = 0` (Reset), age < 30 ms.
- [ ] Turn each joint by hand: its `pos_raw` changes smoothly. Note which id moves: matches config?

## 2. Motor native direction (one motor, once)
- [ ] Looking at the OUTPUT FACE of one motor, turn it counter-clockwise by hand.
      `pos_raw` increases -> `motor_native_positive: ccw` is right. Decreases -> set `cw`.

## 3. Joint directions + calibration (still DISABLED)
- [ ] Put the leg in the **joint-zero pose** (URDF zero, use a jig if possible), foot flat.
- [ ] `novactl calibrate` -> every joint reads ~0 in `novactl status`.
- [ ] Move each joint by hand in its **URDF-positive** direction: the joint `pos` must increase.
      If it decreases, flip that motor's `positive_direction`, restart, recalibrate.
- [ ] Move each joint to both mechanical ends by hand (`tools/read_leg.py`, column `pos deg`) and
      write both numbers in `measured_ranges_deg` (top of `nova_robot.yaml`). The node keeps 6 deg
      of margin and prints the resulting limits in rad and deg at start-up.

## 4. Power-cycle keeps the position (validates the turn resolution)
- [ ] Hold a non-zero pose (e.g. knee 0.5 rad). Cut motor power (e-stop), restore it.
      `novactl status` must show the same joint angles after ~1 s.
- [ ] Leadscrew: turn the RS00 by hand 1.5 turns (or with the screw detached), power-cycle,
      check `pos_raw` comes back in 0..2pi at the same physical angle. **If the power-on angle is
      NOT the same physical angle, the leadscrew persistence must be replaced by homing at every
      boot. Tell JP before going further.**

## 4b. Slow + weak test of each joint (first powered test; needs 1 and 3 done)
Only hip + knee are powered, with torque caps, 6 s soft start and hold-to-run. Leg supported, e-stop in
hand, power-cycle test (4) done, reader closed.
- [ ] `python3 ~/jp_ws/tools/slow_test.py make-config` (again after EVERY edit of nova_robot.yaml)
- [ ] Terminal 1: `ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/weak_test.yaml`
- [ ] Terminal 2: `python3 ~/jp_ws/tools/slow_test.py run --joint right_hip_yaw --limit 5`, then 10, 20, ...
      Direction as printed? Knee, hip pitch, hip roll after that (gravity loads them more).
- [ ] Note every "stopped at" angle. Then put the real end of travel in `measured_ranges_deg`.

## 5. First enable (leg hanging)
- [ ] `novactl enable` -> SOFT_START -> STANDBY, leg moves slowly to the default pose and holds.
- [ ] Push a joint gently: it resists. `novactl damp`: it gets soft but slows motion.
- [ ] `novactl disable`: limp.
- [ ] Hardware e-stop while in STANDBY: node -> DISABLED ("ALL motors lost"). Release the e-stop:
      it must STAY disabled.
- [ ] Kill test: in STANDBY, `pkill -9 -f nova_control_node`. Every motor must go limp within
      ~0.2 s (motor-side canTimeout). Restart the node afterwards.

## 6. Ankle signs and range (DISABLED, by hand)
- [ ] Toe up / toe down: `*_ankle_pitch` follows the URDF sign? Inner/outer edge up: `*_ankle_roll`?
      Wrong sign -> flip the matching coefficient signs in `ankle_linear`.
- [ ] Measure the real pitch range (foot flat roll = 0) and the roll range. Expected: much
      smaller than the sim's +-0.87 / +-0.44. Report the numbers.

## 7. Leadscrew (one limb, then the others)
- [ ] Retract fully by hand/jog -> `novactl prismatic-zero right_upperleg_prismatic`.
- [ ] `novactl enable`, then in STANDBY: `novactl move right_upperleg_prismatic 5 --seconds 3`.
      It must GROW 5 mm. Wrong direction -> STOP, flip `positive_direction`.
- [ ] 5 -> 20 -> 40 -> 60 -> 80 mm in steps. Watch for "position jumped" events: the motor's
      feedback loops at +-4pi (2 turns), the node must count through it.
- [ ] Back to 1 mm. Restart the node: position still correct (persistence).

## 8. Watchdog + rate limit (ACTIVE)
- [ ] `novactl arm`, then `novactl move right_knee_pitch 0.3 --seconds 2`: moves at <= 5 rad/s,
      then DAMP ~100 ms after the publisher stops.

## 8b. ros2_control front-end (only after 1-8 pass with the node)
- [ ] Stop the node. `ros2 launch nova_ros2_control nova_ros2_control.launch.py`: component
      `inactive`, motors limp, `/joint_states` shows the same angles as `novactl status` did.
- [ ] `ros2 control set_hardware_component_state nova active`: soft start, then
      `nova_status/mode` = 4 (ACTIVE), holding the default pose.
- [ ] Activate `position_controller`, publish a small knee change (0.1 rad): it follows.
- [ ] `set_hardware_component_state nova inactive`: limp.

## 9. Measurements to log
- [ ] Idle power with all motors enabled and holding.
- [ ] `/diagnostics`: loop_hz, max_wakeup_late_us, overruns during a 10 min run.
- [ ] Standing on the gantry: each joint effort vs the sim standing torques (within ~20%).
