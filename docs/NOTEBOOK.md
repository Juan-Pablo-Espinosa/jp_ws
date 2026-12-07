# NOVA lower body: notebook

Diary + state of the project. Newest entry first. Anyone (human or Claude) who works on this
adds an entry at the end of a session and keeps **What is left** true. Rules: `CLAUDE.md`.

---

## Start here (new Claude session, state at 2026-12-06 night)

Everything is committed and pushed (de1b2dc); `check_all.sh --sim` passes. Read `CLAUDE.md` rules
first. The agreed queue, in order (ask JP before starting each):
1. **IMU watchdog in ACTIVE**: no valid IMU sample for ~50 ms while ACTIVE → DAMP (today ≥ 1 s via
   health + supervisor). Proposed to JP, not yet approved.
2. **Fault-injection soak test** in the simulator: motor dropout, policy stops, bus errors,
   IMU loss, for a long run; every fault must end in DAMP with a black box.
3. Small core items: R6 (read back canTimeout), R7 (fault-bit names), R10 (stale/repeated action
   check with a sequence number or stamp age).
4. Teammate tasks (non-critical, Claude reviews their work): R11 ONNX benchmark, R5 RT
   measurements, S6 wear report, U7, R4.
Waiting on JP / hardware: the zero tool, the left leg, the IMU (S1), the policy, the RT setup (#10).

---

## Next bench session (JP): showcase for photos / video

New configs first (the leadscrews AND the ankle powered), leg hanging free, clear of the stand:
```bash
cd ~/jp_ws && source install/setup.bash
python3 tools/move.py make-config --leadscrews --ankle
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_policy.yaml
python3 tools/showcase.py --size 0.5          # first run: half size, watch the clearances
python3 tools/showcase.py                     # full show, ~2.5 min
python3 tools/showcase.py --parts poses --hold 2   # just the poses, held 2 s each for photos
python3 tools/showcase.py --parts walk        # only the walking, e.g. for a video clip
```

---

## What is left (the full list, in order)

Legend: [JP] needs JP on the robot · [code] code work · [policy] for whoever trains the policy ·
[hw] hardware / CAD.

### A. Measure the real leg (next bench sessions)
1. [JP] `python3 tools/move.py make-config --leadscrews` (configs are stale after every change
   to `nova_robot.yaml`).
2. [JP] `bench_check.py` on weak -> medium -> strong. Keep the reports. Watch hip yaw overshoot
   (sim gains give it a damping ratio ~0.5).
3. [JP] `characterize.py` on `move_strong.yaml`, leg hanging free. Run it **twice**: numbers that
   change > 20 % are not settled. Gives per joint: friction (Fs, b), inertia J, gravity, sensor
   noise, a measured `brake_decel`, and the leadscrews' drag + the torque cap they need.
4. ✓ (2026-12-02) `brake_decel` / `inertia` / `gravity` per joint; the brake follows the running
   torque cap. Left: the knee `--past-limit` test on the robot. (Leadscrew torque: weak 1.2 / medium 1.5 N m since 2026-12-02,
   0.4 stalled them on 2026-12-01; confirm on the bench.)
5. [JP] `traj_test.py` on `move_policy.yaml`: e.g. `knee 0 -60 1.0`, `hip_pitch 0 80 1.0`,
   `hip_yaw -40 40 0.6`. This is the final node's behaviour at reduced torque. Compare the lag
   and sag with the sim (same kp/kd).
6. [policy] Send them the `params.yaml` from 3: friction_static / friction_dynamic / armature for
   IsaacLab's IdentifiedActuator, sensor noise vs their observation noise, and ask them to
   randomize the default joint positions (+-0.05 rad like Berkeley) because our zeros are eyeballed.
7. [policy] Check that the sim's joint limits match `measured_ranges_deg` (hip yaw was just
   changed to ~+-90 deg by JP on 2026-12-01).

### B. Things the robot needs before it walks
8. [code][JP] **Ankle** (right ankle measured, signs checked, enabled and tested 2026-12-06).
   Left: measure it with `ankle_explore.py` and fit its matrix like the right one. Both: measure
   overshoot of fast moves into a motor limit; maybe run the ankle PD in joint space as torque,
   like the sim (kp 150, kd 4.81 / 1.645). The limit brake does NOT cover the ankle (the
   per-motor clamp + motor-range DAMP fault do).
9. [hw][code] **Exact zeros**: a jig or repeatable procedure, then `novactl calibrate`.
10. [JP] **Real-time setup** on the Pi: README §15 step 5 (permission for real-time priority + locked
    memory, log out/in), then `/diagnostics` must show `realtime: yes`. Then measure (task R5):
    `cyclictest` + the node's wake-up lateness on the stock kernel; only if the worst case is bad,
    the real-time kernel + isolated cores. Numbers go in this notebook.
11. [JP][code] **Left leg**: plug in, can1, measure ranges, directions (leadscrews still `cw`
    unverified), calibrate.
12. [policy][code] **Policy link**: the Jetson copies the observation stamp into the action;
    measure `obs_to_action_latency`; confirm the observation has everything the policy uses
    (IMU from the sensors node).
13. [code] ✓ **Fall detection** (R2, 2026-12-06, simulator only; check on the robot once S1's IMU
    runs). Left: a fast "no valid IMU while ACTIVE → DAMP" watchdog, a **fault-injection soak test** (motor dropout, policy stop,
    bus errors), first policy runs in a harness.
14. [hw][code] **Leadscrew limit switches** (one NC switch per limb at the retracted end): home at
    every start, before walking. ✓ Meanwhile (2026-12-06): a save taken while the screw MOVED is not
    trusted at the next start (UNHOMED), and `tools/leadscrew_set.py` sets an UNHOMED screw by hand.
15. [JP] Verify everything marked VERIFY in `nova_robot.yaml` (temperatures, ankle signs ...).

### C. "Industrial grade" gaps (what a product would still need)
16. [code] Persistent logging of every session (events + 200 Hz data ring) with rotation, not
    only the black box on faults.
17. [code] ✓ Live health monitor `nova_health` (2026-12-02). Still open: health over time: temperatures, friction drift (re-run characterize
    monthly and compare), CAN error rates.
18. [code] Watchdog between the node and systemd (sd_notify) so a hung node is restarted safely.
19. [code] Config signing / versioning: the node logs the config hash; the policy should refuse
    a config it was not trained with.
20. [code] ✓ CI exists (`.github/workflows/ci.yml` runs `check_all.sh --sim`: build, unit tests,
    tool tests, sim smoke, supervisor, fall). Left: a scripted simulator run of
    `bench_check`/`traj_test` in it.

---

## Notes and insights (things that are easy to forget; add to this)

Hardware / bench
- **"CAN TX stuck" usually means nobody ACKs** (motor power off / e-stop), not a dead driver. The
  kernel sends a state-change error frame only ONCE: a node started after the bus went
  error-passive never hears it. So the node asks the kernel (netlink) for the state instead.
  `ip -s -d link show can0` shows it by hand (state, berr-counter, bus-off count since boot).
- **Bench configs go stale** after ANY change to `nova_robot.yaml`; the tools refuse them. Fix:
  `move.py make-config --leadscrews`. The configs also carry the config hash the tools match.
- **Leadscrews need torque to break loose**: weak (0.4 N m) stalls them (2026-12-01), ~0.8 N m
  was measured to move them on 2026-11-23, strong (2 N m) works. They are not back-drivable, so
  they keep position across power cuts (3-turn test passed).
- **After an e-stop the mcp251xfd CAN driver can crash** (kernel Oops, `ip link down` hangs).
  Only a reboot fixes it; the node reports "TX STUCK".
- **The leg is shared** (Skye runs it too). Two programs on one bus = chaos; check before running.
- **Limits from a zero**: joint = sign * (motor - zero). Hip yaw: zero 177.43 deg (3.0967 rad),
  cw (reversed). Measured range [a, b] gives limits sign*(a + 6 - zero) .. sign*(b - 6 - zero),
  swapped if sign is -1. For +-L deg: range = [zero - L - 6, zero + L + 6].
  (Claude got this wrong once by ignoring the reversed direction: check with
  `mv.joint_limits()` instead of by hand.)

Control
- **PD lag ~ kd/kp, gravity sag = gravity/kp.** Hip pitch: 0.24 s and ~6 deg at 80 deg. The sim
  has the same, the policy learned it: not a bug. Damping ratio (kd + b)/(2 sqrt(kp J)); hip yaw
  with the sim gains ~0.5 -> small overshoot expected.
- **Stiff loops belong in the motor.** A Pi-side loop at 200 Hz that moves the target behind the
  joint rings on a light joint; the motor's internal loop does not. Same reason the leadscrew
  uses the motor's speed loop.
- **Passthrough = like the sim**: no ramp, no clamp, tracking fault off. Bench levels ramp.
  Never send step targets to a passthrough config (move.py/bench_check refuse it).

Identification
- **Fit friction from up-vs-down sweeps** (gravity cancels), then inertia/gravity by least
  squares. Fitting Fs*tanh(v) and b*v together is ill-conditioned (Fs +25 %, b negative in sim).
- The simulator's plant (src/nova_sim/src/nova_sim_node.cpp, kPlant) has known true values: use it to check any new
  analysis before trusting it on the leg.

Working here (for Claude)
- Simulator/tests only, `ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
- `pkill -f <pattern>` in the Bash tool can match its own shell (exit 144): harmless, check with
  `pgrep -af` afterwards.
- The simulator publishes observations WITHOUT header stamps: tools use arrival time.
- `colcon build` must rebuild all three packages after a core header change (stale ABI once).

Architecture decisions / ideas (2026-12-01, JP + Sourav)
- **IMU + foot contacts go to the PI directly** (JP: NOT the Jetson). The Jetson is for VLA/LLM.
- **Locomotion policy on the PI** next to the 200 Hz loop, as `.onnx` (ONNX Runtime on the CPU).
  Not trained yet; the robot is not built yet. Latency win comes from co-location, not from
  ros2_control. Conditions: benchmark the model on the Pi, observation built exactly like the
  sim, policy thread on its own core below the control thread, action watchdog unchanged.
- JP wants a **morphology-agnostic policy** (maybe teacher-student distillation; to be worked
  out). Only the deployed STUDENT runs on the Pi: keep it small (MLP, or a small transformer /
  graph net with one token per joint), export with fixed input shapes. A big teacher with
  privileged info never leaves training. Benchmark any candidate on the Pi before committing.
- ros2_control: OK as the front-end later (plugin already exists on the same core); its real
  benefits are standard controllers / MoveIt for arms, not latency.
- **IMUs**: Adafruit BNO085 (on-chip fusion, quaternion) + ICM-20948 (raw 9-DoF).
  BNO085 game rotation vector (no magnetometer: motors distort it) as primary over **SPI** (Pi
  I2C + BNO08x clock stretching = trouble); ICM-20948 on I2C as second source: gyro averaging
  (~sqrt 2 less noise) + disagreement check (stop walking if they disagree). Both rigid on the
  pelvis, axes = the sim's IMU frame. Measure their noise/latency and train with it.
  Industrial upgrade if ever needed: MicroStrain CV7 / VectorNav VN-100 / Xsens MTi.

### Pi 5 GPIO budget (PiCAN FD Duo Isolated fitted)
Source: this Pi's `/boot/firmware/config.txt` (authoritative) + copperhilltech.com product page
("Interrupt RX on GPIO25 and GPIO05"). The vendor user guide PDF link served a wrong file and the
schematic has no readable text: confirm on the board before wiring. No HAT ID EEPROM detected
(`/proc/device-tree/hat` absent).

Used by the PiCAN (SPI0):
| GPIO | header pin | use |
|---|---|---|
| 10 / 9 / 11 | 19 / 21 / 23 | SPI0 MOSI / MISO / SCLK (both MCP2518FD) |
| 8 | 24 | SPI0 CE0 -> controller with interrupt GPIO25 (`mcp251xfd,spi0-0,...,interrupt=25`) |
| 7 | 26 | SPI0 CE1 -> controller with interrupt GPIO5 (`mcp251xfd,spi0-1,...,interrupt=05`) |
| 25 | 22 | interrupt, CE0 controller |
| 5 | 29 | interrupt, CE1 controller |
| 5V, 3V3, GND | 2,4 / 1,17 / several | power |

Free for sensors (proposal, not wired yet):
| GPIO | pin | proposal |
|---|---|---|
| 2 / 3 | 3 / 5 | I2C1 SDA / SCL (already on: `dtparam=i2c_arm=on`) -> ICM-20948 (+ an ADS1115 ADC for analog foot sensors if needed) |
| 21 / 20 / 19 | 40 / 38 / 35 | SPI1 SCLK / MOSI / MISO -> BNO085 (needs `dtoverlay=spi1-1cs` or `spi1-2cs`, JP adds it) |
| 18 | 12 | SPI1 CE0 -> BNO085 CS |
| 23 / 24 | 16 / 18 | BNO085 INT / RESET |
| 22 | 15 | ICM-20948 INT (optional) |
| 6, 12, 13, 16, 17, 26, 27 | 31, 32, 33, 36, 11, 37, 13 | spare: foot-contact switches (digital) etc. |
| 14 / 15 | 8 / 10 | UART (`enable_uart=1`, may be the console) - avoid for now |
| 0 / 1 | 27 / 28 | ID EEPROM pins: leave free |
Check: the PiCAN covers the 40-pin header -> a stacking header / pass-through is needed to reach
these pins (verify on the board). Analog foot sensors (FSR) need an ADC: the Pi has none.

---

## Diary

### 2026-12-06 night (Claude): fall detection (R2) with a fake IMU

- **CI was red since #8 (Dec 5).** The cause now: the GitHub container has no `~/jp_ws`, so
  `move.ankle_limits` could not read `~/jp_ws/calibration/calibration.yaml` and fell back to the
  config box; 2 ankle tool tests failed. Fix: `move.repo_path()` uses the repo's own copy when
  `~/jp_ws` does not exist (on the robot it is the same file). Reproduced with an empty HOME, then
  84/84. Logs on GitHub are admin-only: JP can open a failed run → the red step to read them.
- **Diagrams (Mermaid, drawn by GitHub and VS Code):** README (system, who can stop the robot,
  modes), MANUAL (§1 computers, §4 threads + one tick, §5 modes, §6 stop layers + fall detection,
  §9 leadscrew startup, §12 health/supervisor), ARCHITECTURE §1-2, COMMANDS §0 (which config).
  To see them in VS Code: the extension `bierner.markdown-mermaid` (recommended in
  `.vscode/extensions.json`). Written as text, not rendered on the Pi (no Node.js); check them on GitHub.
- **Git:** JP's push failed through a dead VS Code login socket. The Pi's default SSH key
  (`~/.ssh/id_ed25519`, "robot-pi") is the **team deploy key for gr0x_robot_ws**: don't overwrite it.
  `jp_ws` now pushes with JP's own key `~/.ssh/id_ed25519_jp` (repo setting `core.sshCommand`). Pushed 9c1b023.
- **Fall detection:** `FallDetector` in `nova_motor_core` (`fall.hpp/.cpp`). Base tilt from the IMU
  quaternion (or the accelerometer if there is no orientation) > 60° for 0.1 s → fault → DAMP.
  Fires once per fall, re-arms after 1 s upright. Invalid samples (imu_valid false, not a rotation,
  free fall, NaN) restart the timer. Config `safety.fall` (enabled, max_tilt_deg 20..85,
  hold_s 0..0.5, rearm_s). The node and the simulator subscribe to `/nova/observations` source
  `sensors`. With no IMU nothing changes. In DISABLED it only logs.
- **`tools/fake_imu.py`:** publishes the IMU like the future sensors node, with scenarios
  `still/lean/spike/invalid/fall/getup`, `--accel-only`. It refuses domain 0 unless `--real`.
- **`scripts/sim_fall.sh`** (domain 76, in `check_all.sh --sim`) runs 9 scenarios: leaning to
  50°, an 80° spike of 60 ms and an invalid IMU don't DAMP; a fall does, with both IMU kinds; after
  getting up it is armed again. **ALL PASS.**
- **Tests:** 10 new C++ → 100 pass; 3 new tool tests → 84 pass; sim smoke ALL PASS. Clean env.
- **Supervisor flake repeated** (test heartbeat 0.31 s against 0.30, right after the smoke test).
  As planned, the test heartbeat limit is now 0.5 s (only in `sim_supervisor.sh`; the supervisor is
  unchanged).
- **Not done (ask JP):** DAMP when the IMU goes invalid or silent while ACTIVE, within ~50 ms. Today
  that takes ≥ 1 s (health + supervisor). Needed before the policy runs.

### 2026-12-06 evening (Claude): docs, leadscrew safety

- **COMMANDS rewritten** (JP: "easier to understand"): §0 "which config for which tool" (node
  level + make-config flags + leg state per tool); every tool as a card: does / needs / run /
  arguments / how to change it / output. README status + day-to-day, MANUAL ankle row, bench
  session, file map, measured numbers (ankle friction) updated. Links checked: 0 broken.
- **Leadscrew saved-while-moving (JP's concern):** `PrismaticState` gains `still` and `manual`
  (old files: still=true, manual=false, so today's file keeps working). The file says "moving" as
  soon as the node drives a screw (or it turns > 0.5 rad/s), "still" again when it stops
  (v_cmd 0, < 0.3 rad/s: hysteresis over the ~0.15 rad/s noise). A start from a "moving" save ->
  UNHOMED with a message saying what to do. `manual` (from the new `tools/leadscrew_set.py`) -> the
  next start takes the motor turn nearest to the typed mm (up to 4 mm off), prints typed vs real,
  then clears the flag. Note from the code: the screw is NOT back-drivable (bench), so it does not
  slide while off; the risk was only a crash / power cut mid-move.
- Tests: 4 new C++ (moving save -> UNHOMED, still save trusted, hand-set picks the nearest turn
  incl. 2 mm and -2.5 mm off, file round trip + old files) -> 89 pass; 4 new tool tests -> 81 pass;
  sim smoke ALL PASS. Clean env.
- Flake: `sim_supervisor.sh` failed once ("health OK again") because the test's fake operator
  heartbeat came 0.34 s late (limit 0.30) while the Pi was busy building; the supervisor tripped
  correctly. Re-run alone: 8/8. If it repeats, give the test heartbeat more margin.
- NOT on the robot yet. First start after the update: the leadscrew lines should still say HOMED
  (the old file counts as still).

### 2026-12-06 later (Claude): showcase tool

- JP wants photos / video before the next safety work. New `tools/showcase.py`: plays the
  policy's role (50 Hz actions) with a pre-planned show: grow / shrink, stepping in the air,
  stepping while growing, high knee, kick, back swing, side lift, hip twist, ankle circles, home.
  The plan is checked before anything moves: every target inside the node's limits (ankle per
  motor), joint speeds under 80 % of the level's ramp and 50 % of the over-speed fault,
  leadscrews never past 75 mm, no jumps. Slower levels stretch the step period automatically
  (policy 1.7 s, strong 3.4 s, medium 6.3 s).
- The plan check caught a real bug on its first run (a late-bound loop variable made the walk
  end with the hip 17 deg off its pose): fixed before it ever reached a node.
- Simulator (clean env, domain 77): full show COMPLETED on move_policy.yaml (92 s) and
  move_strong.yaml (125 s), no faults. Hips trail the target by up to ~15-21 deg at speed: that is
  the policy gains' PD lag (kd/kp 0.24 s hip pitch, 0.38 s hip roll) + gravity sag, the same as
  the real knee's traj_test on 12-03 (lag 120 ms). So on the leg the swings look a bit smaller than
  planned. NOT run on the leg yet.
- 9 new tool tests (75 total pass). Decided with JP: leadscrew "still at save" flag + a manual
  set-position tool next (What is left #14), then fall detection with a fake IMU and the
  fault-injection soak. RT setup spelled out in #10. JP trains the policy himself; teammates get
  non-critical add-on tasks that Claude reviews.
- JP liked it; asked for a bigger, exaggerated walk, more growing, more poses. Now: thigh swing
  +-31 deg (was 17), knee lift 57 deg, swing = 60 % of the step; grow 70 mm (planner cap 75);
  the policy level may use 55 % of the 6 rad/s over-speed fault (no ramp there; the real knee did
  3.1 rad/s on 12-03), so the step stays 1.7 s. 'tricks' -> 'poses': + karate kick, arabesque,
  flamingo, hurdle, figure 4, leg circles, tall (leg out + grow to the max), foot wave, march;
  --hold for photos. Simulator: COMPLETED 162 s on move_policy.yaml, no faults; 77 tool tests.

### 2026-12-06 (JP on the leg, Claude reading the reports)

Right ankle on the leg with the per-motor limits node, all hanging free. **Everything passed.**
- Sign test (ankle_test.yaml, 3 N m): PASS. ±5° commanded -> 4.7-4.9° measured, cross-talk ≤ 0.1°.
- Sweep (7 °/s, 90 % of the range): reached pitch −20.1..+22.8°, roll ±18.2°. Tracking error max
  0.95°. Friction at the foot ~0.95 N m in both pitch and roll, gravity offset small. Edge efforts
  ≤ 1.8 N m of ~15 available: **no binding** anywhere on the edge.
- Demo on move_medium.yaml (60 % of the range): 15 °/s tracking error max 0.98° (median 0.45);
  30 °/s max 1.62° (median 0.69). Effort under 2 N m. Nods, rolls, circles, figure 8 all clean.
- The ±1° JP saw on the phone is within the phone's accuracy; the encoders track within ~1°.
- Still open: fast moves INTO a motor limit (overshoot) on the leg; ankle inertia/breakaway;
  left ankle unmeasured. RL notes §2, §5, §7, §8 updated.

### 2026-12-05 (Claude; JP on the ankle)
- **Right ankle mapped** with `tools/ankle_explore.py` (4 sessions; the good one is
  `ankle_20261205-122558`, 35 poses with the phone angle typed in).
  - Matrix (motor rad per foot rad): left_pitch 2.51, left_roll −2.28, right_pitch 2.38,
    right_roll 2.57. Fit error 1.2° pitch / 0.8° roll rms (≈ phone accuracy); linear is enough.
    CAD (2.16 / 2.13) was ~13 % low. Poses 1-7 left out (JP: rough); some notes read by hand.
  - Mechanical range: pitch −27.5 (toes up) .. +29.4 (toes down), roll ≈ ±24°.
  - Zeros: the fit agrees with `calibration.yaml` to < 1° of foot. Kept.
  - Signs (JP): pitch + = toes down; roll + = CCW seen from behind = right foot outside edge up.
    JP says the URDF's + roll is CCW; the viewpoint is still to be checked in IsaacLab.
- **Config (JP approved):** new `ankle_linear_r` (measured) for the right ankle; the left keeps
  the CAD `ankle_linear`. Right limits pitch −23..+25°, roll ±20° (new `ankle_roll_r`); right
  ankle motor ranges re-measured ([16.5, 166.0] / [338.0, 204.2]). Ankle motors stay DISABLED.
  - The node shrinks the box to fit all corners: **pitch −12.4..+13.5°, roll ±10.8°**. The sim's
    default ankle pitch (+12.5°) sits inside the soft-stop zone of that box. To decide before a
    policy uses the ankle (RL_TRAINING_NOTES §2).
- **ankle_explore fixes:** typed pose text was silently dropped unless it was exactly two
  numbers (JP lost the angles of session 3). Now any text is saved with the pose (marks.csv
  `typed` column + notes.txt), angles are read from sentences ("34 deg toes up pitch", "30 deg
  roll ccw"; no direction word = left as a note, never a guessed sign), and the report lists
  every pose with its note.
- New **`docs/RL_TRAINING_NOTES.md`**: signs, measured limits (coupled ankle table), ankle
  transmission + torque, gains, actuator data, randomization ranges, open items.
- Later the same day (JP): **roll sign confirmed in the URDF** (+ = CCW seen from behind, as in the
  config). JP: the measured ends are pretty much the linkage singularity -> new
  `measured_ranges_deg: ankle_margin: 10.0` (motor deg, ankle motors only; the rest keeps 6).
  Core change: `RobotConfig::ankle_range_margin` (config.cpp / controller.cpp) + 2 tests (83 pass).
  The node's right-ankle box is now pitch −11.5..+12.5°, roll ±10°: the sim's default pitch
  (12.5°) is ON the limit. Open decision for training (RL_TRAINING_NOTES §2).
- New **`tools/ankle_test.py`**: powered sign test on the leg (only the 2 ankle motors, 3 N·m,
  ramped, flat start/end, ±5° moves, y/n per move, wrong answer -> DAMP + what to flip). Checked
  in the simulator both ways (all yes -> PASS; a "no" -> DAMP, exit 1).
- **ankle_test on the leg (JP): PASS twice** (`ankle_test_20261205-131121`, `-131446`). Toes down for
  + pitch, CCW from behind for + roll. Tracking 4.6-5.0° for 5° commands at the 3 N·m cap;
  efforts < 1.1 N·m. Phone: 5 / 6 / 6 / 4° for ±5° (phone ±1°): the measured matrix holds.
- **Ankle enabled** (JP: "get it working"). Right ankle motors ON in `nova_robot.yaml`.
  - **Per-motor limits in the node** (controller.cpp): each ankle motor stays within its measured
    range minus `ankle_margin`; the requested pose is projected per motor BEFORE the ramp, pitch
    and roll ramp together (straight line, stays inside the convex region), the motor clamp in
    computeCommands is the last net, and an ankle motor past its range + hard margin -> DAMP.
    Joint limits = reach of each axis alone: pitch −22.4..+25.0°, roll ±20°. The default pitch
    (12.5°) is no longer on the limit. 3 new tests (85 pass).
  - Found in testing: a `break` instead of `continue` would have skipped the right ankle's motor
    check whenever the left ankle (unmeasured) came first; and independent pitch/roll ramps bent
    the path into the motor clamp at full speed (overshoot 10° in the test plant). Both fixed.
  - Test environment note: the shell profile puts `~/jp_ws/install/.../lib` on LD_LIBRARY_PATH,
    so a scratch build's tests loaded the OLD core library (segfault after a header change).
    Claude now builds/tests in a clean env (`env -i` + only the scratch install).
  - `move.py make-config --ankle`: the bench levels power the ankle too (3/6/10 N·m per motor);
    move.py moves `ankle_pitch` / `ankle_roll` with the same per-motor limits (`ankle_limits()`).
  - `ankle_test.py sweep` (friction at the foot, edge laps, binding check) and `demo` (nods,
    rolls, circles, figure 8). Simulator: sign PASS, sweep and demo complete (30°/s on medium:
    tracking < 2.2°), 66 tool tests, smoke 3/3, supervisor 8/8. Not run on the leg yet.

### 2026-12-04 (Claude; JP on the ankle)
- **The Pi froze during the ankle session. Cause: `check_bus.py` probed the EMPTY can1.**
  - 16:02:12: can1 went bus-off 7 times in 1 s.
  - 16:02:13: the kernel's SPI thread crashed (`spi_set_cs`, trace in `journalctl -b -1 -k`). Both CAN chips share SPI0, so can0 died too: step 3 of check_bus got no answers.
  - Every CAN program after that hung inside the kernel: `ankle_explore.py` showed nothing and ignored Ctrl+C, and the reboot hung.
  - **Fixes:** `check_bus.py` now probes only the buses enabled in the config (`--bus can1` on purpose only). Its RESULT no longer says "every motor answers" when they went silent after the scan.
  - **Rule: never transmit on a port with nothing plugged in.** Suggestion: keep can1 down until the left leg is connected (`sudo ip link set can1 down`).
  - Note for S7: this is another Pi 5 mcp251xfd/SPI failure, triggered by bus-off storms.
- **New Pi charger works.** Since the reboot at 14:28, 0 under-voltage events, the `rpi_volt` alarm reads 0, and no CAN CRC errors.
- **`nova_supervisor`** (task R1, done). It DAMPs the robot when:
  - `/nova/health` is ERROR for more than 1 s;
  - `/nova/health` is silent for 2 s;
  - a configured heartbeat (`std_msgs/Header`, own timeout) stops or never arrives.

  It acts only while stiff, it can only call `damp`, and re-enabling while the problem lasts gets DAMPed again.
  - Logic tests: `tools/tests/test_supervisor.py` (8).
  - End to end: `scripts/sim_supervisor.sh`, 8 scenarios against the real controller in the simulator, ALL PASS. It is now part of `check_all.sh --sim` and CI.
  - Bug found by the sim test: an attribute named `clients` clashes with rclpy's `Node.clients` property.
  - Not run on the robot yet.
- **Task guides** in `docs/tasks/`: one file per task (T0, U1-U7, S0-S7, R2-R13), each with why, what to read first, steps, a test without hardware, done-when and pitfalls. `docs/TASKS.md` links them.
- JP is mapping the ankle with `tools/ankle_explore.py` (foot angles from a phone inclinometer).

### 2026-12-03 (JP on the bench, Claude)
- **Knee limit-brake test passed on the real leg** (`traj_20261203-085615`, `-085644`). The target was 40°, which is 39.5° beyond the +0.5° limit.

  | trajectory time | peak speed | furthest past the limit |
  |---|---|---|
  | 0.6 s | 135°/s | 0.27° |
  | 0.4 s | 178°/s | 0.47° |

  No brake warning and no fault. This closes A4: the brake follows the running cap and is proven on hardware.
- `nova_health` on the robot showed **under-voltage live** ("UNDER-VOLTAGE now"). JP has ordered proper Pi power cables.
- JP: the hardware e-stop cuts motor power **independently of the Pi**, and the Pi has its own supply. JP is building a physical zeroing tool, so zeros will no longer be eyeballed.
- `nova_health` fixes:
  - The first reading said "100 Hz", because it divided half a second of messages by one second.
  - The console now prints only when the verdict changes, or every 10 s.
  - An under-voltage WARN now clears 10 min after the last event.
- **New `tools/ankle_explore.py`** (read-only, motors limp): JP moves the foot by hand and it records both encoders. The report gives:
  - provisional zeros;
  - motor ranges;
  - pitch/roll coupling vs the config's signs;
  - the `ankle_linear` matrix fitted from poses with measured foot angles;
  - the foot workspace.

  It was tested with a synthetic ankle of known geometry (8 tests). Claude did NOT run it on the robot.
- Kernel log, read-only: **381 under-voltage events this boot** (111 by the night before). It also shows SPI `CRC read error ... retrying` on can0 (Dec 2, 23:33) and can1 (Dec 3, 01:00). The driver retried and recovered. This is a typical symptom of a sagging 5 V rail and should go away with the new cables. No new tefif/echo_skb lines since Dec 2, 17:48.
- `dmesg` needs root on this Pi: use `sudo dmesg | grep -iE "mcp251|echo_skb|tefif"` or `journalctl -k | grep ...`.

### 2026-12-02 night (Claude, JP asleep): manual, health monitor, research
- **`docs/MANUAL.md`**: the handbook. Part I explains every part (computers, leg, motors, loop,
  modes, every safety layer, configs, limits math, leadscrews, brake, CAN, health, sim,
  measurements). Part II has the setup from a blank Pi, a bench session, situation playbooks,
  bring-up, changing limits/gains/caps, the pre-policy checklist. Part III has the numbers,
  gains, ros2_control, the file map, the glossary, lessons.
  Items marked **[JP: fill in]**: motor supply voltage and fuse, e-stop wiring, termination.
- **README rewritten** as getting started + hardware setup. The old README is
  `docs/REFERENCE.md` (unchanged content, links fixed).
- **`nova_health`** (heartbeat): report-only monitor, one per Pi. Publishes `/nova/health` (2 Hz)
  and per-component `/diagnostics`. It watches:
  - each node's liveness and rate;
  - motors: lost, fault bits, temperature, feedback age;
  - real-time and wake-up lateness, bus errors;
  - sensors;
  - the Pi: CPU temperature, under-voltage (rpi_volt hwmon, not the deprecated `get_throttled`, which made the kernel WARN), disk, load, CAN watchdog `REBOOT NEEDED`.

  Tests are in `tools/tests/test_health.py`. Checked in the simulator: it found the live under-voltage and a dead node.
- **traj_test `--past-limit`** (knee only): the target goes beyond the limit on purpose. In the simulator it was 0.14° past at 0.6 s and 0.29° past at 0.4 s. **Claude did NOT run it on the robot**: nobody was at the e-stop. JP runs it (above).
- **Findings on this Pi (read-only):**
  - 111 under-voltage events since Dec 1 14:41, still recurring.
  - The kernel log has the Pi 5 `mcp251xfd` regression (raspberrypi/linux#6644): `echo_skb 0 is occupied` in `mcp251xfd_handle_tefif` at 17:48:51, and a bus-off at 22:51:31.
  - The kernel is 6.8.0-1068-raspi, PREEMPT_DYNAMIC (not RT). No `isolcpus`, governor `ondemand`.
  - eth0 has hardware PTP timestamps.
- **Research** (`docs/research/reports/Humanoid control stack reliability.md`, notes in `research_notes/`):
  - the low-level safety other teams use;
  - sim-to-real for QDD actuators (gains must match training);
  - ros2_control vs custom (keep the custom node for the legs);
  - real-time Pi 5: the Ubuntu `realtime-kernel --variant=raspi` cut the worst wake-up from 1.8 ms to 0.22 ms in a 2026 study;
  - time sync, IMU, contact.

  The new tasks are R1-R13, S0 and S7 in `docs/TASKS.md`.
- **PD gains:** they are still the sim's. The policy must be trained with the gains that run on the robot, so pick them once before the final training (TASKS S0, MANUAL §22). Hip pitch is about 4x more damped than the usual rule.

### 2026-12-02 (Claude; JP on the bench)
- JP's bench run, 2026-12-02 evening:
  - **CAN watchdog on real hardware (motor power off):** "no ACK" was diagnosed correctly. It reset once after 10 s and the status line came back. When power came on: "sending again".
  - **Motors that just powered on** report raw 0 in their first frame (hip yaw "outside range", leadscrew "jumped 5.9 rad"). The node re-resolved both correctly; the leadscrews read 0.01 mm afterwards.
  - **Leadscrews at weak 1.2 N m:** OK, no jam. They peak at about 0.9 N m when retracting to 0.
  - **characterize, run 1 for the hips** (`char_20261202-2221..2226`):
    - Friction (moving / breakaway, N m): hip pitch 0.90 / 1.52, roll 0.44 / 0.95, yaw 0.26 / 0.39, knee 0.78 / 1.39.
    - Gravity: hip pitch 13.9, roll 16.3, knee 5.0 N m.
    - Viscous b = 0 everywhere. All joints show stiction (1.5 to 2.2x).
    - J: knee 0.166 is trustworthy (spread 12 %; it was 0.211 the time before). The hip J values are NOT (spread 68 to 104 %). They need more excitation.
  - **characterize prismatic** stopped with "no action for 150 ms": it held only the leadscrews, and only revolute targets refresh the watchdog. Fixed in `nova_link.Link.start`, which now always holds every powered revolute joint. Checked in the simulator.
  - **traj_test on the policy level:**
    - hip yaw ±40° in 0.6 s, linear: lag 85 ms, no overshoot, 13 % of the cap.
    - knee −5 → −80° in 0.8 s: lag 135 / 95 ms, 4.3° sag at −80°, 15 % of the cap.
    - Both PASS.
  - **Leadscrews (char_20261202-224048):** drag is 0.67 to 0.84 N m on the upper and about 0.5 on the lower. Rule of thumb: a cap below about 1.37 N m stalls the upper one at speed. Weak (1.2 N m at 5 mm/s) is OK, medium (1.5) is OK.
  - **Second characterize run:** hip pitch J 0.512 (spread 16 %, now trustworthy). Knee J 0.157 vs 0.166 before. The roll and yaw J values still scatter. Moving friction repeats within 5 %; breakaway varies ±30 %.
  - **DONE (JP said yes): the limit brake now follows the running cap.**
    - The joint config has `inertia` / `gravity` (the LARGEST measured inertia).
    - Ceilings: hip pitch 70, roll 30, yaw and knee 60.
    - What the brake plans with, in rad/s²:

      | level | hip pitch | roll | yaw | knee |
      |---|---|---|---|---|
      | weak | 5 | 5 | 39 | 6.6 |
      | strong / policy | 17.8 | 5 | 60 | 60 |

      Hip roll: a 20 N m cap is barely more than its 16.5 N m of gravity, so it brakes very early on the bench.
    - Unit tests: J-aware decel at the strong cap with gravity pulling toward the limit gives no hard-stop hit; without the brake it hits.
    - Lesson: a config inertia 10x too small makes the brake start too late (it overran in a test), so always use the largest measured inertia.
  - **Limit tests on the real leg, policy level, after the change** (`traj_20261202-2306..2307`):
    - The startup log printed the planned decel for every joint as expected.
    - hip yaw 0 → 87° in 0.6 s, linear: furthest point 86.91° at a peak of 2.85 rad/s. That is 3.1° from the limit and about 9° from the hard stop. No overshoot, no brake warning, no fault.
    - knee −10 → −97° in 0.8 s: furthest −92.7° (sag). PASS.
    - Not tested yet: a target AT or beyond the limit at speed. traj_test keeps its endpoints 2° inside.
  - **brake_decel caveat (the reason for the change above):** the configured decel is NOT scaled to the running torque cap. Hip pitch at the strong cap of 40 N m can only decelerate at about (40 − 14) / 0.49 ≈ 53 rad/s², and half of that, for margin, is about 26: below the default of 30. Proposed fix (core, needs JP): use min(decel, 0.5 · (cap − gravity) / J) with the running cap.
- JP approved leadscrew torque weak 1.2 / medium 1.5 N m (move.py LEVELS). Docs: 2 Pis, 2 nodes,
  4 CAN buses. Task H1 (README hardware setup like robstride-motor-control).
- JP's launch printed "CAN TX stuck - driver crashed?". can0 was fine afterwards (ERROR-ACTIVE,
  counters 0; 1 bus-off since boot). The likely cause was no ACK (motors not powered at launch). The hint was
  wrong because the error-passive frame came before the socket opened.
- Built the CAN watchdog: kernel state via netlink (`readKernelCanState`, checked against `ip`
  on the real can0/can1, read-only), `classifyStuck`, `Controller::watchBuses` (cause-specific
  messages, reset requests with limits), root service `nova-can-watchdog` + tests (7 C++,
  7 Python with a fake `ip`). Sim smoke passes. NOT installed yet: JP runs the sudo install.
  Not yet seen on a real hung driver (cannot be provoked safely); the no-ACK path can be checked by
  starting the node with motor power off.

### 2026-12-01 night (Claude, JP away ~3 h): handoff-ready
- traj_test on the real leg (policy level), all PASS: knee -20->-50 in 1.5 s lag 215/45 ms (down/up),
  -5->-60 in 1 s lag 145/90 ms, final error up to 3.5 deg (sag); hip pitch -5->40 lag 295/145,
  -5->80 in 1 s lag 280/165 ms, final 11 deg at 80 deg (gravity sag: G ~ 15 N m at the hip), torque
  <= 40 % of the 40 N m cap: tracking is limited by the SIM GAINS, not torque. Hip yaw -30->30 in
  0.8 s: lag ~88 ms, no overshoot. Lag is larger lifting against gravity than coming back down
  (asymmetry = gravity + stiction). Simulator knee: lag 140 ms vs real 145 ms - the sim plant is
  roughly right.
- **One library, any limb**: node topics relative to its namespace (lower body stays /nova/...;
  /joint_states -> /nova/joint_states), diagnostics name <ns>/controller + body_part, robot.name in
  configs, launch arg namespace. Tools follow NOVA_NS / NOVA_CONFIG / NOVA_STATE; bench levels give
  unknown joints a fraction of their cap (arms work); make-config --side. Example
  `config/upper_body.example.yaml` (2 arms, 4 arm leadscrews, ids 17-28 so it can never drive a leg
  motor - test Limbs.ArmIdsNeverOverlapTheLegIds). Real node checked in domain 77 with a fake CAN
  name: /nova/upper/... topics + services, full-strength lock refuses enable.
- **`nova_sim` package** (replaces learning/sim/sim.cpp): real controller + fake motors exported as
  library nova_motor_core_sim; plant table + generic values for any limb; hard stops at the measured
  ranges; observations stamped; any namespace.
- Tests: 72 C++ (+ Limbs.*, SimPlant.*), 15 Python tool tests (tools/tests: configs, profiles,
  identification on synthetic joints with known values incl. stiction, traj analysis),
  `scripts/sim_smoke.sh` (3 end-to-end scenarios), `scripts/check_all.sh [--sim]`,
  `.github/workflows/ci.yml` (NOT run yet: runs on the first push).
- characterize: friction sign smoothing 0.05 -> 0.005 rad/s (it under-counted friction at the
  slowest sweep; caught by the new synthetic test).
- Docs for the team: CONTRIBUTING.md, docs/ARCHITECTURE.md (incl. 8 invariants), docs/TASKS.md
  (streams U / S / J with done-when), README + lessons 6/7 updated.
- Insights: the action watchdog is refreshed ONLY by revolute targets (a policy must send every
  joint every step - documented). Background jobs of a non-interactive shell ignore SIGINT, and
  killing `ros2 launch` may leave its node running: scripts start the node executable directly.
- JP's real node (pid 7995, started ~22:05, domain 0) was still running at the end - not touched.

### 2026-12-01 evening (leg back, JP on the bench)
- move.py on strong: all good, leadscrews grow 0 -> 20 -> 0 mm fine (strong 2 N m), yaw +-90 OK.
- bench_check strong: 20/20 PASS (report state/readings/bench_20261201-214140). Final errors up to
  ~3 deg on hip pitch/roll/knee = gravity sag with the sim gains (expected). Hip yaw overshoot only
  0.57 deg (sim predicted ~1.4): the real yaw is better damped. Leadscrews peak 0.9-1.3 N m moving
  10 mm -> weak (0.4) and medium (1.0) are too low for them; proposal weak 1.2 / medium 1.5.
- characterize knee (char_20261201-214459): first fit was garbage (R^2 0.42, b < 0). Cause 1:
  **the real knee has stiction** - breakaway ~1.3 N m, only ~0.7 N m once moving (stick-slip at
  0.05 rad/s, speed jumping to 0.36). Cause 2: acceleration from noisy velocity biased J to ~0.
  Fixes in characterize.py: stiction (Stribeck) model used only when the data needs it, zero-phase
  filtering of q/v/a/tau, J from the shakes (median), spread reported; `--reanalyse DIR` re-fits
  saved CSVs. Re-validated on the simulator (true values recovered: Fs +-4 %, J +-11 %, gravity
  exact; b is the weakest number, +-50 %). Knee now: J ~0.21 (shakes 0.16-0.21), friction moving
  0.69 / breakaway 1.30, gravity 4.7 N m, R^2 0.74.
- Insight: IsaacLab's friction (Fs*tanh(v/a) + b*v) cannot represent stiction. Tell the policy
  side; maybe randomize friction_static between the moving and the breakaway value.
- Limit brake warned during `all 0` (knee creeping onto its limit at 0.11 rad/s): harmless, but
  noise that would also abort the tools -> warning now only above 0.5 rad/s.
- Better J identification later: a pure-torque test (MIT kp = kd = 0 + torque feed-forward pulses)
  would measure J directly; needs controller support (not there). Added to C-list thinking.

### Team / architecture thoughts (JP, 2026-12-01)
- Team: JP (only one with RL), Skye (sophomore), Abby + Paige (seniors). Seniors should NOT work
  on lower-body-specific things: the same libraries will run the UPPER body on its own Pi.
  -> the core must become limb-agnostic (it mostly is: config-driven) + namespaced instances.
- Lower-body policy needs the arm joint positions (they move the centre of mass): share upper-body
  state Pi -> Pi over wired Ethernet with timestamps; ~1-2 ms is fine vs a 20 ms policy step IF
  the policy is trained with that delay (randomized) and the link has a watchdog.

### 2026-12-01 later (Claude)
- JP: hip yaw = +-90 deg. Range set to [81.43, 273.43] (zero 177.43 +- 96); verified with
  `joint_limits()`: -90.00 .. +90.00. 67 tests pass. README limits updated.
- Skye has the leg: hardware commands parked in "Waiting for the leg". Continuing the course
  with JP (lesson part 2: safety layer) in the simulator only.


### 2026-12-01 (Claude, JP away)
Context: JP asked for friction/damping measurement tools, a notebook, and a library that does
what the policy needs safely ("0 -> 1.5 rad in 1 s, correct acceleration, no crash into the
hard stop"). Ideas came from Berkeley Humanoid's training repo (identified actuator model with
friction + armature, default-pose randomization for calibration error, observation noise).

Done (all tested in unit tests / simulator only, NOT on the leg):
- **Limit brake** in the controller (`limitBrake()` in `controller.cpp`, config
  `safety.limit_brake_decel: 30`, per joint `brake_decel`). Moving toward a limit, the target
  stops short by the braking distance v^2/(2 decel); faster than the braking curve allows, the
  MOTOR brakes (MIT velocity target = allowed speed, kd raised to cap/(1 rad/s), max 40).
  First tried a Pi-side "virtual wall": it rang on a light joint (5 ms update), so the braking
  moved into the motor's own loop. Model check: overrun past the limit 0.9 rad -> <= 0.06 rad
  (hard stop is 0.105 past the limit), no ringing, light (0.02) and heavy (0.6 kg m^2) joints.
  Tests: `LimitBrake.*` (4 new). In passthrough the policy's q* is otherwise untouched.
- **`tools/characterize.py`**: per joint still / sweeps / shakes -> friction (from up-vs-down
  sweeps, gravity cancels), then inertia + gravity by least squares; leadscrews: drag vs speed,
  breakaway, minimum torque cap. Simulator check vs the true plant: Fs 1.04/0.80/0.51/1.21
  (true 1.0/0.8/0.5/1.2), gravity 8.1/3.0 (8/3), J ~10 % high, b within ~30 %.
  A single joint fit of friction+damping+inertia together was wrong (Fs +25 %, b negative):
  two-stage fit fixed it.
- **`tools/traj_test.py`**: smooth (min-jerk) or linear trajectory A -> B in T s at 50 Hz, like
  a policy; reports lag, error, overshoot, peak speed/accel, torque, events. Verdict is about
  safety; lag (~kd/kp) and gravity sag are reported, since the sim has them too.
  Sim: hip pitch 0 -> 81.5 deg in 1 s: lag ~250 ms (kd/kp = 240 ms), 22 % torque, no
  overshoot, sag 6.7 deg at 81.5 deg (8 N m gravity / kp 75).
- **`policy` bench level** in `move.py make-config`: final-node behaviour (passthrough + soft
  stop + limit brake) at the strong torque caps. move.py / bench_check.py refuse it (steps).
- `tools/nova_link.py`: shared ROS plumbing for the scripted tools.
- Simulator: fake motors now have Coulomb/viscous friction and gravity; `learning/sim` prints a
  "true plant" table at start so characterize can be checked against it.
- Regenerated `state/move_*.yaml` (needed after the config change; with `--leadscrews`, as JP's
  last run).
- `CLAUDE.md` + this notebook.

Seen / decided:
- 2026-12-01 bench: weak level (0.4 Nm) could not turn the leadscrews (jammed at soft start,
  `grow` did nothing). Strong (2 Nm) works. -> item A4.
- JP changed hip yaw's measured range to [84, 276] (~+-90 deg). His edit.
- Open thought: the limit brake's default 30 rad/s^2 is conservative (a fast policy move near a
  limit will be braked earlier than needed). Replace with measured values (A3/A4) before
  policy runs.

### 2026-11-24 and before
See git history and README "Status and plan": leadscrews (direction, multi-turn state, trim,
3-turn test), soft start from anywhere, CAN TX-stuck watchdog, IsaacLab spec (gains, caps,
passthrough targets), hardware limits win over config, full-strength lock, bench_check,
learning course.
