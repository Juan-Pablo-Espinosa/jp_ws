# Tasks (updated 2026-12-04): ready to become GitHub issues

Split so people can work **in parallel without blocking each other**: each stream lives mostly in
its own files / package / limb. JP decides the final assignment; suggestions below follow the
plan: JP = RL + lower body; Abby + Paige (seniors) = upper body on its own Pi (the library is
shared, the limb is theirs); Skye = sensors + reliability (useful to both halves, self-contained).

**Every task has a step-by-step guide in [`docs/tasks/`](tasks/README.md)**: give people that link.
Every task: branch -> tests -> `scripts/check_all.sh --sim` -> pull request (`CONTRIBUTING.md`).
Difficulty: ● small · ●● medium · ●●● large. Area colours as in CONTRIBUTING (🔴 safety core needs JP).

---

## 0. Everyone, first week (onboarding, no hardware)
- **T0.1 ● Course.** `learning/README.md`: lessons 1-8, exercises 1-9, quiz. *Done when* every
  exercise prints ALL CHECKS PASSED on your machine and you can explain the 8 invariants of
  `docs/ARCHITECTURE.md`.
- **T0.2 ● Run the stack in the simulator** (CONTRIBUTING "Set up"), move joints with `move.py`,
  run `bench_check.py`, break something on purpose (stop move.py -> DAMP) and find why in the
  events. *Done when* you can do it without notes.
- **T0.3 ● Review one past change** (e.g. the limit brake commit) and write 3 questions.

## U. Upper body (suggested: Abby + Paige) 🟢/🟡 config + tools, no core changes expected
- **U1 ● Arm inventory.** Every arm motor: model, CAN id (**17+**, never 1-16), bus, mount
  direction. Copy `src/nova_control/config/upper_body.example.yaml` to `upper_body.yaml` and fill
  it in. *Done when* it loads (`Limbs.*` tests pattern) and a unit test like
  `Limbs.UpperBodyExampleConfigLoads` checks the real file.
- **U2 ●● Upper-body Pi.** OS, ROS 2 Jazzy, PiCAN (`dtoverlay` as on the leg Pi, see
  `/boot/firmware/config.txt` there), `nova-can.service`, clone + `scripts/check_all.sh --sim`
  passes ON that Pi. *Done when* `read_leg.py --once` (with `NOVA_CONFIG=` the arm config) lists
  every arm motor online. (`read_leg.py` picks motors by bus name, so it works for arms.)
- **U3 ●● Directions, ranges, zeros** for every arm joint (same procedure as the leg:
  `docs/BENCH_TESTS.md`, MANUAL §18). *Done when* `measured_ranges_deg` and
  the calibration file are filled and `bench_check.py` passes at weak with
  `NOVA_NS=/nova/upper NOVA_CONFIG=... NOVA_STATE=~/jp_ws/state/upper`.
- **U4 ●● Arm leadscrews**: zero, direction, power-cycle test, 3-turn power-off test, travel
  limit (measure, then leave margin). Same as the leg (NOTEBOOK 2026-11-23). *Done when* the
  3-turn test passes and the travel is written in the config with who/when.
- **U5 ●● Arm bench baseline**: `bench_check` weak/medium/strong, `characterize.py` twice,
  `traj_test.py` on the policy level. *Done when* the reports are in the PR and the numbers
  (friction, inertia) are in `docs/NOTEBOOK.md`.
- **U6 ●●● Body link (arm state -> leg Pi).** Define what the leg policy needs (arm joint
  positions + targets + stamp), measure the delay Pi -> Pi on wired Ethernet with time sync
  (chrony), a link watchdog spec (no data for X ms -> what happens). *Done when* a doc + a small
  tool show the measured delay and jitter over 10 minutes. (Coordinate with JP: it feeds the
  leg policy's observation.)
- **U7 ● `check_bus.py` for any limb**: today it hard-codes leg ids 1-16. Read the ids from
  `NOVA_CONFIG` instead. *Done when* it reports the arm ids correctly (simulate with a config
  and a missing CAN interface: it must fail cleanly).

## S. Sensors + reliability (suggested: Skye) 🟢 new package / 🟡 node
- **S0 ●● Gains settled together with training** (Skye's PD work belongs here). The policy only
  works with the gains it was trained with (MANUAL §22). Propose one kp/kd per joint from the
  measured inertia (MANUAL §21) with the rule kp = J·ω², kd = 2ζ·J·ω (ω ≈ 10 Hz, ζ ≈ 2), check
  each in the simulator and with `traj_test.py` on the policy level (lag, overshoot, sag), and
  hand the table to JP **before the final training**. Hip pitch today is ~4× more damped than
  the rule (kd/kp 0.24). *Done when* a table with traj_test evidence per joint is in NOTEBOOK
  and JP has trained with it. Never change `nova_robot.yaml` gains without a retrain.
- **S1 ●●● `nova_sensors` package: BNO085 over SPI1 + ICM-20948 over I2C1** on the lower-body
  Pi (pins: NOTEBOOK "Pi 5 GPIO budget"; enabling SPI1 needs `dtoverlay=spi1-1cs`, JP does
  it). Publish `/nova/observations` with `source: sensors` (`imu`, `imu_valid`) at >= 200 Hz with
  the MEASUREMENT time stamp. BNO085: game rotation vector (no magnetometer). *Done when* it runs
  for 1 hour without a gap > 10 ms, and a test with recorded data checks the message.
- **S2 ●● Two-IMU cross-check**: average the gyros, compare gravity directions, `imu_valid =
  false` when they disagree beyond a threshold (unit-tested). Plus a tool that records 60 s still
  and reports each IMU's noise (for the policy's training noise). *Done when* both exist and the
  noise report is in NOTEBOOK.
- **S3 ●● Foot contacts** -> `contacts` (switches on spare GPIOs, or an ADS1115 for analog
  sensors). *Done when* pressing each foot sensor shows in `novactl status`-style output.
- **S4 ●● Session logging to the SSD**: every session's events + a 200 Hz ring to the USB SSD,
  in a separate thread that **drops data rather than ever blocking the control loop**, with
  rotation. *Done when* a 30 min simulator run logs everything and unplugging the SSD changes
  nothing for the controller (test that in the simulator).
- **S7 ●● Kernel CAN driver regression.** This Pi logged the Pi 5 `mcp251xfd` bug
  (raspberrypi/linux#6644: `echo_skb ... occupied` in `mcp251xfd_handle_tefif`). Watch for a kernel
  that fixes it (Ubuntu raspi updates; pin a known-good one), and
  measure bus load at 200 Hz with both legs (the bug shows near 40 %; the research estimates ~35 %
  per channel for us). Mitigations to try: spread the transmits across the 5 ms period, a lower
  SPI clock, a USB-CAN adapter as plan B. The RT kernel does NOT fix it (seen on RT too). *Done when* a 1-hour
  bench soak (JP present) logs zero tefif/echo_skb lines.
- **S5 ●● systemd watchdog** (`sd_notify`) for `nova_control`: a hung node gets restarted (the
  motors went limp after 200 ms already). *Done when* killing the control thread in the
  simulator leads to a restart and a log line.
- **S6 ● Wear report**: a script that compares all `state/readings/*/report.txt` over time
  (friction up = wear; torque up = binding). *Done when* it prints a table per joint.

## J. JP (RL + lower body)
- **J1 ✓ Leg baseline** (done 2026-12-02): characterize twice, inertia/gravity/brake per joint,
  leadscrew torques. Left: the knee `--past-limit` brake test on the robot (MANUAL §10).
- **J2 ●●● Policy runtime on the Pi**: ONNX runtime, observation builder that matches the sim
  exactly (unit-tested against recorded sim observations), policy thread on its own core,
  benchmark with a dummy model of the right size.
- **J3 ●●● Ankle** 🔴, in steps:
  (a) `tools/ankle_explore.py` by hand: provisional zeros, motor ranges, coupling signs (ready
  2026-12-03); (b) foot angle per motor angle: mark 6-10 poses with measured foot angles → fitted
  `ankle_linear`. If the fit error is > 2°, use `model: linkage` with CAD numbers; (c) widen the
  ankle limits from the measured workspace; (d) torque-mode PD in joint space + limit brake for
  the ankle; (e) enable 15/16, weak first.
- **J4 ●● Left leg bring-up** (same as the right leg; leadscrew directions unverified).
- **J5 ●●● Training side**: actuator model with the measured friction (incl. the knee's
  stiction), noise, latency randomization, arm state as an input of the leg policy.

## R. Reliability (from the 2026-12-02 research, `docs/research/reports/`) - anyone
Small, separate pieces on top of the core. 🟢 = new script/package, 🔴 = core, JP reviews.
- **R1 ✓ Supervisor** (done 2026-12-04): `nova_supervisor` DAMPs on health ERROR / silence and on
  lost heartbeats; it can only call `damp`. Tested in the simulator (`scripts/sim_supervisor.sh`).
- **R2 ●● Fall detection** ✅ 2026-12-06 (simulator only; robot check needs S1) 🔴: in the 200 Hz loop, base tilt > 60° (or gravity's upright component
  < 0.7) for N ticks -> latched DAMP (needs S1's IMU). *Done when* unit-tested with a fake IMU and
  shown in the simulator.
- **R3 ●● Software e-stop as "OK to run"** 🔴: today `/nova/estop` is a latch you publish to;
  make the operator station send a periodic OK and DAMP when it stops (wireless e-stop pattern).
- **R4 ● Hardware e-stop documentation**: the e-stop already cuts motor power independently of the
  Pi (JP, 2026-12-03). Left: a wiring diagram in MANUAL §15, a second button / wireless option
  for walking tests, and the stop ladder (software DAMP first, power cut as the last resort).
- **R5 ●● Real-time kernel trial**: `sudo pro enable realtime-kernel --variant=raspi` (Ubuntu Pro,
  free personal), `isolcpus=2,3`, governor `performance`, IRQ affinity, then `cyclictest` and the
  node's own wake-up lateness, before/after. *Done when* the numbers are in NOTEBOOK.
- **R6 ● canTimeout read-back** 🔴: read parameter 0x7028 back after enable like the torque cap.
- **R7 ●● Decode motor fault bits** 🔴: names (over-temp, over-current, under-voltage, encoder…)
  in events, `novactl status` and `nova_health` instead of hex flags.
- **R8 ●● Thermal derating** 🔴: lower the torque cap smoothly between the warn and fault
  temperatures instead of a single cut-off.
- **R9 ● Bus voltage**: read the motors' supply voltage (if the protocol gives it) into
  `nova_health`; warn on sag.
- **R10 ● Stale-action check** 🔴: a sequence number or `header.stamp` age check on
  `/nova/actions` (reject old or repeated actions, not only absent ones).
- **R11 ●● ONNX runtime benchmark on the Pi 5**: install onnxruntime (pip in a venv), time an
  MLP of the policy's size, 10 000 runs, report p50/p99/max with the control thread running.
- **R12 ●● Time sync between the Pis**: chrony with hardware timestamps (`eth0` supports PTP),
  lower-body Pi as master; feeds U6.
- **R13 ●● ros2_control on the arms** (with MoveIt): run `nova_ros2_control` on the upper-body
  Pi in the simulator first, then on the arm at weak.

## H. Handoff polish (before inviting contributors)
- **H1 ● README hardware setup**: written 2026-12-02 (README §2, MANUAL §15). Left: photos /
  wiring diagram and the **[JP: fill in]** items (motor supply, e-stop wiring, termination).
- **H2 ● Repo name**: the code is already called NOVA control; the GitHub repo is still `jp_ws`.
  Suggestion: rename the GitHub repo to `nova-control` when the team joins (GitHub redirects
  the old URL; the folder `~/jp_ws` can stay, nothing in the code depends on it). JP decides.

## Later (anyone, after the above)
- ros2_control front-end tested on the robot (needed when the arms use MoveIt).
- Fault-injection soak test in the simulator (motor dropouts, bus errors, policy stops) for hours.
- Leadscrew limit switches when the hardware exists.
