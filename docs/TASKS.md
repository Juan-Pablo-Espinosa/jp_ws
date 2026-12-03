# Tasks (2026-12-01): ready to become GitHub issues

Split so people can work **in parallel without blocking each other**: each stream lives mostly in
its own files / package / limb. JP decides the final assignment; suggestions below follow the
plan: JP = RL + lower body; Abby + Paige (seniors) = upper body on its own Pi (the library is
shared, the limb is theirs); Skye = sensors + reliability (useful to both halves, self-contained).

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
  `docs/BENCH_TESTS.md`, README "Changing a joint range"). *Done when* `measured_ranges_deg` and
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
- **S5 ●● systemd watchdog** (`sd_notify`) for `nova_control`: a hung node gets restarted (the
  motors went limp after 200 ms already). *Done when* killing the control thread in the
  simulator leads to a restart and a log line.
- **S6 ● Health report**: a script that compares all `state/readings/*/report.txt` over time
  (friction up = wear; torque up = binding). *Done when* it prints a table per joint.

## J. JP (RL + lower body)
- **J1 ● Finish the leg baseline**: `characterize.py` all joints twice + leadscrews; set
  `brake_decel` per joint and the leadscrew torque of the weak/medium levels (NOTEBOOK A4).
- **J2 ●●● Policy runtime on the Pi**: ONNX runtime, observation builder that matches the sim
  exactly (unit-tested against recorded sim observations), policy thread on its own core,
  benchmark with a dummy model of the right size.
- **J3 ●●● Ankle** 🔴: linkage ratios from CAD, torque-mode PD in joint space, limit brake for
  the ankle joints (today: revolute only), enable motors 15/16.
- **J4 ●● Left leg bring-up** (same as the right leg; leadscrew directions unverified).
- **J5 ●●● Training side**: actuator model with the measured friction (incl. the knee's
  stiction), noise, latency randomization, arm state as an input of the leg policy.

## H. Handoff polish (before inviting contributors)
- **H1 ●● README "ready-to-go setup"** like `Juan-Pablo-Espinosa/robstride-motor-control`: the
  hardware (2 Pis, 2 PiCAN FD Duo, 4 CAN buses, wiring + termination, power, e-stop), photos /
  diagram, step-by-step from a blank Pi to `move.py`, then the library overview. *Done when* a new
  person sets up a Pi from it alone.

## Later (anyone, after the above)
- ros2_control front-end tested on the robot (needed when the arms use MoveIt).
- Fault-injection soak test in the simulator (motor dropouts, bus errors, policy stops) for hours.
- Fall detection; leadscrew limit switches when the hardware exists.
