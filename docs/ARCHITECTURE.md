# NOVA control architecture

How the pieces fit, what must never change, and where new work plugs in. Read this before your
first pull request. Details of every number: `docs/REFERENCE.md` and `docs/MANUAL.md`; history and open items: `docs/NOTEBOOK.md`.

## 1. The robot, computer by computer

```
                 Jetson  (VLA, LLM, vision - heavy, NOT real-time)
                    │  high-level commands only (walk velocity, mode, arm goals)
          ┌─────────┴──────────────────────────┐
          ▼                                    ▼
  Lower-body Pi 5                        Upper-body Pi 5
  ─────────────────────────────          ─────────────────────────────
  nova_control   ns /nova                nova_control   ns /nova/upper
  (legs, 200 Hz, safety owner)           (arms, 200 Hz, safety owner)
  IMU x2 + foot contacts (planned)       arm policy (planned)
  leg policy .onnx (planned)  ◀──────────  arm joint state + targets, timestamped,
  PiCAN FD Duo: can0 right, can1 left     over wired Ethernet (planned, ~1-2 ms)
                                         its OWN PiCAN FD Duo: can0 right arm, can1 left arm
          │ CAN FD (RobStride MIT mode)          │
        16 leg motors (ids 1-16)              arm motors (ids 17+)
```

**2 Pis, 2 nodes, 4 CAN buses.** Each Pi names its own buses can0/can1; they are physically
different wires. The arm ids still start at 17 so a config loaded on the wrong Pi can never
command a leg motor (and logs / tools never mix them up).

* **One library, many limbs.** The same packages run on both Pis. What a Pi drives is ONLY its
  config file (`nova_robot.yaml` = lower body; `upper_body.example.yaml` shows the arms) plus its
  ROS namespace. No limb-specific code in the core.
* **Each Pi owns its motors and their safety.** Nothing else ever sends CAN frames to them.
* **Real-time stays on the Pis.** Sensors, policy and motors in one place: low, steady latency,
  and walking does not depend on the Jetson's load.

## 2. Inside one instance

```
 tools / policy / Jetson                       nova_control node                       motors
 ───────────────────────          ─────────────────────────────────────────          ──────
 <ns>/actions  (Actions) ───────▶ executor thread ──▶ inbox ─┐
 <ns>/control/<service>  ───────▶ (enable, arm, damp, ...)   │
                                                              ▼
                                   control thread, 200 Hz, SCHED_FIFO:
                                   nova::Controller (nova_motor_core, NO ROS)
                                     read CAN -> decode -> safety checks -> mode logic
                                     -> targets (soft stop, limit brake, ramps, leadscrew loop)
                                     -> MIT frames ──────────────────────────────────▶ CAN
 <ns>/observations (Observation) ◀── publish thread (every tick), /diagnostics 1 Hz,
                                     black box on faults, leadscrew state to disk
```

| package | what | ROS? |
|---|---|---|
| `nova_motor_core` | protocol, CAN, config loader + validation, the controller (ALL logic), black box, fake motors for tests | no |
| `nova_control` | the node: threads, topics, services, files; configs; `novactl` | yes |
| `nova_sim` | simulator: the real controller + simulated motors (inertia, friction, gravity, hard stops) | yes |
| `nova_ros2_control` | optional ros2_control front-end over the same core | yes |
| `nova_msgs` | Observation, Actions, JointNames | yes |
| `tools/` | bench tools (Python): move, bench_check, characterize, traj_test, read_leg, ... | yes |

Why the core has no ROS: it is unit-tested against simulated motors in milliseconds (72 tests),
and every front-end (node, ros2_control, simulator) runs the exact same safety code.

## 3. Interfaces (stable: change only with JP's review)

Topics and services are relative to the instance namespace `<ns>` (`/nova` lower body,
`/nova/upper` upper body). Tools pick the instance with environment variables:

| variable | meaning | default |
|---|---|---|
| `NOVA_NS` | the node's namespace | `/nova` |
| `NOVA_CONFIG` | that instance's full config | lower body `nova_robot.yaml` |
| `NOVA_STATE` | bench configs, readings | `~/jp_ws/state` |

| name | type | notes |
|---|---|---|
| `<ns>/actions` | `nova_msgs/Actions` | best effort; joint targets: rad (revolute), mm (leadscrews). **Send every joint every step**: only revolute targets refresh the 100 ms action watchdog |
| `<ns>/observations` | `nova_msgs/Observation` | every tick; `source: motors`; joints in `observation_order` |
| `<ns>/control/{enable,arm,disarm,damp,disable,estop,clear_estop,clear_faults,blackbox}` | `std_srvs/Trigger` | operator commands |
| `<ns>/control/{calibrate_zero,prismatic_set_zero}` | `nova_msgs/JointNames` | calibration |
| `<ns>/estop` | `std_msgs/Bool` | software e-stop latch |
| `/diagnostics` | status `<ns>/controller` | carries `config_hash` (tools use it to know which config runs), `body_part`, loop timing, latency |
| `/nova/health` | `diagnostic_msgs/DiagnosticStatus` | from `nova_health` (one per Pi), 2 Hz: OK / WARN / ERROR for the whole robot. **Anything that starts motion must refuse when it is ERROR or missing.** Report-only: the monitor never commands the motors |

## 4. Invariants (never break these; each has a test or a tool guard)

1. **One program per CAN bus.** Two programs commanding the same motors is undefined and
   dangerous. The node reports "another program on the bus".
2. **Every motor's torque cap is written INTO the motor** at enable and read back.
3. **DAMP is left only by an operator.** Faults never clear themselves into motion.
4. **Limits come from the measured hardware** (`measured_ranges_deg` minus 6 deg), never from
   the sim. Leadscrew travel 0-85 mm on the legs: **never raise 85**.
5. **Full strength needs `allow_full_strength:=true`.** Bench configs are torque-limited copies.
6. **Watchdogs at every layer:** action 100 ms -> DAMP; motor CAN timeout 200 ms -> motor limp;
   lost feedback 50 ms -> fault; CAN TX stuck -> cause from the kernel + reset by the root
   `nova-can-watchdog` (never motion by itself).
7. **Arm CAN ids never overlap leg ids** (test `Limbs.ArmIdsNeverOverlapTheLegIds`).
8. **Bench tools refuse configs that would make them unsafe** (full strength, stale configs,
   step targets on the passthrough `policy` level).

## 5. Where new work plugs in

| you want to... | do this |
|---|---|
| bring up a new limb | copy `upper_body.example.yaml`, fill it in step by step (`docs/BENCH_TESTS.md`), run it with its own namespace. No code change. |
| add a sensor (IMU, foot contacts) | a new package publishing `<ns>/observations` with `source: sensors` (the fields `imu`, `contacts` exist). Never touches the controller. |
| run a policy | subscribe `<ns>/observations`, publish `<ns>/actions` at 50 Hz (every joint). Later: in-process thread on its own core. |
| add a bench tool | use `tools/nova_link.py` (connection, config guards, recording, safe shutdown); add pure-function tests in `tools/tests/`. |
| watch something new (health) | a pure check function in `src/nova_control/scripts/nova_health` + a test in `tools/tests/test_health.py`. It reports; only the controller or `nova_supervisor` (which can only DAMP) acts. |
| stop the robot when a partner dies | publish a `std_msgs/Header` heartbeat and add `'/topic:timeout'` to the supervisor's `heartbeats`. |
| add a safety rule | `Controller::safetyChecks()` in `controller.cpp` + a unit test in `test_controller.cpp` + JP review. |
| change behaviour of the controller | test first (`test/test_controller.cpp`, simulated motors), then `scripts/check_all.sh --sim`, then the bench (weak first). |

## 6. Planned (see `docs/TASKS.md`)

* Leg policy as `.onnx` on the lower-body Pi; arm policy on the upper-body Pi. The leg policy
  observes the arm state (positions + targets) over the Pi-to-Pi link; trained with randomized
  delay; link watchdog -> safe stand.
* IMUs (BNO085 on SPI1 + ICM-20948 on I2C1) and foot contacts straight into the lower-body Pi.
* systemd watchdog, session logging to the SSD, ros2_control front-end when the arms need
  MoveIt. Health monitor (`nova_health`) and supervisor (`nova_supervisor`, DAMPs on bad health or a
  lost heartbeat): done. Fall detection and the operator "OK to run" station are tasks R2-R3.
