# jp_ws: notes for Claude (and anyone else working here)

NOVA humanoid lower-body control on the Raspberry Pi 5 (ROS 2 Jazzy). Start with `README.md`
(what it is, how to run it) and **`docs/NOTEBOOK.md`** (diary, current state, the full list of
what is left). Update the notebook at the end of every work session: add a dated diary entry
and keep "What is left" true.

## Rules (from JP; they are not optional)

- **Never touch Skye's code**: `~/gr0x_robot_ws`, `~/gr0x-motor` and their services (gr0x-can,
  gr0x-motor are disabled on purpose; leave them). New work goes in `~/jp_ws`.
- **No hardware tests by Claude.** Never start the node or any tool on can0/can1, never send
  CAN frames. JP runs everything that moves the leg. Claude tests with the unit tests and the
  simulator (`src/nova_sim`, shortcut `learning/sim/run_sim.sh`), always in an isolated ROS domain:
  `export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
- **Git: JP commits and pushes himself.** Give him the commands. No `Co-Authored-By` or any
  Claude attribution lines in commit messages.
- **The leadscrew max of 85 mm must never be raised** (fully extended is already close to
  crashing). Limits come from the MEASURED hardware (`measured_ranges_deg`), never from the sim.
- Never ask for or accept passwords or tokens in chat; JP runs sudo.
- Ask before expanding scope.

## How the code is laid out (short)

- `src/nova_motor_core`: all the logic, no ROS (protocol, CAN, config, controller, tests with
  simulated motors: `test/fake_bus.*`). Most changes happen in `src/controller.cpp`.
- `src/nova_control`: the ROS node around the core + `config/nova_robot.yaml` (every number).
- `src/nova_ros2_control`: optional ros2_control front-end using the same core.
- `tools/`: bench tools JP runs (move.py, bench_check.py, characterize.py, traj_test.py, ...).
  `move.py make-config` writes the bench configs `state/move_{weak,medium,strong,policy}.yaml`.
- `src/nova_sim`: the simulator (real controller + fake motors with a made-up plant: inertia,
  friction, gravity, hard stops). Same topics as the node. `scripts/sim_smoke.sh` drives it.
- `learning/`: course for new people (not built by colcon).
- `state/`: per-robot runtime data (leadscrew turns, bench configs, readings). Not in git.

## Before saying something works

`colcon build && colcon test && colcon test-result --verbose` (all tests must pass), then the
simulator with the tool in question. Say plainly what was only tested in the simulator.
