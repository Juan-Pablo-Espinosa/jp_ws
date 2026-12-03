# Contributing to the NOVA control library

Welcome. This code moves a real robot that can hurt people and break itself, so the rules below
are about safety first and convenience second. Read `docs/ARCHITECTURE.md` (20 minutes) and do
the course in `learning/` (lessons + exercises, no robot needed) before your first change.

## Set up (any Linux machine with ROS 2 Jazzy, or the Pi)

```bash
git clone https://github.com/Juan-Pablo-Espinosa/jp_ws.git ~/jp_ws
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
scripts/check_all.sh --sim          # builds, runs every test + the simulator: must end ALL CHECKS PASSED
```

Play with the full stack without hardware (two terminals):

```bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # ALWAYS for the simulator
source ~/jp_ws/install/setup.bash
python3 tools/move.py make-config --leadscrews
ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/state/move_medium.yaml   # terminal 1
python3 tools/move.py                                                                       # terminal 2
```

## How work flows

1. **Pick an issue** (from `docs/TASKS.md` / GitHub issues). One issue = one pull request, small.
2. **Branch** from `main`: `area/short-description` (e.g. `sensors/bno085-driver`).
3. **Write the test first** when you change behaviour (C++: `src/nova_motor_core/test/`, Python
   tools: `tools/tests/`). Every bug you find becomes a test.
4. **`scripts/check_all.sh --sim`** must pass on your machine.
5. **Open a pull request**: what, why, how you tested it (simulator? bench? which report?).
6. **CI must be green** (it runs the same checks). Then review, then merge. Nobody pushes to `main`.

## Review levels

| area | files | needs |
|---|---|---|
| 🔴 safety core | `nova_motor_core/src/{controller,config,protocol,can_transport}.cpp`, their headers, `nova_robot.yaml` limits/caps/safety | a unit test for the change + **JP's review** + a bench run (weak level first) before it is trusted |
| 🟡 node, tools, sim | `nova_control`, `tools/`, `nova_sim` | one reviewer + tests |
| 🟢 new packages, docs, course | `nova_sensors` (new), `docs/`, `learning/` | one reviewer |

## Hardware rules (the leg and the arms)

* **Book the hardware** (team chat) before using it. Only ONE person drives a limb at a time.
* **One program per CAN bus.** Check first: `ip -s link show can0` (counters moving = someone is
  on it) and that no other node / script / service (e.g. old gr0x services) is running.
* **Weak level first, e-stop in hand, limb supported.** Medium/strong only after weak passes.
* **Never full strength on the bench** (`nova_robot.yaml` refuses without
  `allow_full_strength:=true`; do not add that flag on the bench).
* **Never raise the leg leadscrew max (85 mm).** Never re-zero a motor in motor_studio (zeros
  live in software: `novactl calibrate`).
* **Keep the reports** (`state/readings/*/report.txt`) and attach them to your pull request
  when you changed anything that moves.
* After an e-stop, if CAN stops working (`TX STUCK` in diagnostics) only a reboot fixes it.

## Code style

* C++17, the existing style (2-space indent, 110 columns). Comments say **why**, not what.
  Units in names or comments (`_mm`, `_deg`, rad, N*m). No ROS in `nova_motor_core`.
* Python 3, standard library + numpy + yaml. Tools refuse unsafe situations with a clear
  message instead of trying to be clever.
* Config values that are guesses are marked `VERIFY`; measured values say when and by whom.
* Commit messages: one line saying what changed, then a short why.

## Where things are written down

* `README.md` - getting started + hardware setup. `docs/MANUAL.md` - the handbook (what everything is, what to do in each situation). `docs/REFERENCE.md` - every detail of the node.
* `docs/ARCHITECTURE.md` - how it fits together, interfaces, invariants.
* `docs/TASKS.md` - what is left, by stream, with "done when".
* `docs/NOTEBOOK.md` - diary + insights. Add a short entry when you learn something the hard way.
* `docs/BENCH_TESTS.md` - hardware procedures.
* `docs/COMMANDS.md` - every command, what it does, how to combine them.
