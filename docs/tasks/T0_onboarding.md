# T0: Onboarding (everyone, first week) ●

**No hardware. About 1 week part-time.** Do this before any other task.

## Why
Every task touches a robot that can hurt someone or break itself. The course explains how the
pieces fit and why the safety rules exist. The simulator lets you break things without
consequences.

## Read first
- [`README.md`](../../README.md): what the project is.
- [`docs/MANUAL.md`](../MANUAL.md): Part I (sections 1-8 at least) and the golden rules.
- [`CONTRIBUTING.md`](../../CONTRIBUTING.md): how work flows, review levels, hardware rules.

## Steps

**1. Set up a machine.** Any Linux machine with ROS 2 Jazzy works; so does the Pi.
```bash
git clone https://github.com/Juan-Pablo-Espinosa/jp_ws.git ~/jp_ws
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash
scripts/check_all.sh --sim        # must end "ALL CHECKS PASSED"
```

**2. The course** ([`learning/README.md`](../../learning/README.md)).
- Do lessons 1-8 in order.
- Do exercises 1-9: each prints `ALL CHECKS PASSED` when your code is right.
- Finish with the quiz.

**3. Drive the simulator.** Use two terminals, both starting with:
```bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source ~/jp_ws/install/setup.bash
```
Then:
```bash
# terminal 1
python3 ~/jp_ws/tools/move.py make-config --leadscrews
ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/state/move_medium.yaml
# terminal 2
python3 ~/jp_ws/tools/move.py                 # try: knee -30, hip_yaw 20, all 0, off
python3 ~/jp_ws/tools/bench_check.py --joints knee
```
- **Break something on purpose.** Start `move.py`, then kill it with Ctrl+\. The node goes to DAMP after 150 ms.
- **Find the reason** in `novactl status` and in the black box (`state/blackbox/`).

**4. Review a past change.** Read the limit-brake commit: `git log --oneline | grep -i brake`, then `git show <id>`. Write 3 questions about it and ask JP.

## Done when
- [ ] `check_all.sh --sim` passes on your machine.
- [ ] All exercises print ALL CHECKS PASSED.
- [ ] You can explain to JP, without notes:
  - the 8 invariants in [`docs/ARCHITECTURE.md`](../ARCHITECTURE.md) §4;
  - why DAMP is never left automatically;
  - what happens in the 5 ms of one control tick.
- [ ] You have sent your 3 review questions.

## Watch out
- **Never run anything on `can0`/`can1` without JP present.** The simulator has no CAN.
- Always set `ROS_DOMAIN_ID`. Otherwise your simulator can talk to the real robot's node on the same network.
