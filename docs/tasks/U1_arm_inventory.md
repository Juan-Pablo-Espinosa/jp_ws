# U1: Arm inventory and config ● 🟡

**Suggested: Abby + Paige. Needs: T0. No powered hardware** (you read labels and look at the arm).

## Why
The library drives any limb from its config file alone. Before an arm motor moves, the config
must say exactly what is where: bus, CAN id, model, role, and which way it is mounted. A wrong
id could command the wrong motor; a wrong model scales every command wrongly.

## Read first
- [MANUAL §7](../MANUAL.md#7-configuration-files) (configs) and [§18](../MANUAL.md#18-bringing-up-a-new-joint-or-a-new-limb) (bring-up).
- [`src/nova_control/config/upper_body.example.yaml`](../../src/nova_control/config/upper_body.example.yaml): the template, with placeholder numbers.
- [`src/nova_control/config/nova_robot.yaml`](../../src/nova_control/config/nova_robot.yaml): the leg config, as a filled-in example.

## Steps
1. **Make a table of every arm motor.** For each one, record:
   - joint name, following the URDF / simulator names;
   - motor model (RS00…RS06, from the label);
   - CAN id: **17 or higher, never 1-16** (those are the legs);
   - bus: `can0` = right arm, `can1` = left arm;
   - role: revolute or prismatic (leadscrew);
   - for leadscrews, the lead in mm per turn.

   Take a photo of each label.
2. **Check the CAN ids already set in the motors.** Ask JP before changing an id; RobStride ids are set with motor_studio.
3. **Create the config** with `cp upper_body.example.yaml upper_body.yaml` and fill in:
   - `buses` and `motors` from your table;
   - `positive_direction` and ranges as `null` (U3 measures them);
   - gains and torque caps from the simulator's arm config (ask whoever trains the arm policy);
   - `observation_order` in the policy's order.
4. **Add a unit test**, modeled on `Limbs.UpperBodyExampleConfigLoads` in `src/nova_motor_core/test/test_controller.cpp`. It must load the real `upper_body.yaml`.
5. **Run** `scripts/check_all.sh`.

## How to test
- The config loader validates everything and refuses a bad file with a message saying why.
- `Limbs.ArmIdsNeverOverlapTheLegIds` must keep passing.
- Run the simulator with your config:
  ```bash
  ros2 launch nova_sim nova_sim.launch.py config_file:=<your file> namespace:=/nova/upper
  NOVA_NS=/nova/upper novactl status
  ```

## Done when
- [ ] The table (with photos) is in the PR description and in `docs/NOTEBOOK.md`.
- [ ] `upper_body.yaml` loads, and the new test passes.
- [ ] The simulator runs it under `/nova/upper`.

## Watch out
- **An id in 1-16 is a bug**, even on another Pi. The configs must never overlap.
- **Names must match the simulator exactly**, or the policy's observation order breaks.
