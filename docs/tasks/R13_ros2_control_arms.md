# R13: ros2_control on the arms ●● 🟡

**Suggested: Abby + Paige, after U3. Simulator first, then the arm at weak with JP.**

## Why
The arms may be driven by MoveIt (planning reaching motions), which talks to ros2_control. We already have a ros2_control front-end (`nova_ros2_control`) over the same core, config and safety, but it has never run on hardware. The legs keep the custom node; the arms may use either.

## Read first
- [MANUAL §23](../MANUAL.md#23-ros2_control-where-we-stand).
- [`docs/REFERENCE.md`, "ros2_control"](../REFERENCE.md#ros2_control-optional-front-end): how to launch it and what it guarantees.
- The ros2_control docs: hardware components, controller_manager.

## Steps
1. **Simulator with the arm config.** Does the front-end run with `upper_body.yaml` under `/nova/upper`? It may need a fake-bus option like `nova_sim`. Check how CI builds and tests it, and add a simulator mode if there isn't one (discuss with JP).
2. `ros2 control set_hardware_component_state nova active` → soft start → ACTIVE. Then a `position_controller` command moves a joint in the simulator.
3. **Safety parity:** stop sending commands → DAMP after the timeout; a fault → `nova_status/mode` = 5 (DAMP), and it never re-arms by itself.
4. **On the arm with JP** at weak: same steps, one joint.
5. MoveIt is a later step: a MoveIt config for the arm, plus one planned motion in the simulator.

## Done when
- [ ] Steps 2-4 are done, with logs in the PR.
- [ ] REFERENCE / MANUAL is updated with what was learned.

## Watch out
- **Never run it and `nova_control` on the same bus at once.** The node refuses to enable if it sees another program, but don't rely on that.
