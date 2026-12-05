# R3: Operator "OK to run" station ●● 🟢

**Suggested: anyone after T0. No motors (simulator).**

## Why
A software e-stop that you must *press* fails when the laptop freezes or Wi-Fi drops: the press never arrives. A safe software stop works the other way round. The operator station keeps saying "OK to run" several times a second, and when it stops saying it, the robot goes soft. The supervisor (`nova_supervisor`, R1, done) already does the robot side: it DAMPs when a heartbeat topic goes silent. What's missing is the operator side.

## Read first
- [MANUAL §12](../MANUAL.md#12-the-health-monitor-heartbeat): health monitor and supervisor.
- The docstring at the top of [`src/nova_control/scripts/nova_supervisor`](../../src/nova_control/scripts/nova_supervisor).

## Steps
1. **`tools/operator_ok.py`.** It publishes `std_msgs/Header` on `/operator/ok` at 20 Hz **only while** the operator holds a key or button: a dead-man switch. Release it → it stops publishing.
   - Terminal version first (hold SPACE). A USB gamepad version later (a trigger held = OK).
   - Show on screen: OK / STOPPED, plus the robot mode and `/nova/health`.
2. **Run the supervisor with it:**
   ```bash
   ros2 run nova_control nova_supervisor --ros-args -p heartbeats:="['/operator/ok:0.3']"
   ```
3. **Over the network:** run the station on a laptop and measure how long a Wi-Fi drop takes to DAMP the simulator. It should be 0.3 s plus the network delay.
4. Document it in MANUAL §12 and COMMANDS.md.

## How to test
Simulator plus supervisor:
- release the key → DAMP within 0.4 s;
- kill the station process → DAMP;
- unplug the laptop's network → DAMP.

## Done when
- [ ] The three tests pass and are written down.
- [ ] It's used in the next bench session (JP).

## Watch out
- The station must stop publishing **whenever it isn't sure**: key not held, its own process lagging, or no robot health received.
