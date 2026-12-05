# S4: Session logging to the SSD ●● 🟢

**Suggested: Skye. Needs: T0. No motors (simulator).**

## Why
Today we keep only the black box: the last 4 s before a fault. When something strange happens without a fault, the data is gone. A full log of every session (events plus 200 Hz data) lets us find slow problems and replay what happened. It must **never** slow down the control loop.

## Read first
- [MANUAL §4](../MANUAL.md#4-the-software-packages-and-the-200-hz-loop) (threads).
- `blackbox.hpp` / `blackbox.cpp` in `nova_motor_core`: how the black box records without blocking.

## Steps
1. **Separate process** (`nova_logger` in a new package, or a script). It subscribes to `/nova/observations`, `/diagnostics`, `/nova/health`, `/nova/supervisor` and the node's events. No changes to the node.
2. **Write to the USB SSD**, e.g. `/mnt/ssd/nova_logs/<date>/`: rosbag2 with the MCAP format (`ros2 bag record -s mcap`), or your own compressed CSV.
3. **Rotation**: new file every N minutes; delete the oldest when the disk has less than 20 GB free.
4. **Drop, don't block**: if the disk is slow or unplugged, drop data, count the drops, and report them in `/diagnostics`.
5. **Systemd unit**, installed but not enabled, like the others in `src/nova_control/systemd/`.

## How to test
- 30 minutes in the simulator: check file sizes and that every second has data.
- Unplug the SSD (or fill a tmpfs) during the run: the simulator's loop timing must not change (compare its `/diagnostics` loop stats), and the logger must report the drops.

## Done when
- [ ] 30 min logged in the simulator.
- [ ] The unplug test shows no effect on the controller.
- [ ] A short "how to replay a session" note in COMMANDS.md.

## Watch out
- `/nova/observations` is 200 Hz with every motor in it: estimate the MB per hour before choosing a format.
