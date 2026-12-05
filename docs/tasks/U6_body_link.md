# U6: Body link: arm state to the leg Pi ●●● 🟢

**Suggested: Abby + Paige with JP. Needs: T0, U2 (later), R12 helps. Mostly no motors.**

## Why
The arms move the robot's center of mass, so the leg policy must know where the arms are. That information crosses from the upper-body Pi to the lower-body Pi over wired Ethernet, and it can arrive late or not at all. We need to know how late, and what the legs do when it stops.

## Read first
- [MANUAL §1](../MANUAL.md#1-the-robot-and-its-computers) (computers) and [`docs/ARCHITECTURE.md`](../ARCHITECTURE.md) §6.
- The research report, sections on middleware and time sync: [`docs/research/reports/`](../research/reports/).

## Steps
1. **Define the message** with JP: which arm joints, positions plus targets, and a stamp at measurement. Probably a new `nova_msgs/BodyState` or a reuse of `Observation`. Decide QoS: best effort, depth 1.
2. **Bridge node** on the upper-body Pi. It subscribes `/nova/upper/observations`, publishes the reduced message at 50-200 Hz, and sends the measurement stamp along unchanged.
3. **Measure delay and jitter.** On the leg Pi, compute `receive_time - stamp` and `stamp[n] - stamp[n-1]`. This needs the clocks synced (R12); until then, measure round-trip time and halve it.
4. **Run 10 minutes** with ROS traffic, then report p50, p99 and max.
5. **Link watchdog spec.** No arm state for X ms → the leg policy uses the last value with a flag, then after Y ms → safe stand, then DAMP. Write the numbers down and justify them with step 4. The supervisor ([R1, done]) can enforce the last step: add the bridge topic as a heartbeat.

## How to test without the second Pi
Run both ends on one machine in the simulator: two `nova_sim` instances (`/nova` and `/nova/upper`), each in its own terminal, both in the same domain.

## Done when
- [ ] A doc (`docs/BODY_LINK.md`) with the message, the measured delay and jitter (10 min, p50/p99/max), and the watchdog spec.
- [ ] The bridge node plus a small measuring tool are in a PR.

## Watch out
- **Never let the leg node wait for the arm message.** The 200 Hz loop must not depend on the network.
