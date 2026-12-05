# S3: Foot contacts ●● 🟢 🔧

**Suggested: Skye. Needs: T0, ideally S1. Hardware: foot switches or sensors.**

## Why
Knowing whether a foot is on the ground helps the safety logic: a fall detector, "don't lift both feet", standing up. The policies we studied **don't** use contact sensors as input, so this is for safety and logging first. A contact estimate from motor torque plus kinematics works without any new hardware.

## Read first
- Research notes [`realtime_sensing.md`](../research/research_notes/Humanoid%20control%20stack%20reliability/realtime_sensing.md), the "foot contact" section.
- `ContactObservation` in [`src/nova_msgs/msg/`](../../src/nova_msgs/msg/).

## Options (pick with JP)
| option | hardware | notes |
|---|---|---|
| A: estimated | none | ankle/knee torque + leg kinematics → contact probability. Start here. |
| B: switches | 1-2 per foot, spare GPIOs (6, 12, 13, 16, 17, 26, 27) | boolean only; debounce 5 ms |
| C: FSRs | an ADS1115 ADC on I2C1 | analog, but treat as boolean (FSRs drift) |

## Steps (option A first)
1. From `/nova/observations` (joint torques and positions) compute a contact estimate per foot. Start simple: vertical load from the knee and ankle torques above a threshold, with hysteresis.
2. Publish `contacts` in the sensors node's `/nova/observations` message (`source: sensors`).
3. Record sessions in the simulator and on the bench with the foot pushed by hand; tune the thresholds.
4. Option B/C if needed: GPIO read in the sensors node with debounce, published the same way.

## Done when
- [ ] Pressing or loading each foot shows up as contact within 20 ms, with no flicker.
- [ ] Unit tests with recorded data.

## Watch out
- **Leadscrews change leg length**, and so the kinematics. Use the current mm positions.
