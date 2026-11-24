# 2. CAN and the RobStride protocol

## CAN in 6 lines
* A shared 2-wire bus; every frame has an ID (here 29-bit "extended") and up to 8 data bytes.
* 1 Mbit/s -> roughly 8000 frames/s per bus. 8 motors x 200 Hz x 2 frames = 3200: fine.
* Every frame must be ACKnowledged by some other node. No powered motor = no ACK = the sender
  retries, its error counter climbs ("error passive"), eventually "bus-off".
* Linux exposes the bus as a network interface (`can0`); programs use a SocketCAN socket.
  `ip -details link show can0` shows state and error counters.
* `restart-ms 100` = the kernel recovers from bus-off by itself after 100 ms.
* The PiCAN board's chip driver (`mcp251xfd`) crashed once after an e-stop (kernel Oops): then
  only a reboot helps. The node detects "nothing goes out" and says so (`CAN TX stuck`).

## RobStride frames (see `protocol.hpp`)
The 29-bit ID carries: `type (5 bits) << 24 | data16 << 8 | low byte`.

| type | name | who sends | data |
|---|---|---|---|
| 1 | MIT control | Pi | ID bits 8..23 = feed-forward torque; data = pos, vel, kp, kd (4 x 16 bit) |
| 2 | feedback | motor | ID: mode (bits 22-23), fault bits (16-21), motor id (8-15), host 0xFD; data = pos, vel, torque, temp |
| 3 | enable | Pi | - |
| 4 | stop (reset) | Pi | data[0]=1 also clears faults |
| 17 / 18 | parameter read / write | Pi | index + value (e.g. torque limit, CAN timeout) |

Every 16-bit value is a number mapped linearly onto a range that depends on the model
(`ModelSpec`: RS04 position +-12.57 rad, velocity +-15 rad/s, torque +-120 N*m, kp 0..5000, kd 0..100):
```
raw = round( (value - min) / (max - min) * 65535 )      value = min + raw / 65535 * (max - min)
```
So a velocity of 0 is raw 32767.5 -> 32768 -> decodes to 0.0002: that tiny offset is why one
test allows 0.01 instead of exactly 0.

## MIT mode: the PD runs inside the motor
Each tick the Pi sends `pos, vel, kp, kd, tff`; the motor computes at kHz:
```
torque = kp * (pos - actual) + kd * (vel - actual_velocity) + tff      (then clamped to limit_torque)
```
* Hip/knee: pos = target, vel = 0 (like the sim), kp/kd = the sim gains.
* Leadscrews: kp = 0, vel = wanted speed, kd = speed-loop gain -> a speed controller; the Pi does
  the position loop on top (works for any number of turns).
* DAMP: kp = 0, vel = 0, kd = damping -> resists motion, holds nothing.
* `limit_torque` is a motor PARAMETER written at enable and read back: it caps the TOTAL torque.

## Feedback position frames
After power-on a motor reports its angle in 0..2pi; it then counts continuously but wraps
inside +-4pi (the 16-bit range). The node keeps a continuous angle (`cont`) and decides which
turn the joint is on (lesson 4).

Exercise: `exercises/ex01_decode_feedback.py` - decode a real feedback frame by hand.
