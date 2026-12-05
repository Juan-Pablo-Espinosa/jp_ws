# S1: IMU package (BNO085 + ICM-20948) ●●● 🟢 🔧

**Suggested: Skye. Needs: T0. Hardware: the IMUs, the lower-body Pi, a stacking header. The motors are not needed.**

## Why
A walking policy needs to know how the body is oriented and how fast it is turning. Without an IMU the robot can't balance, and fall detection (R2) is impossible. The deployed policies we studied use only two things from the IMU: the **gyro's angular velocity** and the **gravity direction** in the body frame. Both must be fresh (200 Hz or more), stamped when measured, and flagged invalid the moment the chip misbehaves.

## Read first
- [`docs/research/research_notes/Humanoid control stack reliability/realtime_sensing.md`](../research/research_notes/Humanoid%20control%20stack%20reliability/realtime_sensing.md): the IMU section.
- NOTEBOOK, "Pi 5 GPIO budget": which pins are free.
- [`src/nova_msgs/msg/Observation.msg`](../../src/nova_msgs/msg/Observation.msg): the fields `imu_valid`, `imu` (sensor_msgs/Imu) and `source`.
- The BNO085 datasheet and the SH-2 reference manual (CEVA).

## Hardware
| sensor | bus | pins (GPIO / header) |
|---|---|---|
| BNO085 (primary) | SPI1 | SCLK 21/40, MOSI 20/38, MISO 19/35, CS 18/12, **INT 23/16, RESET 24/18** |
| ICM-20948 (cross-check) | I2C1 | SDA 2/3, SCL 3/5, INT 22/15 (optional) |

- The PiCAN covers the header, so a **stacking header** is needed. Check the pins on the board before wiring.
- JP adds `dtoverlay=spi1-1cs` to `/boot/firmware/config.txt`. I2C1 is already on.
- **Mount the IMU rigidly on the pelvis, at the same place and orientation as the IMU in the simulator.** Ask JP for the sim's IMU frame. A rotated mount means a wrong gravity vector, and the policy falls.

## Steps
1. **Bring-up script.** Read the BNO085 over SPI with its INT pin: game rotation vector (accelerometer + gyro, **no magnetometer**, the motors disturb it) plus calibrated gyro. Print the rates; aim for 200-400 Hz.
2. **Package `src/nova_sensors`.** A node that publishes `/nova/observations` with `source: "sensors"`:
   - `imu.orientation` (quaternion);
   - `imu.angular_velocity`;
   - `imu.linear_acceleration`;
   - `header.stamp` = **measurement time**, not publish time;
   - `imu_valid`.
3. **Read thread.** Do the reading in its own thread, woken by INT, at real-time priority below the control thread (e.g. SCHED_FIFO 70 on core 2). Never block on the network.
4. **Watchdog.** No report for 20 ms, a stuck value, or a reset reported by the chip → `imu_valid = false`, pulse RESET, re-initialize, and log each step.
5. **Startup.** Average the gyro for 2 s while still and subtract that bias. Refuse `imu_valid = true` until it's done.
6. **Body frame.** Rotate sensor axes into the robot's base frame (a fixed rotation from the mount), and publish the gravity direction too, or let the policy compute it from the quaternion.
7. **ICM-20948** on I2C at 200 Hz or more as a second source; S2 does the comparison.
8. **Health.** `nova_health -p expect_sensors:=true` already checks the rate and `imu_valid`.

## How to test
- **Unit tests** for the parsing and frame rotation, with recorded raw reports (save some to `test/data`).
- **Bench, no motors:**
  - tilt the board by known angles and check gravity in the base frame;
  - spin it and check the gyro sign;
  - leave it 1 hour and check for gaps > 10 ms.
- **On the robot with JP:** compare with the hip joints moving.

## Done when
- [ ] It runs for 1 hour at 200 Hz or more with no gap > 10 ms; the stats are in NOTEBOOK.
- [ ] Unplugging INT or RESET produces `imu_valid = false` within 20 ms and a recovery.
- [ ] The axes are verified against the sim's convention (photos plus numbers in the PR).

## Watch out
- Forum reports mention BNO085 start-up failures and swapped axes. Wire RESET and INT; don't poll.
- The stamp must be when the chip measured, or as close to it as possible (the INT edge time).
