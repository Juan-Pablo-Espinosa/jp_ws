# S2: Two-IMU cross-check and noise ●● 🟢

**Suggested: Skye. Needs: S1. No motors.**

## Why
- **One IMU can lie without knowing it** (a drifting gyro, a frozen fusion, a bad mount). Two independent sensors that agree are much harder to fool.
- **The policy needs realistic noise in training.** We should measure ours instead of guessing.

## Steps
1. **Cross-check (pure function, unit-tested).**
   - Gravity direction from each IMU in the base frame; the angle between them must stay below a threshold (e.g. 5°).
   - Gyro difference must stay below about 0.2 rad/s once each IMU's bias is removed.
   - If they disagree for N samples → `imu_valid = false`, plus a message saying which check failed.
2. **Fusion choice.** Keep the BNO085 as the source; the ICM is only the referee. Don't average orientations.
3. **Noise tool** `tools/imu_noise.py`: record 60 s with the robot still, then report per axis the std of the gyro and accelerometer, the gyro bias, and the drift of the orientation (deg/min).
4. **Record** the numbers in NOTEBOOK and send them to JP for the training's observation noise.

## Done when
- [ ] The cross-check is unit-tested with synthetic disagreements: tilt offset, frozen data, gyro spike.
- [ ] The noise report is in NOTEBOOK.
- [ ] `imu_valid` drops within 50 ms when one IMU is covered or shaken alone.

## Watch out
- **Mount both IMUs rigidly**, with a known relative rotation. Measure it once with a still capture.
