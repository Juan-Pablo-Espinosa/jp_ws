# RL training notes: what the real NOVA leg is like

Everything measured on the hardware that the policy training (IsaacLab) needs, in one place:
sign conventions, real joint limits, PD gains, torque limits, actuator data, and what to
randomize because of what we measured. Right leg only so far (the left leg is not connected).

**Rule:** the training must use these numbers, not the other way round. When the sim and the
hardware disagree, the hardware wins (limits come from `measured_ranges_deg`, never from the sim).
Ask questions and send the IsaacLab values back with `docs/POLICY_PROMPT.md`.

Last updated 2026-12-05. Sources: `src/nova_control/config/nova_robot.yaml`,
`calibration/calibration.yaml`, MANUAL §21-22, `state/readings/` (ankle_20261205-122558,
char_20261202-*).

---

## 1. Signs and zeros (define these the SAME in the URDF/USD)

A wrong sign is the one mistake the policy cannot survive, so check every row in the sim
before training: set the joint to +0.2 rad in IsaacLab, look at the robot, compare.

| joint | joint zero | positive (+) means | how we know |
|---|---|---|---|
| hip pitch | leg hanging straight down | **leg back** | JP 2026-11-22, matched to the sim |
| hip roll | legs parallel | sim + (raw motor angle going down on the right leg) | JP 2026-11-22, matched to the sim |
| hip yaw | foot pointing forward | sim + (raw angle going down, right leg) | JP 2026-11-22, matched to the sim |
| knee | leg straight | sim + (raw angle going down, right leg); the right knee bends to NEGATIVE angles (range −99.5°..0°) | JP 2026-11-22 |
| leadscrews | 0 mm = shortest | + = longer (mm) | bench 2026-11-23 |
| **ankle pitch** | foot flat, leg straight (set by eye) | **toes DOWN** | measured 2026-12-05 |
| **ankle roll** | foot flat | **foot turns CCW seen from BEHIND the robot** = right foot: **outside edge up** | **confirmed in the URDF by JP 2026-12-05** (+ command turns it CCW seen from behind) |

### Ankle roll sign: confirmed in the URDF (JP, 2026-12-05)
A + roll command in the URDF turns the foot **CCW seen from behind** (right foot: outside edge
up). The hardware config uses the same convention. Still to confirm in IsaacLab: `right_ankle_pitch
= +0.2` puts the **toes down**.

On the leg, `tools/ankle_test.py` checks both with small powered moves (you confirm by eye).

### ⚠ The default ankle pitch (0.2186 rad = 12.5°)
The sim's standing pose has `ankle_pitch = +0.2186` on both feet. With our sign that is **12.5°
toes down**. Check that this is what the sim really shows. If the sim's default is toes UP,
the pitch sign is reversed somewhere.

### Left vs right mirroring
On the right leg, knee, hip roll and hip yaw positive is the raw motor angle going DOWN. The left
leg is unmeasured. Confirm in the URDF whether left/right joints have mirrored axes (the default
pose has knee_l = +0.30, knee_r = −0.30: mirrored). The two ankles currently share pitch sign
in the default pose (+0.2189 / +0.2186).

---

## 2. Joint limits measured on the hardware (right leg)

These are what the node enforces (raw measured range minus a 6° margin at each end), printed by
the node at start-up. **Train with limits at or inside these.**

| joint | hardware limits (deg) | sim config (deg) | note |
|---|---|---|---|
| hip pitch | −84.5 .. +83.5 | ±114.6 | |
| hip roll | −94.8 .. +18.2 | ±45.3 | very asymmetric: only 18° on the + side |
| hip yaw | −90 .. +90 | ±45.3 | |
| knee | −99.5 .. +0.5 | ±119.7 | right knee: 0 = straight, bends negative |
| upper / lower leadscrew | **0 .. 85 mm** | 5 .. 95 mm | **85 is a hard cap, never above** (close to crashing). Targets > 85 are cut to 85. |
| ankle pitch | −27.5 (toes up) .. +29.4 (toes down) at the stops | ±50 | **coupled with roll**, see below |
| ankle roll | about ±24 at the stops | ±25 | **coupled with pitch** |

**The measured ankle ends are near the linkage singularity** (the crank lines up with the rod:
the foot barely moves per motor turn and the linkage can snap over; one free sweep went 225° past
flat on the right motor). So the ankle motors keep **10° of motor (~4° of foot)** clear of each
measured end (`measured_ranges_deg: ankle_margin: 10.0`), instead of the 6° the other joints
keep. Never train or command the ankle to the stops.

### The ankle range is COUPLED (pitch and roll share the two motors)
Each ankle motor has a fixed range. Pitch uses both motors in the same direction, roll in
opposite directions. So **the more you roll, the less you can pitch**. With the measured matrix
and the motor ranges minus the 10° ankle margin, the pitch range for a given roll range is:

| roll range | pitch range available |
|---|---|
| 0 | −22.3 .. +25.4 |
| ±5° | −16.9 .. +20.0 |
| ±8° | −13.7 .. +16.8 |
| ±10° | −11.5 .. +14.6 |
| ±12° | −9.4 .. +12.4 |
| ±15° | −6.1 .. +9.2 |

**What the node does (since 2026-12-05):** the limit is per MOTOR. Each ankle motor stays inside its
measured range minus the 10° ankle margin; every ankle target is clamped motor by motor, and
pitch and roll ramp together (a straight line, which stays inside the allowed region). The
pitch / roll joint limits are how far each axis reaches ALONE: **pitch −22.4..+25.0°, roll
±20°** (roll limited by the config). Combined poses are allowed up to the motor limits (the table
above). The default pitch (+12.5°) now has ~12° of room. An ankle motor found past its limit by
more than `position_hard_margin` → DAMP (fault).

**For training:** the policy sees two independent joints, but the real limit is coupled. Either
model the motor constraint in the sim (project targets: `m = A·q`, each motor within its range;
best), or train inside a box that fits (table above). Targets outside are clamped on the robot, so
a policy that relies on corners it cannot reach will behave differently.

**Speed:** the ankle ramp is `max_rate` 5 rad/s (config). In the simulator a fast move into a motor
limit overshoots by several degrees (then the motor-range fault catches it). On the leg
(2026-12-06, medium level, hanging free) the demo at 15 and 30 °/s inside 60 % of the range tracked
within 1.0° / 1.6° max (median 0.45° / 0.69°), with effort under 2 N·m at the foot. Fast moves INTO a
motor limit are still unmeasured on the leg.

---

## 3. The ankle transmission (what the Pi does)

The policy sees two serial joints (pitch, roll). The Pi converts to the two motors:

```
motor_left  = 2.51 * pitch − 2.28 * roll      (rad, relative to the flat-foot zero, signed)
motor_right = 2.38 * pitch + 2.57 * roll
```

- Measured 2026-12-05: 26 poses, foot angle read on a phone. Fit error **1.2° pitch / 0.8° roll
  rms, 2.5° max**. A curved model was only ~10 % better, so a constant (linear) map is enough.
- CAD predicted 2.16 / 2.13: about **13 % low**.
- **Left/right asymmetry:** pitch 2.51 vs 2.38 (5 %), roll 2.28 vs 2.57 (12 %). It may be real
  (assembly) or partly phone error.
- About **2.4 motor turns per foot turn**: ankle joint speed ≈ motor speed / 2.4, joint torque
  ≈ 2.4 × motor torque per motor.
- Flat-foot zeros (raw motor rad): 1.5523 / 4.7957 (`calibration.yaml`). The fit put flat at
  1.5272 / 4.7930: < 1° of foot apart. The zeros are by eye until JP's zeroing tool exists.
- Left ankle: **not measured**. It uses the CAD matrix and its roll signs are unchecked.

### Ankle torque limit (coupled)
Each RS02 motor is capped at **17 N·m** (written into the motor). Joint torques come from
`tau_joint = Aᵀ · tau_motor`, so:
- pure pitch torque max ≈ (2.51 + 2.38) × 17 ≈ **83 N·m**
- pure roll torque max ≈ (2.28 + 2.57) × 17 ≈ **82 N·m**
- combined: the set of reachable (pitch, roll) torques is a diamond. Each motor torque
  `tau_motor = A⁻ᵀ · tau_joint` must stay within ±17. Model this in the sim if possible
  (separate pitch/roll effort limits of 83/82 over-estimate what is available when both are
  needed).

### Ankle gains (how the Pi realizes them)
Both motors of an ankle share one kp/kd (motor space). Matched so the joint-space stiffness is
close to the requested 150 N·m/rad at the neutral pose:
- right ankle: motor kp 12.62, kd 0.271 → joint kp **pitch 151.0, roll 149.0** (requested 150)
- left (CAD): motor kp 16.30, kd 0.348 → joint pitch 152.1, roll 147.9

With the asymmetric matrix the joint-space stiffness has small cross terms (pitch↔roll). Expect
a few % difference from a pure joint PD; randomize the ankle gains by ±10 % in training.

---

## 4. PD gains, torque caps, rates (must be IDENTICAL in training and on the robot)

Current values = the sim's (IsaacLab policy model_4250, 2026-11-23). Gains are in joint space.

| joint | kp (N·m/rad) | kd (N·m·s/rad) | kd/kp (s) | motor | torque cap (N·m) |
|---|---|---|---|---|---|
| hip pitch | 75 | 18.04 | 0.24 | RS04 | 120 |
| hip roll | 35 | 13.21 | 0.38 | RS03 | 60 |
| hip yaw | 35 | 2.17 | 0.062 | RS06 | 36 |
| knee | 75 | 7.05 | 0.094 | RS04 | 120 |
| ankle pitch / roll | 150 / 150 | 4.81 / 1.645 | 0.032 / 0.011 | 2× RS02 | 17 per motor (see §3) |
| leadscrews | position loop 4.0 1/s, 35 mm/s max | | | RS00 | 2.0 (weak bench 1.2) |

- **Gains are not tuned to the hardware yet.** The usual rule (kp = J·ω², kd = 2ζJω, ω = 10 Hz,
  ζ = 2) gives kd/kp ≈ 0.064. Hip yaw fits; hip pitch is ~4× more damped (lag 145-295 ms);
  hip roll even more. **Pick the final gains from the measured inertia before the final training
  run** (TASKS S0, MANUAL §22), then deploy exactly those.
- Control loop on the Pi: **200 Hz**. Policy: **50 Hz** (planned). Each tick the Pi runs PD with
  **zero target velocity**, with the policy target passed straight through (`policy_targets:
  passthrough`), like IsaacLab. Safety extras: soft stop within 0.1 rad of a limit, limit brake,
  over-speed fault at 15 rad/s, action timeout 100 ms → DAMP.
- Leadscrews: max 35 mm/s, at most 2 mm/s in the last 3 mm at either end. Default 0 mm.

---

## 5. Measured actuator data (for the actuator model)

From `tools/characterize.py`, right leg, 2026-12-02, two runs (MANUAL §21):

| joint | inertia J (kg·m²) | friction moving / breakaway (N·m) | gravity (N·m) | sensor noise pos / vel |
|---|---|---|---|---|
| hip pitch | 0.49-0.51 (max 0.73) | 0.88-0.90 / 1.10-1.52 | 14.0 | 0.003° / 0.047 rad/s |
| hip roll | 0.31-0.33 (scattered, max 0.74) | 0.44-0.45 / 0.95-1.36 | 16.3-16.5 | 0.009° / 0.074 |
| hip yaw | 0.033-0.049 (max 0.056) | 0.26-0.27 / 0.38-0.39 | 0.6 | 0.006° / 0.078 |
| knee | 0.157-0.166 (max 0.221) | 0.77-0.78 / 1.38-1.39 | 5.0-5.1 | 0.006° / 0.036 |
| upper leadscrew | - | drag 0.67-0.84 (1-20 mm/s) | - | - |
| lower leadscrew | - | drag 0.47-0.54 | - | - |
| ankle (at the foot) | not measured | pitch 0.95 / roll 0.94 moving at 7 °/s (breakaway not measured) | pitch offset −0.17, roll −0.02 | tracking error median 0.38° pitch / 0.18° roll at 7 °/s |

- Viscous damping b ≈ 0 on every joint. **All joints show stiction**: breakaway is 1.5-2.2× the
  moving friction, and breakaway varies ±30 % between runs.
- IsaacLab's friction model (`Fs·tanh(v/a) + b·v`) cannot represent stiction. Use friction_static
  = the moving value and randomize it up to the breakaway value (see §6).
- Tracking measured at the policy gains (traj_test): lag hip yaw 85-90 ms, knee 95-140 ms, hip
  pitch 145-295 ms (slower against gravity); knee sags 4.3° at −80°.

---

## 6. What to randomize, and why (from the hardware)

| what | range | why (measured) |
|---|---|---|
| joint zero offsets (default joint pos) | revolute ±0.05 rad; ankle ±0.035 rad (±2°) | zeros set by eye; four flat-foot readings of the ankle scatter by ±1-2° |
| ankle angle reading (obs) | bias ±2°, scale ±5 % | linear ankle model fits to 1-2.5°; the CAD was 13 % off, L/R differ by 5-12 % |
| ankle transmission / gains | kp, kd ±10 % per ankle joint | shared motor kp + asymmetric matrix → a few % stiffness error + cross terms |
| ankle torque | model the coupled motor limit (§3), or effort limit ±15 % | two motors share pitch and roll |
| Coulomb friction | static from the moving value to the breakaway value; ±20 % | stiction 1.5-2.2×, breakaway ±30 % between runs |
| viscous damping | 0 .. small | measured ≈ 0 |
| armature / reflected inertia | ±20-30 % | hip roll / yaw inertia still scatter between runs |
| kp / kd (all joints) | ±10-15 % | motor-internal PD and firmware scaling are not measured |
| torque limits | −10 % .. nominal | caps are written into the motors; batteries sag |
| action delay | 5-25 ms until measured, then around `obs_to_action_latency` | CAN round trip + 200 Hz loop + policy; not measured yet |
| joint position noise | ~0.01° (tiny) | encoder noise measured 0.003-0.009° |
| joint velocity noise | 0.05-0.08 rad/s | measured |
| leadscrew speed | 25-35 mm/s cap; drag 0.5-0.85 N·m | measured drag; 35 mm/s not verified on the bench above 10 mm/s |
| masses / CoM | ±10 % links, payload on the pelvis | robot not weighed yet |
| IMU | noise / bias / latency: TBD | IMU not fitted yet (task S1) |

Never randomize a **sign**. Signs must be right (§1).

---

## 7. Not measured yet (fill these in later)

- Left leg: limits, zeros, ankle matrix, signs.
- Ankle inertia and breakaway friction (moving friction measured 2026-12-06: ~0.95 N·m at the foot).
- `obs_to_action_latency` (needs the policy running on the Pi).
- IMU noise, bias, latency; foot contact.
- Robot mass and CoM.
- Final PD gains (TASKS S0).
- The exact zeros (JP's zeroing tool).

## 8. Checklist before training a policy for the real robot

- [ ] Every row of §1 checked in IsaacLab (+0.2 rad test). Ankle roll: done (JP). Ankle pitch: to do.
- [x] `tools/ankle_test.py` PASS on the leg (2026-12-05 twice, 2026-12-06 with per-motor limits).
- [x] The default pose is reachable on the hardware: ankle pitch 12.5° is inside the per-motor limits; the sweep reached +22.8° pitch (2026-12-06).
- [ ] Joint limits in the sim at or inside §2; leadscrews 0..85 mm.
- [ ] Ankle: coupled range + coupled torque modelled, or a box that fits (§2, §3).
- [ ] Gains, effort limits, default pose, action scale and joint order identical to the robot
      config (MANUAL §20).
- [ ] Actuator model with friction/stiction from §5 and the randomization in §6.
