# 4. Positions: zero, direction, turns, limits, leadscrews

## From motor angle to joint angle (revolute)
```
joint = sign * (motor_angle - zero)
sign  = +1 if positive_direction == motor_native_positive else -1      (nova_robot.yaml)
zero  = motor angle when the joint is at 0                            (calibration.yaml)
```
* Directions follow the sim (e.g. right hip pitch +: leg goes back; knee bending = negative).
* `novactl calibrate` stores the current pose as zero. We never re-zero a motor itself, because
  `measured_ranges_deg` is written in RAW motor degrees and would become wrong.

## Which turn? (`resolveFrames`)
After power-on the motor says e.g. 5.78 rad, but the joint could be at 5.78 - 2pi = -0.5. The
node tries every turn k and keeps the one that puts the joint inside its limits (+ slack); if
none fits but the MEASURED range does, it accepts it and the soft start brings it back slowly.
A motor that reboots while running "jumps" -> the node notices and resolves again.

## Limits
`measured_ranges_deg` = the physical stops you measured by hand, in raw motor degrees. The joint
limit = that range around the zero, minus 6 deg (`margin`) at both ends. The config min/max only
apply to joints never measured. Limits clamp targets in bench mode and drive the soft stop in
passthrough mode.

## Leadscrews (prismatic)
* 8 mm per motor turn, 0..85 mm (= 10.6 turns): one turn is not enough to know the length.
* The node keeps the multi-turn angle and saves it to `state/prismatic_state.yaml` whenever it
  changes (atomic write: a power cut never leaves half a file):
  `mm = sign * (theta_abs - zero_theta) / 2pi * 8`.
* At boot: saved turns + the motor's own angle (kept through power-off, verified on the bench)
  give the length back. If they disagree by > 0.6 rad -> UNHOMED (refuses to move) until
  `novactl prismatic-zero` with the screw fully retracted. `tools/leadscrew_trim.py` shifts zero.
* Motion: an internal reference moves with limited speed and acceleration; the motor gets
  `reference speed + 4 * (reference - measured)`. Overloaded -> the reference waits (warning);
  jammed -> that leadscrew holds and stops pushing (warning); within 0.3 mm of the target ->
  "arrived". None of these sends the robot to DAMP.
* The screw cannot be back-driven: it holds the robot's weight with no power.

## Ankle (still off)
Two motors drive pitch and roll together: roughly `m1 = a*pitch + b*roll`, `m2 = a*pitch - b*roll`.
The sim wants the PD done in joint space on the Pi and sent as motor torque: next big job.

Exercises: `ex03_leadscrew_mm.py` (the turn logic) and `ex04_soft_stop.py`.
