# 5. Safety: faults, DAMP, watchdogs, black box

## Layers, from the motor outwards
1. **Torque cap inside each motor** (`limit_torque`, written at enable, read back). Even a
   wrong command cannot exceed it.
2. **Motor CAN watchdog** (`motor_can_timeout_ms` 200): if the Pi goes silent, every motor
   resets itself (limp). Covers a crashed/hung Pi or a dead CAN driver.
3. **Action watchdog** (100 ms): ACTIVE and the policy stops -> DAMP.
4. **Fault rules** (`safetyChecks`), any one -> the whole robot DAMP:
   motor silent 50 ms · motor fault bits · motor left run mode · speed reading pinned at its max ·
   over temperature · joint invalid or > 0.15 rad outside its range · joint faster than
   `joint_velocity_limit` · lag > `max_tracking_error` (bench/ramped targets only) · leadscrew
   1.5 mm outside its travel · another program on the bus.
5. **Leadscrew overload / jam**: warning + that leadscrew waits / holds (no DAMP).
6. **Soft stop** in passthrough: nothing pushes into a hardware stop.
7. **Full-strength lock**: `nova_robot.yaml` (`full_strength: true`) cannot enable without
   `allow_full_strength:=true`. Bench configs are torque-limited copies.
8. **Hardware e-stop**: cuts motor power. All motors lost -> DISABLED, waits for the operator.

## DAMP is a decision, not an accident
kp = 0, kd = damping: the joint resists motion like a door closer but holds no position. On a
standing robot that means it sinks. That is why every rule above is "real danger or loss of
control" only; slow leadscrews and big policy targets are NOT faults any more.

## The black box
Every tick one row (every joint: pos/vel/effort/target/requested; every motor: raw pos/vel/
torque/temp/mode/faults/online/command) goes into a ring of 4 s. On the first fault it records 1 s
more, freezes, and the node writes `state/blackbox/<time>_<reason>.csv`. That file is how every
problem today was diagnosed. `novactl blackbox` saves one on demand.

Exercise: `ex05_blackbox.py` - load a black box CSV and find what happened, like we did today.
