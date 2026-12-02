# 8. Measuring the real leg: friction, inertia, PD lag, and the limit brake

The policy learned to walk in a simulator. The more the simulated joint behaves like the real
one, the better it walks ("sim-to-real"). This lesson is about measuring the real joint and about
the one safety layer that depends on those measurements.

## What a joint really is
For one joint, the torque the motor produces goes into four things:

    tau_motor = J * accel  +  Fs * sign(vel)  +  b * vel  +  gravity(q)
                 inertia     Coulomb friction    viscous     the leg's weight

* **J** (kg m^2): how hard it is to accelerate. Rotor (times gear ratio squared, "armature")
  plus the leg itself.
* **Fs** (N m): the torque you need before it moves at all (static / Coulomb friction, includes
  the motor's cogging). Today's leadscrews: 0.4 N m was not enough to break it loose.
* **b** (N m s/rad): friction that grows with speed.
* **gravity(q)** = G * sin(q - q_down): zero hanging straight down, largest horizontal.

The Berkeley Humanoid team puts exactly this model into their simulator
(`IdentifiedActuator`: friction_static, friction_dynamic, armature). If the sim's joint has no
friction and the real one has 1 N m, the policy learned on a robot that does not exist.

## How `tools/characterize.py` measures them
1. **Still** (3 s): the joint holds; the spread of the readings is the **sensor noise**, the
   average torque is gravity at that pose.
2. **Sweeps**: constant speed up, then down, over the same positions. At constant speed accel = 0,
   so `tau_up = Fs + b v + g(q)` and `tau_down = -Fs - b v + g(q)`. Subtract: `(tau_up - tau_down)/2
   = Fs + b v`. **Gravity cancels.** Five speeds -> a straight line -> Fs (intercept) and b (slope).
3. **Shakes**: smooth sine waves give acceleration. With Fs and b known, what is left,
   `tau - friction = J * accel + gravity(q)`, is a linear least-squares problem -> J and G.
   Fitting everything at once fails (in the simulator Fs came out +25 % and b negative): Fs*tanh(v)
   and b*v look alike over a small speed range. Two stages fix it. Exercise 9.

## PD lag and sag: physics, not bugs
The motor runs `tau = kp (target - q) - kd vel`. Following a moving target, the joint trails it by
about **kd / kp seconds** (hip pitch: 18 / 75 = 0.24 s). Holding against gravity it sags by
**gravity / kp** (8 N m / 75 = 0.11 rad = 6 deg). The sim has the same lag and sag, and the policy
learned to aim ahead and aim higher. So `traj_test.py` reports them but does not fail on them; it
fails on overshoot, faults, the limit brake and torque saturation.

**Damping ratio** zeta = (kd + b) / (2 sqrt(kp J)). Below ~0.6 a step overshoots. Hip yaw with the
sim gains (kp 35, kd 2.17) is ~0.5: expect a little overshoot there, in the sim too.

## The limit brake (`limitBrake()` in controller.cpp)
The soft stop (lesson 4) removes the PULL toward a limit, but a joint already moving fast keeps
going: momentum. To stop from speed v with deceleration a you need **d = v^2 / (2a)**. So:

1. While moving toward a limit, the target may only reach `limit - v^2/(2a)`: the limit moves in
   by the braking distance, and back out as the joint slows (at rest it is the real limit).
2. If the joint is faster than the braking curve allows, `v > sqrt(2 a d_left)`, the **motor**
   brakes: MIT velocity target = the allowed speed, kd raised to cap / (1 rad/s), at most 40.

Why in the motor and not on the Pi: the first version moved the TARGET behind the joint (a
"virtual wall") every 5 ms. On a light joint the wall bounced it back and forth: a feedback loop
that runs only every 5 ms cannot be very stiff. The motor's own loop runs much faster, so the
braking moved there. (This is a classic: put a stiff loop where it runs fastest.)

`a` comes from `brake_decel` per joint, or `safety.limit_brake_decel` (30 rad/s^2, conservative).
`characterize.py` suggests `0.5 * (full torque cap - gravity) / J`. Exercise 8.

## `traj_test.py` and the `policy` bench level
`move_policy.yaml` is the final node's behaviour (targets straight to the PD, soft stop, limit
brake, no ramp) at the strong level's torque caps. `traj_test.py knee 0 -60 1.0` sends a smooth
(min-jerk) move like a policy would: peak speed = 1.875 * distance / time. Compare its lag with
kd / kp and its sag with gravity / kp.

## Try it (simulator, no robot)
The simulator now has a made-up leg with friction and gravity and prints the TRUE values when it
starts. Measure them back:

    cd ~/jp_ws/learning/sim && ./build.sh && ./run_sim.sh ~/jp_ws/state/move_strong.yaml
    # other terminal (same exports as always: ROS_DOMAIN_ID=77 ...)
    NOVA_READINGS=/tmp/readings python3 ~/jp_ws/tools/characterize.py --joints hip_yaw
    # restart the sim with move_policy.yaml, then:
    NOVA_READINGS=/tmp/readings python3 ~/jp_ws/tools/traj_test.py hip_yaw -40 40 0.6 --profile linear

Questions: which number did characterize get closest? Why is J a bit high? Why does hip yaw
overshoot with the linear profile and not with minjerk?
