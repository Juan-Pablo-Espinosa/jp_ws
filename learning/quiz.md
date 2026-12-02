# Quiz

Answer in your own words first, then check at the bottom.

1. Which computer decides whether a motor command is safe: the Jetson or the Pi? Why?
2. A new person wants to change the right knee's kp. Which file, and why must they not do it on
   their own?
3. What is the difference between `nova_motor_core` and `nova_control`? Why is the core ROS-free?
4. What is `state/` and why is it not in git?
5. Which file would you open first to find out why the robot went to DAMP yesterday?
6. A motor sends velocity raw 32768 for a velocity of "0". Why does the node read 0.0002?
7. In MIT mode, who computes the torque, the Pi or the motor? What exactly does the Pi send?
8. Why does the leadscrew use kp = 0 in MIT mode?
9. Name the 6 modes. Which transitions happen automatically, which only by an operator?
10. What is the difference between `passthrough` and `limited` targets, and who uses which?
11. Why is the tracking-error fault off for passthrough targets?
12. The right knee hangs 2 deg past its limit at boot. What does the node do at `enable`? And at 30 deg
    past the measured stop?
13. Why can't the node detect a leadscrew turned exactly one full turn while the power was off?
14. An e-stop press: what happens in the motors, on the CAN bus, and in the node? What did we see
    the CAN driver do once, and what is the only fix then?
15. Why must the node NOT add gravity compensation to the hip and knee?
16. How do you make sure a bench session can never run at full strength?
17. You changed `rampStep`. List the test steps, in order, before the real leg moves again.
18. Hip pitch follows a smooth 1 s move about 0.24 s late and ends 6 deg low at 80 deg. Bug or
    physics? Which two numbers predict it?
19. Why does the limit brake brake inside the MOTOR (velocity target + kd) instead of moving the
    Pi's target behind the joint?

---
Answers

1. The Pi. It is the last place before the motors, it runs at 200 Hz with real-time priority and it
   sees every motor; the policy can lag, crash or output nonsense.
2. `src/nova_control/config/nova_robot.yaml` (the `x-gains` blocks). The gains are the ones the
   policy was trained with; changing them on the robot breaks sim-to-real unless the policy is
   retrained with the same values.
3. Core: protocol, CAN, config, controller (all logic), no ROS. `nova_control`: the ROS node around
   it (threads, topics, services, files). ROS-free = unit-testable with simulated motors in
   milliseconds, and reusable (the ros2_control plugin uses the same core).
4. Per-machine runtime data: leadscrew turns, generated bench configs, black boxes, recordings.
   They describe THIS robot right now; committing them would mix up robots and histories.
5. The newest file in `state/blackbox/` (its name and first lines say the reason), then the node log.
6. 16-bit mapping of -15..15: 0 is between raw 32767 and 32768; 32768 decodes to +0.00023.
7. The motor, at kHz: torque = kp(pos - actual) + kd(vel - actual_vel) + tff. The Pi sends pos,
   vel, kp, kd, tff (and wrote the torque cap once at enable).
8. Its position spans 10+ turns but the MIT position field wraps at +-4pi; so the Pi closes the
   position loop and the motor only gets a speed (kd * (vel - actual) = a speed controller).
9. DISABLED, ENABLING, SOFT_START, STANDBY, ACTIVE, DAMP. Automatic: ENABLING -> SOFT_START ->
   STANDBY, any fault -> DAMP, all motors lost -> DISABLED. Operator only: enable, arm, disarm,
   damp, disable; DAMP is never left by itself.
10. passthrough: q* straight to the PD every tick (like the training) with a soft stop - the robot
    (`nova_robot.yaml`). limited: clamped + ramped - the bench configs from move.py/slow_test.
11. The policy deliberately asks for targets far from the position (to saturate torque, like in the
    sim); a big gap is normal, so that check would fire all the time. Runaways are still caught by
    over-speed, out-of-range and the soft stop.
12. 2 deg: accepted (within the slack), the soft start moves it slowly from where it is. 30 deg past
    the measured stop: refused - it means the zero, the range or the direction is wrong.
13. The motor only knows its angle within one turn; a full turn gives the same reading, so the
    saved turn count looks right. (A limit switch would catch it.)
14. Motors lose power -> no feedback. The bus loses all ACKs -> errors / bus-off; the kernel
    restarts it (restart-ms). The node: all motors lost -> DISABLED, waits for an operator. Once the
    mcp251xfd driver crashed (kernel Oops): nothing could be sent, `ip link down` hung -> reboot.
15. The sim's PD has no gravity compensation; the policy learned the sag and compensates itself.
    Adding it on the robot makes the real joints behave differently from the sim.
16. Always launch a `state/move_*.yaml` (full_strength: false). `nova_robot.yaml` has
    full_strength: true and the node refuses `enable` unless launched with allow_full_strength:=true.
17. colcon build + colcon test (add a unit test for the change) -> learning/sim + move.py /
    bench_check.py -> real leg on move_weak.yaml with bench_check.py -> medium -> strong. Keep the
    reports and compare with the previous ones.
18. Physics of the PD (the sim has it too, the policy learned it): lag ~ kd / kp = 18/75 = 0.24 s,
    sag = gravity / kp = 8 N m * sin(80 deg) / 75 = 0.105 rad = 6 deg.
19. A loop updated every 5 ms cannot be very stiff: on a light joint the Pi-side "wall" rang. The
    motor's own loop runs much faster, so stiff braking is stable there.
