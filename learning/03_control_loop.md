# 3. The control loop and the modes

## One tick (every 5 ms, `Controller::tick` in controller.cpp)
```
drain()          read every CAN frame that arrived (feedback, parameter replies)
stuck-bus check  report "CAN TX stuck" once per episode
updateLinks()    who is online / lost, enable sequences, revive
processRequests  operator commands (enable, arm, damp, ...) from the ROS thread
resolveFrames()  decide which motor turn each joint is on (after boot / reboot)
updateJoints()   motor angles -> joint angles (direction, zero, ankle kinematics)
safetyChecks()   every fault rule (lesson 5) -> DAMP
runMode()        what the current mode wants: soft start ramp, follow actions, ...
computeCommands  joint targets -> motor MIT commands (and leadscrew speed loop)
sendFrames()     one frame per motor on the bus
bookkeep/record  leadscrew turns to save, black box row, snapshot for ROS
```
The ROS node runs this in a real-time thread. The ROS side only exchanges data with it through
locked "inbox" / "snapshot" structures, so a slow ROS callback can never delay a tick.

## The modes (state machine)
```
            enable                all on          soft start done        arm
 DISABLED --------> ENABLING -------------> SOFT_START ------------> STANDBY <------> ACTIVE
    ^                                                                  disarm  (follows /nova/actions)
    |  disable (any mode)                        any FAULT / damp
    +------------------------------------------------------------------------------> DAMP
                                                       (leaves DAMP only by operator: enable / disable)
```
* **ENABLING**: write mode, CAN watchdog, torque cap (read back), enable each motor.
* **SOFT_START**: from where every joint IS (even outside its limits, if inside the measured
  range) to the default pose, no faster than 5.7 deg/s; homed leadscrews go to `default_mm`.
* **STANDBY**: hold the default pose; leadscrews still follow targets.
* **ACTIVE**: follow the policy. 100 ms without an action -> DAMP (the policy died).
* **DAMP**: kp = 0, only damping: the leg sinks slowly. Never re-arms by itself.

## Targets: two modes (`safety.policy_targets`)
* `passthrough` (the robot): q* from the policy goes straight to the motor PD every tick, exactly
  like the IsaacLab training (no clamp, no ramp; torque saturates at the cap). A **soft stop**
  fades out the part of q* beyond a joint limit as the joint gets within 0.1 rad of it.
* `limited` (bench configs): q* is clamped to the limits and moved by `rampStep()`: speed <=
  max_rate, acceleration <= max_accel, brakes in time, never past the goal. A smoothly moving
  target is still followed without lag (`goalVelocity()` estimates its speed).

## Why the joint sags (and why that is OK)
A PD is a spring: `torque = kp * error`. Holding 17 N*m with kp 75 needs 0.23 rad (13 deg) of
error. The sim has exactly the same sag, the policy learned with it. So the node must NOT add
"extra" correction (integral, gravity compensation): the real robot would then differ from the sim.

Exercise: `exercises/ex02_ramp.py` - write `rampStep` yourself and prove it never overshoots.
