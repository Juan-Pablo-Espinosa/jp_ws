# 1. The big picture

## What runs where
```
 Jetson (policy, 50 Hz)                       Raspberry Pi 5 (this workspace)
 ------------------------                     -----------------------------------------------
 observations -> neural net -> q* ----------> /nova/actions  (nova_msgs/Actions)
            ^                                     |
            |                                     v
 /nova/observations  <------------------- nova_control node  (ROS 2, C++)
 (200 Hz, joint pos/vel/torque, motors)           |  control thread: 200 Hz, real-time priority
                                                  |  - safety checks, state machine, PD targets
                                                  v
                                          SocketCAN can0 (right leg) / can1 (left leg), 1 Mbit/s
                                                  |
                                          8 RobStride motors per leg (MIT mode: the PD runs
                                          INSIDE each motor at kHz, from pos/vel/kp/kd/torque)
```
The policy never talks to motors. It sends joint targets; the Pi turns them into motor commands
200 times a second and is the ONLY place that decides whether something is safe.

## One leg
`id 9 hip pitch (RS04) · 10 hip roll (RS03) · 11 hip yaw (RS06) · 12 upper leadscrew (RS00) ·
13 knee (RS04) · 14 lower leadscrew (RS00) · 15/16 ankle (2x RS02 driving pitch + roll together)`.
Left leg = ids 1-8 on can1, same order.

## Every file (what it is, when you would touch it)
| path | what | touch it when |
|---|---|---|
| `src/nova_msgs/msg/Actions.msg` | policy -> Pi: names + positions | the interface changes |
| `src/nova_msgs/msg/Observation.msg`, `JointObservation.msg`, `MotorObservation.msg` | Pi -> policy | you need more data out |
| `src/nova_motor_core/include/.../protocol.hpp`, `src/protocol.cpp` | RobStride CAN frames: encode MIT commands, decode feedback, parameter read/write | almost never |
| `.../can_transport.hpp/.cpp` | SocketCAN socket, non-blocking send/recv, bus stats, TX-stuck detection | CAN problems |
| `.../config.hpp`, `src/config.cpp` | loads + VALIDATES `nova_robot.yaml`, calibration, leadscrew state | you add a config option |
| `.../controller.hpp`, `src/controller.cpp` | **the brain**: modes, safety checks, targets, PD commands, leadscrews, ankles | most real changes |
| `.../ankle.hpp`, `src/ankle.cpp` | ankle kinematics (2 motors <-> pitch/roll) | ankle work |
| `.../blackbox.hpp`, `src/blackbox.cpp` | flight recorder (last 4 s of everything, saved on a fault) | rarely |
| `src/nova_motor_core/test/` | `fake_bus.*` = simulated motors; `test_*.cpp` = 60+ unit tests | every change: add a test |
| `src/nova_control/src/nova_control_node.cpp` | the ROS 2 node: threads, topics, services, diagnostics, saving files | ROS interface changes |
| `src/nova_control/config/nova_robot.yaml` | **THE robot file**: buses, ids, directions, gains, limits, safety numbers | tuning, hardware changes |
| `src/nova_control/launch/`, `scripts/novactl`, `systemd/` | start it, command it, autostart | rarely |
| `src/nova_ros2_control/` | the same core as a ros2_control plugin (`NovaSystem`) | only if you use ros2_control |
| `calibration/calibration.yaml` | joint zeros (motor angle at joint 0) | after `novactl calibrate` |
| `state/` (not in git) | leadscrew turns, bench configs, black boxes, recordings | never by hand (tools exist) |
| `tools/*.py` | bench tools: read, move, test, trim | bench work |

## Key ideas you will meet everywhere
* **Joint space vs motor space.** The policy thinks in joint angles (sim convention). Motors
  have their own angle, zero and direction. `config + calibration` convert between them.
* **One config file, validated.** Every number lives in `nova_robot.yaml`; the node refuses to
  start with a clear message if anything is inconsistent.
* **The core is ROS-free.** `nova_motor_core` has no ROS in it, so it can be unit-tested with
  simulated motors in milliseconds. The ROS node is a thin shell around it.
* **Fail safe, not fail stiff.** Any doubt -> DAMP (motors resist motion but hold nothing) or
  off; never "keep going and hope".

Quiz: questions 1-5 in [quiz.md](quiz.md).
