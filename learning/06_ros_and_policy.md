# 6. ROS 2 interface, the policy, ros2_control

## Topics and services (node `/nova/control`)
| | name | type | notes |
|---|---|---|---|
| in | `/nova/actions` | `nova_msgs/Actions` | name[] + position[]; rad (revolute), mm (leadscrews); any subset |
| out | `/nova/observations` | `nova_msgs/Observation` | 200 Hz, stamped at measurement; joints in `observation_order` + raw motors + mode |
| out | `/joint_states` | `sensor_msgs/JointState` | for RViz (prismatic in metres) |
| out | `/diagnostics` | | 1 Hz: loop timing, buses, motors, `config_hash`, latency |
| srv | `/nova/control/{enable,arm,disarm,damp,disable,estop,clear_estop,clear_faults,blackbox}` | `std_srvs/Trigger` | `novactl <name>` |
| srv | `/nova/control/{calibrate_zero,prismatic_set_zero}` | `nova_msgs/JointNames` | |

QoS: actions best-effort (accept anything), observations reliable depth 1.

## What the policy side must do
* q* = default + 0.25 * action, in `observation_order`, published at 50 Hz.
* Copy the observation's `header.stamp` into the action's `header.stamp`: the node then measures
  observation -> action latency (budget 20 ms) on its own clock.
* Leadscrew targets in mm, same 0 as the sim, at most 85 (hardware).
* IMU, base velocity, commands come from elsewhere (sensors node / Jetson).

## Plain node or ros2_control?
Both exist and share the same core, config and safety. `ros2_control` helps when the controller
runs in the same process as the hardware (e.g. the policy as a controller plugin on the Pi) or when
you want its standard controllers. Here the policy runs on the Jetson, so the network hop exists
either way; the plain node is simpler. Switching is a launch-file change.

## Threads in the node (`nova_control_node.cpp`)
* control thread: real-time priority, runs `tick()` every 5 ms, never blocks on ROS.
* publish thread: takes the latest snapshot, publishes observations, logs events, saves the
  leadscrew file.
* black-box thread: writes CSVs when the core froze a capture.
* ROS executor (2 threads): action subscriber and services.

## One library, many limbs: namespaces
The node's topic names are RELATIVE: started in namespace `/nova` (the default, the lower body)
it uses `/nova/actions`, `/nova/observations`, `/nova/control/enable`; the upper body runs the
same node on its own Pi with `namespace:=/nova/upper` -> `/nova/upper/actions` ... Nothing in the
code knows "leg" or "arm": the config file decides which motors, the namespace keeps instances
apart on one network, and the tools follow `NOVA_NS` / `NOVA_CONFIG` / `NOVA_STATE`.
Try it: `ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/src/nova_control/config/upper_body.example.yaml namespace:=/nova/upper`
and `ros2 topic list` (domain 77!). Question: why do the arm CAN ids start at 17?

Exercise: `ex06_obs_printer.py` - a tiny ROS 2 node that prints the joints in degrees, run against
the simulator. Extra: make it take the namespace from `NOVA_NS`.
