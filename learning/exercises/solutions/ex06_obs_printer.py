#!/usr/bin/env python3
"""SOLUTION of exercise 6: your first ROS 2 node for NOVA (lesson 6).

Write a node that subscribes to /nova/observations (nova_msgs/Observation, best-effort QoS) and,
twice a second, prints the robot mode and every VALID joint: revolute in degrees, leadscrews
(names ending in _prismatic) in mm, plus the effort.

Try it against the simulator (no hardware):
    terminal 1:  cd ~/jp_ws/learning/sim && ./run_sim.sh ~/jp_ws/state/move_medium.yaml
    terminal 2:  export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
                 source ~/jp_ws/install/setup.bash && python3 ex06_obs_printer.py
    terminal 3:  (same exports) python3 ~/jp_ws/tools/move.py      -> move things, watch terminal 2

Extra 1: also print, for each revolute joint, target - position in degrees (the PD error).
Extra 2: publish a sine wave on /nova/actions for right_hip_yaw (amplitude 0.1 rad, 0.5 Hz,
         50 Hz) - only against the SIMULATOR. Then look how move.py does the same safely.
"""
import math  # noqa: F401  (you will need it)

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: F401
from nova_msgs.msg import Observation  # noqa: F401


class Printer(Node):
    def __init__(self):
        super().__init__('obs_printer')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Observation, '/nova/observations', self.on_obs, qos)
        self.create_timer(0.5, self.show)
        self.latest = None

    def on_obs(self, msg):
        if msg.source == 'motors':   # the sensors node publishes on the same topic
            self.latest = msg

    def show(self):
        m = self.latest
        if m is None:
            print('no observations yet (simulator running? same ROS_DOMAIN_ID?)')
            return
        print('mode %s' % m.controller_mode)
        for j in m.joints:
            if not j.valid:
                continue
            if j.name.endswith('_prismatic'):
                print('  %-26s %8.2f mm   effort %6.2f' % (j.name, j.position, j.effort))
            else:
                err = math.degrees(j.target - j.position) if math.isfinite(j.target) else float('nan')
                print('  %-26s %8.1f deg  effort %6.2f  PD error %6.1f deg'
                      % (j.name, math.degrees(j.position), j.effort, err))


def main():
    rclpy.init()
    node = Printer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
