#!/usr/bin/env python3
"""Fake IMU for testing fall detection WITHOUT the real IMU (TASKS R2).

Publishes /nova/observations with source "sensors" (like the future nova_sensors node) at 200 Hz,
with the base tilt following a scenario. The node (or the simulator) DAMPs when the tilt stays
above safety.fall.max_tilt_deg (60) for hold_s (0.1 s).

    python3 tools/fake_imu.py fall            # upright 2 s, tips over to 90 deg -> DAMP
    python3 tools/fake_imu.py lean            # 0 -> 50 deg -> 0, slowly: must NOT DAMP
    python3 tools/fake_imu.py --list          # every scenario and what it should do

Arguments
    scenario         still | lean | spike | invalid | fall | getup   (default still)
    --tilt DEG       for 'still': hold this tilt (e.g. --tilt 70 -> DAMP after 0.1 s)
    --accel-only     no orientation, only the accelerometer (like an IMU without fusion)
    --duration S     how long to publish (default: the scenario's own length)
    --real           allow it on the real robot's ROS domain (see below)

Needs: the node or the simulator running (any config). Simulator: export ROS_DOMAIN_ID=77
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST first. On the REAL robot (domain 0) it refuses unless
--real: a fake tilt DAMPs the real leg (safe, the leg is supported on the stand) and must never
run next to a real IMU node. Prints the controller mode at the end.
"""
import argparse
import math
import os
import sys
import time

RATE = 200.0

# name: (length s, what should happen, description)
SCENARIOS = {
    'still':   (3.0, 'no DAMP (unless --tilt > 60)', 'constant tilt (--tilt, default 0)'),
    'lean':    (6.0, 'no DAMP', '0 -> 50 deg over 2 s, hold 2 s, back up'),
    'spike':   (3.0, 'no DAMP', '80 deg for 60 ms (a kick or an impact), then upright'),
    'invalid': (3.0, 'no DAMP', '90 deg but imu_valid = false (a broken IMU decides nothing)'),
    'fall':    (5.0, 'DAMP', 'upright 2 s, tips forward to 90 deg in 0.4 s, lies there'),
    'getup':   (4.0, 'no DAMP (re-arms after 1 s upright)', '90 deg -> upright in 1 s, stays up'),
}


def profile(scenario, t, tilt=0.0):
    """(tilt_deg, valid) at time t [s] of the scenario."""
    if scenario == 'still':
        return tilt, True
    if scenario == 'lean':
        if t < 2.0:
            return 50.0 * t / 2.0, True
        if t < 4.0:
            return 50.0, True
        return max(0.0, 50.0 * (1.0 - (t - 4.0) / 2.0)), True
    if scenario == 'spike':
        return (80.0 if 1.0 <= t < 1.06 else 0.0), True
    if scenario == 'invalid':
        return 90.0, False
    if scenario == 'fall':
        if t < 2.0:
            return 0.0, True
        return min(90.0, 90.0 * (t - 2.0) / 0.4), True
    if scenario == 'getup':
        return max(0.0, 90.0 * (1.0 - t / 1.0)), True
    raise ValueError('unknown scenario %r (choose: %s)' % (scenario, ', '.join(SCENARIOS)))


def imu_fields(tilt_deg, accel_only=False):
    """Orientation (w, x, y, z), covariance[0] and acceleration for a forward pitch of tilt_deg."""
    r = math.radians(tilt_deg)
    acc = (-9.81 * math.sin(r), 0.0, 9.81 * math.cos(r))
    if accel_only:
        return (1.0, 0.0, 0.0, 0.0), -1.0, acc       # -1 = no orientation (ROS convention)
    return (math.cos(r / 2), 0.0, math.sin(r / 2), 0.0), 0.0, acc


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scenario', nargs='?', default='still', choices=list(SCENARIOS))
    ap.add_argument('--tilt', type=float, default=0.0)
    ap.add_argument('--accel-only', action='store_true')
    ap.add_argument('--duration', type=float, default=None)
    ap.add_argument('--real', action='store_true')
    ap.add_argument('--list', action='store_true')
    a = ap.parse_args()
    if a.list:
        for n, (dur, want, what) in SCENARIOS.items():
            print('  %-8s %4.1f s  %-38s -> %s' % (n, dur, what, want))
        return
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0') and not a.real:
        sys.exit('ROS_DOMAIN_ID is 0 = the real robot. For the simulator: export ROS_DOMAIN_ID=77 '
                 'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST. On the robot add --real (it will DAMP the leg).')

    import rclpy
    from nova_msgs.msg import Observation
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = Node('fake_imu')
    ns = os.environ.get('NOVA_NS', '/nova').rstrip('/')
    pub = node.create_publisher(Observation, ns + '/observations', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST))
    last = {'mode': '?', 'event': ''}

    def on_obs(m):
        if m.source == 'motors':
            last['mode'], last['event'] = m.controller_mode, m.last_event
    node.create_subscription(Observation, ns + '/observations', on_obs, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST))

    dur = a.duration if a.duration is not None else SCENARIOS[a.scenario][0]
    print('fake IMU: %s%s for %.1f s on %s/observations (expect: %s)' % (
        a.scenario, ' (accelerometer only)' if a.accel_only else '', dur, ns, SCENARIOS[a.scenario][1]))
    time.sleep(0.5)                       # discovery
    t0 = time.monotonic()
    k, shown = 0, -1
    try:
        while True:
            t = time.monotonic() - t0
            if t >= dur:
                break
            tilt, valid = profile(a.scenario, t, a.tilt)
            q, cov0, acc = imu_fields(tilt, a.accel_only)
            m = Observation()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = 'base'
            m.source = 'sensors'
            m.seq = k
            m.imu_valid = valid
            m.imu.header = m.header
            m.imu.orientation.w, m.imu.orientation.x, m.imu.orientation.y, m.imu.orientation.z = q
            m.imu.orientation_covariance[0] = cov0
            m.imu.linear_acceleration.x, m.imu.linear_acceleration.y, m.imu.linear_acceleration.z = acc
            pub.publish(m)
            rclpy.spin_once(node, timeout_sec=0)
            if int(t * 2) != shown:
                shown = int(t * 2)
                print('  t=%4.1f s  tilt %5.1f deg%s  controller %s' % (
                    t, tilt, '' if valid else ' (INVALID)', last['mode']), flush=True)
            k += 1
            time.sleep(max(0.0, t0 + k / RATE - time.monotonic()))
        end = time.monotonic() + 0.5
        while time.monotonic() < end:      # let the controller's answer arrive
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    print('controller: %s%s' % (last['mode'], ('  (last event: %s)' % last['event']) if last['event'] else ''))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
