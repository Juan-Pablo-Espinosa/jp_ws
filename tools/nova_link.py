"""Shared plumbing for the scripted bench tools (characterize.py, traj_test.py).

Link(...) connects to the running node: latest observation, a 50 Hz action publisher (like the
policy), the enable/arm/damp/disable services, the config the node runs (matched by hash), a
recorder, and the safe shutdown (support the leg -> damp -> disable). It refuses the full-strength
robot config unless allowed: bench tools run against configs from  tools/move.py make-config.
"""
import importlib.machinery
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
mv = importlib.machinery.SourceFileLoader('move_tool', os.path.join(HERE, 'move.py')).load_module()
OUT = os.environ.get('NOVA_READINGS', os.path.join(mv.STATE, 'readings'))


class Link:
    def __init__(self, name, allow_main=False):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from nova_msgs.msg import Actions, Observation
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_srvs.srv import Trigger
        import yaml

        self._Actions, self._Trigger = Actions, Trigger
        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.rclpy = rclpy
        self.node = Node(name)
        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.lock = threading.Lock()
        self.st = {'t': 0.0, 'mode': '?', 'event': '', 'joints': {}, 'events': [], 'hash': ''}
        self.rec = []                 # (t_monotonic, name, pos, vel, effort, target) while recording
        self.recording = threading.Event()
        self.cmd = {}
        self.sending = threading.Event()
        self.closing = threading.Event()

        def on_obs(msg):
            if msg.source != 'motors':
                return
            now = time.monotonic()   # arrival time (the simulator sends no stamps; jitter ~1 ms)
            with self.lock:
                self.st['t'] = now
                if msg.last_event != self.st['event'] and msg.last_event:
                    self.st['events'].append(msg.last_event)
                self.st['mode'], self.st['event'] = msg.controller_mode, msg.last_event
                self.st['joints'] = {j.name: (j.position, j.effort, j.target, j.valid, j.velocity)
                                     for j in msg.joints}
                if self.recording.is_set():
                    for j in msg.joints:
                        self.rec.append((now, j.name, j.position, j.velocity, j.effort, j.target))

        def on_diag(msg):
            for d in msg.status:
                if d.name != mv.diag_name():   # another instance (upper / lower body)
                    continue
                for kv in d.values:
                    if kv.key == 'config_hash':
                        self.st['hash'] = kv.value

        self.node.create_subscription(Observation, mv.topic('observations'), on_obs, be)
        self.node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 10)
        self.pub = self.node.create_publisher(Actions, mv.topic('actions'), be)
        self.cli = {n: self.node.create_client(Trigger, mv.topic('control/') + n)
                    for n in ('enable', 'arm', 'damp', 'disable')}
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self._spin, daemon=True).start()
        threading.Thread(target=self._publisher, daemon=True).start()

        end = time.monotonic() + 5
        while time.monotonic() < end and not (self.st['hash'] and self.snap()[0]):
            time.sleep(0.05)
        if not self.snap()[0]:
            self.close()
            sys.exit('no %s: is the node running? (instance: NOVA_NS=%s)' % (mv.topic('observations'), mv.NS))
        self.config = mv.find_config(self.st['hash'])
        if not self.config:
            self.close()
            sys.exit('the node runs an unknown config: run  tools/move.py make-config  and launch one of state/move_*.yaml')
        if self.config == mv.MAIN and not allow_main:
            self.close()
            sys.exit('the node runs the FULL-STRENGTH robot config. Bench tools need a bench config:\n'
                     '  ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_strong.yaml')
        if self.config != mv.MAIN and os.path.getmtime(mv.MAIN) > os.path.getmtime(self.config):
            self.close()
            sys.exit('nova_robot.yaml changed after %s was made: run move.py make-config again' % os.path.basename(self.config))
        self.limits = mv.joint_limits(self.config)   # {joint: (lo, hi, max_rate)}
        with open(self.config) as f:
            self.cfg = yaml.safe_load(f)
        with open(mv.MAIN) as f:
            self.main_cfg = yaml.safe_load(f)

    # ------------------------------------------------------------------ plumbing
    def _spin(self):
        while not self.closing.is_set():
            self.ex.spin_once(timeout_sec=0.05)

    def _publisher(self):           # 50 Hz, like the policy
        while not self.closing.is_set():
            time.sleep(0.02)
            if self.sending.is_set():
                with self.lock:
                    names, pos = list(self.cmd), [float(self.cmd[n]) for n in self.cmd]
                m = self._Actions()
                m.header.stamp = self.node.get_clock().now().to_msg()
                m.name, m.position = names, pos
                self.pub.publish(m)

    def call(self, name):
        if not self.cli[name].wait_for_service(timeout_sec=3):
            return False, name + ': service not available'
        f = self.cli[name].call_async(self._Trigger.Request())
        end = time.monotonic() + 5
        while not f.done() and time.monotonic() < end:
            time.sleep(0.01)
        return (f.result().success, f.result().message) if f.done() else (False, name + ': no answer')

    def snap(self):
        with self.lock:
            return self.st['t'], self.st['mode'], self.st['event'], dict(self.st['joints'])

    def events(self, clear=False):
        with self.lock:
            e = list(self.st['events'])
            if clear:
                self.st['events'].clear()
        return e

    def wait_mode(self, modes, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            t, mode, *_ = self.snap()
            if time.monotonic() - t < 0.3 and mode in modes:
                return mode
            time.sleep(0.02)
        return self.snap()[1]

    def set(self, targets):
        with self.lock:
            self.cmd.update(targets)

    # ------------------------------------------------------------------ config facts
    def caps(self):
        """{motor/joint name: torque cap N*m in the RUNNING config}"""
        return {n: m['torque_limit'] for n, m in self.cfg['motors'].items()}

    def full_caps(self):
        """{name: torque cap in nova_robot.yaml} (what the real robot will have)"""
        return {n: m['torque_limit'] for n, m in self.main_cfg['motors'].items()}

    def joint_param(self, name, key, default=None, main=False):
        m = (self.main_cfg if main else self.cfg)['motors'].get(name, {})
        return (m.get('joint') or m.get('prismatic') or {}).get(key, default)

    def powered(self, picks=''):
        js = self.snap()[3]
        picks = [p for p in picks.split(',') if p]
        sel = [n for n in self.limits if n in js and js[n][3] and (not picks or any(p in n for p in picks))]
        return [n for n in sel if not mv.is_screw(n)], [n for n in sel if mv.is_screw(n)]

    # ------------------------------------------------------------------ lifecycle
    def start(self, joints):
        """DISABLED/STANDBY -> ACTIVE holding the current targets of `joints`."""
        t, mode, ev, js = self.snap()
        if mode not in ('DISABLED', 'STANDBY'):
            sys.exit('node is in %s: run  novactl disable  first' % mode)
        if mode == 'DISABLED':
            ok, text = self.call('enable')
            print(text)
            if not ok or self.wait_mode(('STANDBY', 'DAMP', 'DISABLED'), 180) != 'STANDBY':
                sys.exit('did not reach STANDBY: %s' % self.snap()[2])
        js = self.snap()[3]
        # ALWAYS hold every powered revolute joint too: only revolute targets refresh the node's
        # action watchdog (bench 2026-12-02: `characterize --joints prismatic` sent only the
        # leadscrews -> DAMP after 150 ms).
        joints = list(joints) + [n for n in self.powered()[0] if n not in joints]
        self.set({n: js[n][2] if math.isfinite(js[n][2]) else mv.DEFAULTS.get(n, 0.0) for n in joints})
        self.sending.set()
        ok, text = self.call('arm')
        if not ok or self.wait_mode(('ACTIVE',), 3) != 'ACTIVE':
            sys.exit('not ACTIVE: %s' % text)

    def finish(self):
        if self.snap()[1] in ('ACTIVE', 'STANDBY', 'DAMP'):
            try:
                input('\nSUPPORT THE LEG, then press Enter: motors go soft, then off...')
            except (KeyboardInterrupt, EOFError):
                pass
            print(self.call('damp')[1])
            self.sending.clear()
            time.sleep(0.5)
            print(self.call('disable')[1])

    def close(self):
        self.closing.set()
        time.sleep(0.1)
        try:
            self.node.destroy_node()
        finally:
            self.rclpy.try_shutdown()
