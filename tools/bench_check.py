#!/usr/bin/env python3
"""Safe, repeatable hardware check: small moves, measured, PASS / FAIL.

Needs the node running with a BENCH config (tools/move.py make-config [--leadscrews]):
    ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml
    python3 ~/jp_ws/tools/bench_check.py [--amp 5] [--screw-mm 10] [--joints hip_yaw,knee]

What it does, one joint at a time (you press Enter before each joint, anything else = stop):
  revolute: default pose -> +amp -> default -> -amp -> default   (amp in deg, max 15)
  leadscrews (both together): 0 -> screw-mm -> 0
Every move is measured from the 200 Hz observations:
  overshoot  how far it went PAST the target         (fail > max(1 deg, 25 % of the step); screw > 0.3 mm)
  final err  where it settled vs the target          (fail > 3 deg / 0.5 mm; sag under gravity shows here)
  settle     time until it stays within 1 deg / 0.3 mm
  torque     peak |torque| as % of the motor's cap   (fail >= 90 % for joints; leadscrews: info only)
  faults     any node fault / leadscrew warning     (fail)
Report + raw data: ~/jp_ws/state/readings/bench_<time>/ (report.txt, <test>.csv).

Leg supported, e-stop in hand. If the script dies, the node goes to DAMP after 150 ms.
"""
import argparse
import csv
import datetime
import importlib.machinery
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
mv = importlib.machinery.SourceFileLoader('move_tool', os.path.join(HERE, 'move.py')).load_module()
OUT = os.environ.get('NOVA_READINGS', os.path.join(mv.STATE, 'readings'))


def analyse(samples, start, goal, is_screw, cap):
    """samples: [(t, pos, effort)] from the moment the new target was sent."""
    step = goal - start
    s = 1.0 if step >= 0 else -1.0
    over = max([0.0] + [s * (p - goal) for _, p, _ in samples])
    tail = [p for t, p, _ in samples if t > samples[-1][0] - 0.3]
    final = abs(sum(tail) / len(tail) - goal) if tail else float('nan')
    band = 0.3 if is_screw else math.radians(1.0)
    settle = float('nan')
    for i, (t, p, _) in enumerate(samples):
        if all(abs(q - goal) <= band for _, q, _ in samples[i:]):
            settle = t
            break
    peak = max([0.0] + [abs(e) for _, _, e in samples if math.isfinite(e)])
    if is_screw:
        lim_over, lim_final = 0.3, 0.5
    else:
        lim_over, lim_final = max(math.radians(1.0), 0.25 * abs(step)), math.radians(3.0)
    problems = []
    if over > lim_over:
        problems.append('overshoot')
    if not final <= lim_final:
        problems.append('final error')
    if cap and peak >= 0.9 * cap and not is_screw:   # a leadscrew's speed loop pushes AT its cap
        problems.append('at torque cap')                 # while it accelerates: normal there
    return dict(over=over, final=final, settle=settle, peak=peak, pct=100 * peak / cap if cap else float('nan'),
                problems=problems)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--amp', type=float, default=5.0, help='revolute step, deg (max 15)')
    ap.add_argument('--screw-mm', type=float, default=10.0, help='leadscrew move, mm (max 30)')
    ap.add_argument('--hold', type=float, default=2.5, help='seconds measured per move')
    ap.add_argument('--joints', default='', help='only these (comma list, parts of names); default all powered')
    a = ap.parse_args()
    if not 0.5 <= a.amp <= 15 or not 1 <= a.screw_mm <= 30:
        sys.exit('--amp must be 0.5..15 deg and --screw-mm 1..30 mm')

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from nova_msgs.msg import Actions, Observation
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_srvs.srv import Trigger
    import yaml

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = Node('nova_bench_check')
    be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    lock = threading.Lock()
    st = {'t': 0.0, 'mode': '?', 'event': '', 'joints': {}, 'events': []}
    rec = []          # (t, name, pos, effort) while recording
    recording = threading.Event()

    def on_obs(msg):
        if msg.source != 'motors':
            return
        now = time.monotonic()
        with lock:
            st['t'] = now
            if msg.last_event != st['event'] and st['event']:
                st['events'].append(msg.last_event)
            st['mode'], st['event'] = msg.controller_mode, msg.last_event
            st['joints'] = {j.name: (j.position, j.effort, j.target, j.valid) for j in msg.joints}
            if recording.is_set():
                for j in msg.joints:
                    rec.append((now, j.name, j.position, j.effort))

    def on_diag(msg):
        for d in msg.status:
            if d.name != mv.diag_name():
                continue
            for kv in d.values:
                if kv.key == 'config_hash':
                    st['hash'] = kv.value

    node.create_subscription(Observation, mv.topic('observations'), on_obs, be)
    node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 10)
    pub = node.create_publisher(Actions, mv.topic('actions'), be)
    cli = {n: node.create_client(Trigger, mv.topic('control/') + n) for n in ('enable', 'arm', 'damp', 'disable')}
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    closing = threading.Event()
    def spin():
        while not closing.is_set():
            ex.spin_once(timeout_sec=0.05)
    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()
    cmd = {}
    sending = threading.Event()

    def publisher():
        while not closing.is_set():
            time.sleep(0.02)
            if sending.is_set():
                with lock:
                    names, pos = list(cmd), [float(cmd[n]) for n in cmd]
                m = Actions()
                m.header.stamp = node.get_clock().now().to_msg()
                m.name, m.position = names, pos
                pub.publish(m)
    threading.Thread(target=publisher, daemon=True).start()

    def call(name):
        if not cli[name].wait_for_service(timeout_sec=3):
            return False, name + ': service not available'
        f = cli[name].call_async(Trigger.Request())
        end = time.monotonic() + 5
        while not f.done() and time.monotonic() < end:
            time.sleep(0.01)
        return (f.result().success, f.result().message) if f.done() else (False, name + ': no answer')

    def snap():
        with lock:
            return st['t'], st['mode'], st['event'], dict(st['joints'])

    def wait_mode(modes, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            t, mode, *_ = snap()
            if time.monotonic() - t < 0.3 and mode in modes:
                return mode
            time.sleep(0.02)
        return snap()[1]

    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    outdir = os.path.join(OUT, 'bench_' + stamp)
    results = []
    try:
        end = time.monotonic() + 5
        while time.monotonic() < end and not ('hash' in st and snap()[0]):
            time.sleep(0.05)
        if not snap()[0]:
            sys.exit('no /nova/observations: is the node running?')
        cfg = mv.find_config(st.get('hash', ''))
        if not cfg or cfg == mv.MAIN:
            sys.exit('the node must run a BENCH config from  tools/move.py make-config  (it runs %s)' % (cfg or 'an unknown config'))
        if os.path.getmtime(mv.MAIN) > os.path.getmtime(cfg):
            sys.exit('nova_robot.yaml changed after %s was made: run move.py make-config again' % os.path.basename(cfg))
        if mv.is_passthrough(cfg):
            sys.exit('%s has no target ramp: bench_check\'s steps would hit the PD as steps. Use weak/medium/strong.'
                     % os.path.basename(cfg))
        limits = mv.joint_limits(cfg)
        with open(cfg) as f:
            caps = {n: m['torque_limit'] for n, m in yaml.safe_load(f)['motors'].items()}
        t, mode, ev, js = snap()
        if mode not in ('DISABLED', 'STANDBY'):
            sys.exit('node is in %s: run  novactl disable  first' % mode)
        picks = [p for p in a.joints.split(',') if p]
        rot = [n for n in limits if not mv.is_screw(n) and n in js and js[n][3] and (not picks or any(p in n for p in picks))]
        screws = [n for n in limits if mv.is_screw(n) and n in js and js[n][3] and (not picks or any(p in n for p in picks))]
        print('config %s\nwill test: %s%s' % (os.path.basename(cfg), ', '.join(rot) or '-',
                                              (' + leadscrews ' + ', '.join(screws)) if screws else ''))
        print('moves: +-%.1f deg around the default pose, leadscrews 0 -> %.0f -> 0 mm' % (a.amp, a.screw_mm))
        if input('Leg supported, e-stop in hand. Type  yes  to start: ').strip() != 'yes':
            sys.exit('not started')
        if mode == 'DISABLED':
            ok, text = call('enable')
            print(text)
            if not ok or wait_mode(('STANDBY', 'DAMP', 'DISABLED'), 180) != 'STANDBY':
                sys.exit('did not reach STANDBY: %s' % snap()[2])
        js = snap()[3]
        with lock:
            for n in rot + screws:
                cmd[n] = js[n][2] if math.isfinite(js[n][2]) else mv.DEFAULTS.get(n, 0.0)
        sending.set()
        ok, text = call('arm')
        if not ok or wait_mode(('ACTIVE',), 3) != 'ACTIVE':
            sys.exit('not ACTIVE: %s' % text)
        os.makedirs(outdir, exist_ok=True)

        def move(names, goal_of, label, is_screw):
            js0 = snap()[3]
            starts = {n: js0[n][0] for n in names}
            with lock:
                st['events'].clear()
                rec.clear()
            recording.set()
            t0 = time.monotonic()
            with lock:
                for n in names:
                    cmd[n] = goal_of[n]
            hold = a.hold
            if is_screw:   # travel time at the level's speed + the slow last 3 mm (2 mm/s) + margin
                dist = max(abs(goal_of[n] - starts[n]) for n in names)
                hold = max(a.hold, dist / min(limits[n][2] for n in names) + 3.0 / 2.0 + 1.5)
            while time.monotonic() - t0 < hold:
                if snap()[1] != 'ACTIVE':
                    break
                time.sleep(0.02)
            recording.clear()
            with lock:
                data = list(rec)
                events = list(st['events'])
            with open(os.path.join(outdir, label + '.csv'), 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t', 'joint', 'position', 'effort'])
                for r in data:
                    w.writerow(['%.4f' % (r[0] - t0), r[1], r[2], r[3]])
            mode = snap()[1]
            for n in names:
                smp = [(r[0] - t0, r[2], r[3]) for r in data if r[1] == n and math.isfinite(r[2])]
                res = analyse(smp, starts[n], goal_of[n], is_screw, caps.get(n)) if smp else dict(problems=['no data'])
                bad = [e for e in events if 'FAULT' in e or 'jammed' in e or 'overloaded' in e]
                if mode != 'ACTIVE' or bad:
                    res['problems'] = res.get('problems', []) + ['fault: ' + (bad[0] if bad else snap()[2])]
                res.update(test=label, joint=n, step=goal_of[n] - starts[n], is_screw=is_screw)
                results.append(res)
                u, k = ('mm', 1.0) if is_screw else ('deg', 180 / math.pi)
                print('  %-34s step %+6.1f %s  overshoot %5.2f  final err %5.2f  settle %4.2f s  torque %5.1f%% cap  %s'
                      % (label + ' ' + n.replace('right_', '').replace('left_', ''), res.get('step', 0) * k, u,
                         res.get('over', float('nan')) * k, res.get('final', float('nan')) * k,
                         res.get('settle', float('nan')), res.get('pct', float('nan')),
                         'PASS' if not res['problems'] else 'FAIL: ' + ', '.join(res['problems'])))
            return mode == 'ACTIVE'

        alive = True
        for n in rot:
            if not alive:
                break
            if input('\n[%s] Enter = test it, anything else = stop: ' % n).strip():
                break
            base = cmd[n]
            amp = math.radians(a.amp)
            lo, hi, _ = limits[n]
            for i, tgt in enumerate((base + amp, base, base - amp, base)):
                tgt = min(max(tgt, lo), hi)
                alive = move([n], {n: tgt}, '%s_%d' % (n, i), False)
                if not alive:
                    break
        if alive and screws and not input('\n[leadscrews] Enter = test them, anything else = stop: ').strip():
            base = {n: cmd[n] for n in screws}
            for i, mm in enumerate((a.screw_mm, 0.0)):
                goals = {n: min(max(base[n] + mm, limits[n][0]), limits[n][1]) for n in screws}
                alive = move(screws, goals, 'leadscrews_%d' % i, True)
                if not alive:
                    break
    except (KeyboardInterrupt, EOFError):
        print('\nstopped')
    finally:
        if snap()[1] in ('ACTIVE', 'STANDBY', 'DAMP'):
            try:
                input('\nSUPPORT THE LEG, then press Enter: motors go soft, then off...')
            except (KeyboardInterrupt, EOFError):
                pass
            print(call('damp')[1])
            sending.clear()
            time.sleep(0.5)
            print(call('disable')[1])
        closing.set()
        spinner.join()
        node.destroy_node()
        rclpy.try_shutdown()
        if results:
            os.makedirs(outdir, exist_ok=True)
            fails = [r for r in results if r['problems']]
            with open(os.path.join(outdir, 'report.txt'), 'w') as f:
                f.write('bench_check %s  config %s\n' % (stamp, os.path.basename(cfg)))
                for r in results:
                    k = 1.0 if r['is_screw'] else 180 / math.pi
                    f.write('%-28s %-26s step %+7.2f overshoot %6.3f final %6.3f settle %5.2f torque %5.1f%%  %s\n'
                            % (r['test'], r['joint'], r['step'] * k, r.get('over', float('nan')) * k,
                               r.get('final', float('nan')) * k, r.get('settle', float('nan')),
                               r.get('pct', float('nan')), 'PASS' if not r['problems'] else 'FAIL ' + '; '.join(r['problems'])))
                f.write('\n%s: %d of %d moves passed\n' % ('ALL PASS' if not fails else 'FAILURES', len(results) - len(fails), len(results)))
            print('\n%s: %d of %d moves passed. Report: %s/report.txt'
                  % ('ALL PASS' if not fails else 'FAILURES', len(results) - len(fails), len(results), outdir))


if __name__ == '__main__':
    main()
