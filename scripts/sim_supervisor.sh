#!/usr/bin/env bash
# End-to-end check of nova_supervisor WITHOUT hardware: the real controller in the simulator,
# the supervisor, a fake /nova/health (its level switched through a file) and an operator
# heartbeat. 8 scenarios: good inputs stay STANDBY; a lost heartbeat, a lasting health ERROR
# and a silent health monitor each force DAMP; re-enabling while a problem lasts is DAMPed again.
# Isolated: its own ROS domain (default 79, localhost only), temporary files only, no CAN.
#   scripts/sim_supervisor.sh       (after colcon build; check_all.sh --sim runs it)
REPO="$(cd "$(dirname "$0")/.." && pwd)"
INSTALL="${NOVA_INSTALL:-$REPO/install}"
source /opt/ros/jazzy/setup.bash
source "$INSTALL/setup.bash"
export ROS_DOMAIN_ID="${NOVA_SUP_DOMAIN:-79}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TMP="$(mktemp -d /tmp/nova_sup.XXXXXX)"
export NOVA_STATE="$TMP/state" NOVA_CONFIG="$REPO/src/nova_control/config/nova_robot.yaml" NOVA_NS=/nova
PIDS=()
FAILS=0

bg() { setsid "$@" > "$TMP/$(basename "$1").log" 2>&1 & PIDS+=($!); }
cleanup() {
  for p in "${PIDS[@]}"; do kill -TERM -"$p" 2>/dev/null; done
  sleep 1
  for p in "${PIDS[@]}"; do kill -KILL -"$p" 2>/dev/null; done
}
trap cleanup EXIT
mode() {
  timeout 5 ros2 topic echo --once /nova/observations nova_msgs/msg/Observation \
      --field controller_mode 2>/dev/null | grep -E '^[A-Z_]+$' | head -1
}
health() { echo "$1" > "$TMP/level"; }       # 0 OK, 2 ERROR, off = stop publishing
hb_on() { setsid ros2 topic pub -r 20 /operator/ok std_msgs/msg/Header "{frame_id: op}" > /dev/null 2>&1 & HB=$!; PIDS+=($HB); }
hb_off() { kill -TERM -"$HB" 2>/dev/null; }
enable() { timeout 10 ros2 service call /nova/control/enable std_srvs/srv/Trigger > /dev/null 2>&1; }
check() {
  local got; got="$(mode)"
  if [ "$got" == "$1" ]; then echo "  PASS  $2"; else echo "  FAIL  $2 (mode $got, want $1)"; FAILS=$((FAILS + 1)); fi
}

cat > "$TMP/fake_health.py" <<'EOF'
import sys
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticStatus
rclpy.init()
n = Node('fake_health')
p = n.create_publisher(DiagnosticStatus, '/nova/health', 10)
def tick():
    lv = open(sys.argv[1]).read().strip()
    if lv != 'off':
        p.publish(DiagnosticStatus(level=bytes([int(lv)]), name='fake', message='fake level ' + lv))
n.create_timer(0.25, tick)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
EOF

echo "== nova supervisor sim test (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, temp $TMP)"
python3 "$REPO/tools/move.py" make-config --leadscrews > "$TMP/make.log" 2>&1 || { echo "  FAIL  make-config"; exit 1; }
bg "$INSTALL/nova_sim/lib/nova_sim/nova_sim_node" --ros-args -r __node:=control -r __ns:=/nova \
   -p config_file:="$NOVA_STATE/move_policy.yaml"
sleep 5
health 0
bg python3 "$TMP/fake_health.py" "$TMP/level"
hb_on
sleep 2
# health_error_s 3: reading the mode takes ~1.5 s, so a 1 s debounce could not be checked
bg "$INSTALL/nova_control/lib/nova_control/nova_supervisor" --ros-args \
   -p heartbeats:="['/operator/ok:0.3']" -p health_error_s:=3.0
sleep 4

enable; sleep 5
check STANDBY "all inputs good: enable -> STANDBY, supervisor quiet"
hb_off; sleep 1.5
check DAMP "operator heartbeat stops -> DAMP"
enable; sleep 5
check DAMP "re-enable while the heartbeat is still missing -> DAMP again"
hb_on; sleep 1; enable; sleep 5
check STANDBY "heartbeat back: enable works again"
health 2; sleep 0.6
check STANDBY "health ERROR shorter than the debounce: not yet"
sleep 3
check DAMP "health ERROR longer than the debounce -> DAMP"
health 0; sleep 1; enable; sleep 5
check STANDBY "health OK again: enable works"
health off; sleep 3
check DAMP "health monitor silent > 2 s -> DAMP"

if [ "$FAILS" -eq 0 ]; then
  echo "== sim supervisor: ALL PASS"
  rm -rf "$TMP"
  exit 0
fi
echo "== sim supervisor: $FAILS FAILED (logs kept in $TMP)"
exit 1
