#!/usr/bin/env bash
# End-to-end check WITHOUT hardware: the real controller in the simulator + the real bench tools.
#   1. lower body, strong level:   bench_check on the knee and hip yaw          -> ALL PASS
#   2. lower body, policy level:   traj_test knee -5 -> -60 deg in 1 s          -> PASS (no overshoot/fault)
#   3. upper-body EXAMPLE config:  namespace /nova/upper, bench_check on an arm -> ALL PASS
# Isolated: its own ROS domain (default 78, localhost only), its own temporary state folder. It
# never reads or writes ~/jp_ws/state and never opens a CAN interface. ~3 minutes.
#   scripts/sim_smoke.sh            (after colcon build; CI runs it too)
# (no `set -u`: the ROS setup scripts use unset variables)
REPO="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
INSTALL="${NOVA_INSTALL:-$REPO/install}"
source "$INSTALL/setup.bash"
export ROS_DOMAIN_ID="${NOVA_SMOKE_DOMAIN:-78}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TMP="$(mktemp -d /tmp/nova_smoke.XXXXXX)"
export NOVA_STATE="$TMP/state" NOVA_READINGS="$TMP/readings"
LOWER="$REPO/src/nova_control/config/nova_robot.yaml"
UPPER="$REPO/src/nova_control/config/upper_body.example.yaml"
FAILS=0
SIM_PID=""

start_sim() {   # config namespace
  # the node itself (not `ros2 launch`): $! is then the simulator, so stop_sim really stops it
  "$INSTALL/nova_sim/lib/nova_sim/nova_sim_node" --ros-args -r __node:=control -r __ns:="$2" \
      -p config_file:="$1" > "$TMP/sim_$3.log" 2>&1 &
  SIM_PID=$!
  sleep 6
}
stop_sim() {
  # SIGTERM: background jobs of a non-interactive shell ignore SIGINT
  [ -n "$SIM_PID" ] && kill -TERM "$SIM_PID" 2>/dev/null
  for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$SIM_PID" 2>/dev/null || break; sleep 0.5; done
  [ -n "$SIM_PID" ] && kill -KILL "$SIM_PID" 2>/dev/null
  wait "$SIM_PID" 2>/dev/null
  SIM_PID=""
  sleep 1
}
answers() {     # "yes", then Enter forever (each prompt takes one line)
  echo yes
  while sleep 1; do echo; done
}
check() {       # name logfile pattern-that-must-appear [pattern-that-must-not]
  if grep -q "$3" "$2" && { [ -z "${4:-}" ] || ! grep -q "$4" "$2"; }; then
    echo "  PASS  $1"
  else
    echo "  FAIL  $1   (log: $2)"
    FAILS=$((FAILS + 1))
  fi
}
trap 'stop_sim' EXIT

echo "== nova sim smoke test (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, temp $TMP)"
export NOVA_CONFIG="$LOWER" NOVA_NS=/nova
python3 "$REPO/tools/move.py" make-config --leadscrews > "$TMP/make_lower.log" 2>&1 || { echo "  FAIL  make-config"; exit 1; }

start_sim "$NOVA_STATE/move_strong.yaml" /nova lower
answers | timeout 150 python3 "$REPO/tools/bench_check.py" --joints knee,hip_yaw > "$TMP/bench_lower.log" 2>&1
check "lower body: bench_check knee + hip yaw" "$TMP/bench_lower.log" "ALL PASS"
stop_sim

start_sim "$NOVA_STATE/move_policy.yaml" /nova policy
answers | timeout 120 python3 "$REPO/tools/traj_test.py" knee -5 -60 1.0 > "$TMP/traj.log" 2>&1
check "lower body: traj_test knee 1 s (policy level)" "$TMP/traj.log" "cap  PASS" "FAIL"
stop_sim

export NOVA_CONFIG="$UPPER" NOVA_NS=/nova/upper NOVA_STATE="$TMP/state_upper"
python3 "$REPO/tools/move.py" make-config --leadscrews > "$TMP/make_upper.log" 2>&1 || { echo "  FAIL  make-config upper"; exit 1; }
start_sim "$NOVA_STATE/move_strong.yaml" /nova/upper upper
answers | timeout 150 python3 "$REPO/tools/bench_check.py" --joints shoulder_yaw,elbow,forearm > "$TMP/bench_upper.log" 2>&1
check "upper body example (/nova/upper): bench_check arm + forearm leadscrew" "$TMP/bench_upper.log" "ALL PASS"
stop_sim

if [ "$FAILS" -eq 0 ]; then
  echo "== sim smoke: ALL PASS"
  rm -rf "$TMP"
  exit 0
fi
echo "== sim smoke: $FAILS FAILED (logs kept in $TMP)"
exit 1
