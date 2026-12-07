#!/usr/bin/env bash
# Fall detection end to end WITHOUT hardware (TASKS R2): the real controller in the simulator and
# tools/fake_imu.py as the IMU. Leaning, a short spike and an invalid IMU must not DAMP; a fall
# must (quaternion IMU and accelerometer-only IMU); after getting up it is armed again.
# Isolated: ROS domain 76 (localhost only), temporary files only, no CAN.
#   scripts/sim_fall.sh       (after colcon build; check_all.sh --sim runs it)
REPO="$(cd "$(dirname "$0")/.." && pwd)"
INSTALL="${NOVA_INSTALL:-$REPO/install}"
source /opt/ros/jazzy/setup.bash
source "$INSTALL/setup.bash"
export ROS_DOMAIN_ID="${NOVA_FALL_DOMAIN:-76}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TMP="$(mktemp -d /tmp/nova_fall.XXXXXX)"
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
enable() { timeout 10 ros2 service call /nova/control/enable std_srvs/srv/Trigger > /dev/null 2>&1; }
imu() { python3 "$REPO/tools/fake_imu.py" "$@" > "$TMP/imu_$1.log" 2>&1; tail -1 "$TMP/imu_$1.log"; }
check() {   # check <wanted mode> <description> <fake_imu args...>
  local want="$1" what="$2"; shift 2
  local got; got="$(imu "$@")"
  if [[ "$got" == "controller: $want"* ]]; then echo "  PASS  $what"; else
    echo "  FAIL  $what ($got, want $want)"; FAILS=$((FAILS + 1)); fi
}

echo "== nova fall detection sim test (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, temp $TMP)"
python3 "$REPO/tools/move.py" make-config --leadscrews > "$TMP/make.log" 2>&1 || { echo "  FAIL  make-config"; exit 1; }
bg "$INSTALL/nova_sim/lib/nova_sim/nova_sim_node" --ros-args -r __node:=control -r __ns:=/nova \
   -p config_file:="$NOVA_STATE/move_policy.yaml"
sleep 5
enable; sleep 5

check STANDBY "upright IMU: nothing happens" still
check STANDBY "lean to 50 deg and back: no DAMP" lean
check STANDBY "80 deg for 60 ms (kick / impact): no DAMP" spike
check STANDBY "90 deg but imu_valid false: a broken IMU decides nothing" invalid
check DAMP "tips over to 90 deg -> DAMP" fall
if grep -q "FALL detected" "$TMP/nova_sim_node.log"; then echo "  PASS  the event names the fall"; else
  echo "  FAIL  no 'FALL detected' event in the simulator log"; FAILS=$((FAILS + 1)); fi
check DAMP "gets up (re-arms after 1 s upright), stays DAMP until the operator" getup
enable; sleep 5
check STANDBY "operator enables again: STANDBY" still
check DAMP "second fall, accelerometer-only IMU -> DAMP" fall --accel-only

if [ "$FAILS" -eq 0 ]; then
  echo "== sim fall: ALL PASS"
  rm -rf "$TMP"
  exit 0
fi
echo "== sim fall: $FAILS FAILED (logs kept in $TMP)"
exit 1
