#!/usr/bin/env bash
# Run EVERYTHING that can be checked without the robot. Do this before every pull request.
#   scripts/check_all.sh          build + C++ tests + Python tool tests + course solutions (~3 min)
#   scripts/check_all.sh --sim    ... + the simulator end-to-end smoke test and supervisor scenarios (~4 min more)
# Never touches CAN or ~/jp_ws/state. Exit code 0 = all good.
REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO" || exit 1
source /opt/ros/jazzy/setup.bash
FAILS=()
step() { echo; echo "==== $1"; }

step "colcon build"
colcon build 2>&1 | tail -3
[ "${PIPESTATUS[0]}" -eq 0 ] || FAILS+=("build")
source "$REPO/install/setup.bash"

step "C++ unit tests (colcon test)"
colcon test --event-handlers console_direct- > /dev/null 2>&1
colcon test-result --verbose | tail -3
colcon test-result > /dev/null 2>&1 || FAILS+=("C++ tests")

step "Python tool tests"
python3 -m unittest discover -s tools/tests 2>&1 | tail -3
python3 -m unittest discover -s tools/tests > /dev/null 2>&1 || FAILS+=("tool tests")

step "Python syntax (tools, novactl, course)"
python3 -m py_compile tools/*.py src/nova_control/scripts/novactl learning/exercises/*.py \
  learning/exercises/solutions/*.py && echo ok || FAILS+=("python syntax")

step "Course solutions still pass their checkers"
for f in learning/exercises/solutions/ex0[1-589]_*.py; do
  if python3 "$f" 2>&1 | grep -q "ALL CHECKS PASSED"; then echo "  ok   $(basename "$f")"
  else echo "  FAIL $(basename "$f")"; FAILS+=("$(basename "$f")"); fi
done

if [ "${1:-}" = "--sim" ]; then
  step "Simulator end-to-end smoke test"
  "$REPO/scripts/sim_smoke.sh" || FAILS+=("sim smoke")
  step "Simulator: supervisor scenarios"
  "$REPO/scripts/sim_supervisor.sh" || FAILS+=("sim supervisor")
  step "Simulator: fall detection with a fake IMU"
  "$REPO/scripts/sim_fall.sh" || FAILS+=("sim fall")
fi

echo
if [ ${#FAILS[@]} -eq 0 ]; then echo "==== ALL CHECKS PASSED"; exit 0; fi
echo "==== FAILED: ${FAILS[*]}"
exit 1
