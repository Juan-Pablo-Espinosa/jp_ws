#!/usr/bin/env bash
# Run the simulator with a config (default: the medium bench config). Isolated ROS domain 77:
# in the other terminals do the same exports, then use tools/move.py / bench_check.py as usual.
#   ./run_sim.sh [config.yaml]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ~/jp_ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
CFG=${1:-$HOME/jp_ws/state/move_medium.yaml}
[ -f sim_leadscrews.yaml ] || cat > sim_leadscrews.yaml <<'Y'
# simulated leadscrews: homed at 0 mm (the simulator never touches the robot's real state file)
prismatic:
  left_lowerleg_prismatic: {theta_abs: 0, zero_theta: 0, homed: false}
  left_upperleg_prismatic: {theta_abs: 0, zero_theta: 0, homed: false}
  right_lowerleg_prismatic: {theta_abs: 0, zero_theta: 0, homed: true}
  right_upperleg_prismatic: {theta_abs: 0, zero_theta: 0, homed: true}
Y
echo "simulator: $CFG  (ROS_DOMAIN_ID=77, Ctrl+C to stop)"
exec ./build/sim "$CFG" 80 sim_leadscrews.yaml
