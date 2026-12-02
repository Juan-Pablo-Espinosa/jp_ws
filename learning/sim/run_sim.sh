#!/usr/bin/env bash
# Run the simulator (src/nova_sim) with a config, default the medium bench config. ALWAYS in the
# isolated ROS domain 77: in the other terminals do the same exports, then use the tools as usual.
#   ./run_sim.sh [config.yaml] [namespace]       e.g. ./run_sim.sh ~/jp_ws/state/move_policy.yaml
source /opt/ros/jazzy/setup.bash
source ~/jp_ws/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec ros2 launch nova_sim nova_sim.launch.py config_file:="${1:-$HOME/jp_ws/state/move_medium.yaml}" namespace:="${2:-/nova}"
