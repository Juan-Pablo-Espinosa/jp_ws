#!/usr/bin/env bash
# Build the simulator (again after every change in src/nova_motor_core + colcon build).
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ~/jp_ws/install/setup.bash
cmake -S . -B build > /dev/null && cmake --build build -j2 2>&1 | grep -E "error|Built target"
