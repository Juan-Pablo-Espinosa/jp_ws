#!/usr/bin/env bash
# Build the simulator (it is the ROS package src/nova_sim since 2026-12-01).
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-up-to nova_sim 2>&1 | tail -2
