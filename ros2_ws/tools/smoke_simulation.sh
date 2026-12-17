#!/usr/bin/env bash
set -eu
export ROS_DOMAIN_ID=$((80 + $$ % 100))
export GZ_PARTITION="evacuation_test_$$"

# Run after sourcing ROS and the workspace. This test starts its own simulator.
log_file=$(mktemp)
setsid ros2 launch evacuation_robot simulation.launch.py >"$log_file" 2>&1 &
launch_pid=$!
cleanup() {
  kill -TERM -- "-$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
  cat "$log_file"
  rm -f "$log_file"
}
trap cleanup EXIT
sleep 12
timeout 20s ros2 topic echo /clock rosgraph_msgs/msg/Clock --once
timeout 20s ros2 topic echo /odom nav_msgs/msg/Odometry --once --field header
timeout 20s ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --field header --qos-reliability best_effort
