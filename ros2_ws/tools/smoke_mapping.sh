#!/usr/bin/env bash
set -eu
export ROS_DOMAIN_ID=$((80 + $$ % 100))
export GZ_PARTITION="evacuation_test_$$"
log_file=$(mktemp)
setsid ros2 launch evacuation_robot simulation.launch.py >"$log_file" 2>&1 &
sim_pid=$!
slam_pid=
cleanup() {
  [ -z "$slam_pid" ] || kill -TERM -- "-$slam_pid" 2>/dev/null || true
  kill -TERM -- "-$sim_pid" 2>/dev/null || true
  [ -z "$slam_pid" ] || wait "$slam_pid" 2>/dev/null || true
  wait "$sim_pid" 2>/dev/null || true
  cat "$log_file"
  rm -f "$log_file"
}
trap cleanup EXIT
sleep 10
setsid ros2 launch evacuation_robot mapping.launch.py >>"$log_file" 2>&1 &
slam_pid=$!
timeout 45s ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info
