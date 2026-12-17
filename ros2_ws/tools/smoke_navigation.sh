#!/usr/bin/env bash
set -eu
export ROS_DOMAIN_ID=$((80 + $$ % 100))
export GZ_PARTITION="evacuation_test_$$"
work_dir=$(mktemp -d)
sim_pid=
slam_pid=
nav_pid=
cleanup() {
  [ -z "$nav_pid" ] || kill -TERM -- "-$nav_pid" 2>/dev/null || true
  [ -z "$slam_pid" ] || kill -TERM -- "-$slam_pid" 2>/dev/null || true
  [ -z "$sim_pid" ] || kill -TERM -- "-$sim_pid" 2>/dev/null || true
  for pid in "$nav_pid" "$slam_pid" "$sim_pid"; do
    [ -z "$pid" ] || wait "$pid" 2>/dev/null || true
  done
  echo "Logs and generated map: $work_dir"
}
trap cleanup EXIT

setsid ros2 launch evacuation_robot simulation.launch.py >"$work_dir/simulation.log" 2>&1 &
sim_pid=$!
sleep 10
setsid ros2 launch evacuation_robot mapping.launch.py >"$work_dir/mapping.log" 2>&1 &
slam_pid=$!
timeout 45s ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info
ros2 run nav2_map_server map_saver_cli -f "$work_dir/map" --ros-args -p save_map_timeout:=15.0
kill -TERM -- "-$slam_pid"
wait "$slam_pid" || true
slam_pid=
setsid ros2 launch evacuation_robot navigation.launch.py "map:=$work_dir/map.yaml" use_sim_time:=true enable_voice:=false >"$work_dir/navigation.log" 2>&1 &
nav_pid=$!
sleep 15
timeout 15s ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}, covariance: [0.25, 0, 0, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.0685]}}'
timeout 15s ros2 topic pub --once /evacuation/alarm std_msgs/msg/Bool '{data: true}'
# Wait for two completed patrol goals instead of relying on fixed delays.
deadline=$((SECONDS + 150))
while [ "$(grep -c 'patrol_waypoint_reached' "$work_dir/navigation.log" || true)" -lt 2 ]; do
  if grep -q 'navigation_failed' "$work_dir/navigation.log" || [ "$SECONDS" -ge "$deadline" ]; then
    echo "Patrol did not reach two waypoints"
    tail -n 80 "$work_dir/navigation.log"
    exit 1
  fi
  sleep 2
done
timeout 15s ros2 topic pub --once /evacuation/request std_msgs/msg/Bool '{data: true}'
deadline=$((SECONDS + 100))
while ! grep -q 'exit_reached' "$work_dir/navigation.log"; do
  if grep -q 'navigation_failed' "$work_dir/navigation.log" || [ "$SECONDS" -ge "$deadline" ]; then
    echo "Exit was not reached"
    tail -n 80 "$work_dir/navigation.log"
    exit 1
  fi
  sleep 2
done
patrol_count=$(grep -c 'patrolling' "$work_dir/navigation.log" || true)
deadline=$((SECONDS + 20))
while [ "$(grep -c 'patrolling' "$work_dir/navigation.log" || true)" -le "$patrol_count" ]; do
  if [ "$SECONDS" -ge "$deadline" ]; then
    echo "Patrol did not resume"
    exit 1
  fi
  sleep 2
done
grep -E 'evacuation_mission|mission-2|Navigating|Goal succeeded|Goal was canceled|Goal was cancelled' "$work_dir/navigation.log" || true
grep -q 'patrolling' "$work_dir/navigation.log"
grep -q 'moving_to_exit' "$work_dir/navigation.log"
grep -q 'exit_reached' "$work_dir/navigation.log"
