#!/usr/bin/env bash
# Clean up Go2 B3 simulation processes.
# Note: GUI-launched Gazebo may show up as "gz sim server" / "gz sim gui" without the world path,
# so those patterns are included too. Close any A1-A4 training_ws simulation before using this script.
set -u

stop_pattern() {
  local pattern="$1"
  pkill -f "$pattern" 2>/dev/null || true
}

echo "[1/4] stopping Go2 launch / keyboard / gazebo"
stop_pattern 'ros2 launch b3_bringup go2_headless.launch.py'
stop_pattern 'ros2 launch gz_quadruped_playground gazebo.launch.py'
stop_pattern '/home/wsn/go2_ws/install/.*/keyboard_input'
stop_pattern 'gz sim -s -r -v 4 /home/wsn/go2_ws'
stop_pattern 'gz sim -r -v 4 /home/wsn/go2_ws'
stop_pattern 'gz sim server'
stop_pattern 'gz sim gui'
stop_pattern 'rviz2.*go2_ws'

echo "[2/4] stopping Go2 bridge (contains /imu bridge)"
# Go2 bridge command line contains: /clock@... /imu@...
stop_pattern 'ros_gz_bridge/parameter_bridge.*\/imu@'

echo "[3/4] waiting"
sleep 2

echo "[4/4] force-stopping leftovers"
pkill -9 -f 'gz sim -s -r -v 4 /home/wsn/go2_ws' 2>/dev/null || true
pkill -9 -f 'gz sim -r -v 4 /home/wsn/go2_ws' 2>/dev/null || true
pkill -9 -f 'gz sim server' 2>/dev/null || true
pkill -9 -f 'gz sim gui' 2>/dev/null || true
pkill -9 -f 'ros_gz_bridge/parameter_bridge.*\/imu@' 2>/dev/null || true

echo "--- remaining Go2 processes ---"
ps -ef | grep -E 'go2_headless|gz_quadruped_playground gazebo|gz sim -s -r -v 4 /home/wsn/go2_ws|gz sim server|gz sim gui|parameter_bridge.*imu@|keyboard_input' | grep -v grep || true
