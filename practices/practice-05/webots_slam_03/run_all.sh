#!/usr/bin/env bash
set -euo pipefail
source /opt/ros/jazzy/setup.bash
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HOME/practices_ws/install/local_setup.bash"
for i in 1 2 3 4; do
  if [ -e "$root/bags/exp$i" ]; then
    echo "Existing data: $root/bags/exp$i. Move it before repeating."
    exit 1
  fi
  ros2 launch webots_slam_03 spawn_robot.launch.py experiment:=$i mode:=realtime bag_dir:="$root/bags/exp$i" 2>&1 | tee "$root/bags/exp$i.log"
  grep -q 'Four GT laps complete' "$root/bags/exp$i.log"
  sleep 3
done
