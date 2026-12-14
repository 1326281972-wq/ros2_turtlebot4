#!/bin/bash
# 本机启动同步SLAM、官方机器人描述和简洁RViz；不发送运动命令。
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
params="${1:-/opt/ros/humble/share/turtlebot4_navigation/config/slam.yaml}"
test -f "$params" || { echo "找不到SLAM参数：$params"; exit 1; }
nodes="$(ros2 node list --no-daemon)"
if printf '%s\n' "$nodes" | grep -Eq '^/(slam_toolbox|amcl|map_server|controller_server)$'; then
 echo '请先在旧SLAM/Nav2/map_server终端Ctrl+C，禁止同时启动两套系统。'
 exit 1
fi
pids=()
cleanup() {
 trap - EXIT INT TERM
 for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
 wait || true
}
trap cleanup EXIT INT TERM
ros2 launch turtlebot4_navigation slam.launch.py sync:=true params:="$params" use_sim_time:=false &
pids+=("$!")
ros2 launch turtlebot4_description robot_description.launch.py model:=standard &
pids+=("$!")
rviz2 -d "$TB4_NAV_LAB/config/nav_clear.rviz" &
pids+=("$!")
wait
