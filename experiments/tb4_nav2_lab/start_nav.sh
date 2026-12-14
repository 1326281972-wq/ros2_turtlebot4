#!/bin/bash
# 任一关键命令失败时退出，不忽略启动错误。
set -e
# 定位本脚本所在目录，避免依赖终端当前所在文件夹。
nav_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# 加载ROS和已修复的DDS配置。
source "$nav_dir/env.sh"
# 第一个参数是地图路径；不传参数就使用已存在的正式地图。
map_file="${1:-${nav_dir%/*}/tb4_slam/maps/lab_manual.yaml}"
# 检查地图元数据文件存在，避免空地图启动。
test -f "$map_file" || { echo "找不到地图：$map_file"; exit 1; }
# 查询现有节点；不依赖可能使用旧环境的ros2后台守护进程。
nodes="$(ros2 node list --no-daemon)"
# SLAM与AMCL都会发布map->odom；重复启动会导致定位冲突。
if printf '%s\n' "$nodes" | grep -Eq '^/(slam_toolbox|amcl|map_server|controller_server)$'; then
  echo '请先在旧SLAM/Nav2/map_server终端按Ctrl+C，再启动本脚本。'
  exit 1
fi
# 数组保存本脚本启动的进程；不会用pkill误停其他程序。
pids=()
cleanup() {
  trap - EXIT INT TERM
  # 只向这些启动进程发Ctrl+C等价信号，让ROS正常退出。
  for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  wait || true
}
# 脚本退出或用户Ctrl+C时清理本次启动的程序。
trap cleanup EXIT INT TERM
# 地图服务器+AMCL，params是TurtleBot4 localization启动文件的参数名。
ros2 launch turtlebot4_navigation localization.launch.py \
  map:="$map_file" params:="$nav_dir/config/localization.yaml" use_sim_time:=false &
pids+=("$!")
# 规划器、控制器、代价地图、行为树及速度平滑器。
ros2 launch turtlebot4_navigation nav2.launch.py \
  params_file:="$nav_dir/config/nav2.yaml" use_sim_time:=false &
pids+=("$!")
# 显示地图并发布机器人描述，补齐上次缺失的雷达静态TF。
ros2 launch turtlebot4_viz view_robot.launch.py description:=true model:=standard &
pids+=("$!")
# 等待子进程，保持此终端打开；不会自动发送移动目标。
wait
