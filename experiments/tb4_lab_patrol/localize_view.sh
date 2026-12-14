#!/usr/bin/env bash
set -eo pipefail
root=$(dirname -- "$(realpath -- "$0")")
nodes=$(timeout 9s ros2 node list --no-daemon --spin-time 3)
if grep -Eq '^/(slam_toolbox|amcl|map_server|controller_server)$' <<<"$nodes"; then
    echo "已有建图或定位节点，请使用当前定位或先结束旧进程" >&2
    exit 1
fi
lidar_tf=false
echo "正在等待真机雷达扫描帧"
probe_status=0
python3 "$root/probe_robot.py" --lidar-tf-only --lidar-wait-seconds 15 || probe_status=$?
case "$probe_status" in
    0) ;;
    1) lidar_tf=true ;;
    2) echo "15 秒内未收到真机雷达 /scan 数据" >&2; exit 1 ;;
    *) exit 1 ;;
esac
exec ros2 launch "$root/localize_view.launch.py" map:="$1" publish_lidar_tf:="$lidar_tf"
