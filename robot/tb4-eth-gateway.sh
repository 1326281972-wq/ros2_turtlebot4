#!/bin/bash
# TurtleBot4 以太网网关（带网线在位检测 + 去重）
#  1) 只让本进程用 eth0，本体 bringup 用 usb0+lo（拔线不会瘫痪整机）
#  2) 线不在就等；线掉了就停所有转发，回来的重建
#  3) 直接调用 relay 二进制（不经过 ros2 run 的 python 包装层），
#     这样 $! 就是真正的进程，stop 时不会留孤儿导致同一个话题出现两个发布者
source /etc/turtlebot4/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/turtlebot4/cyclonedds_gw.xml

RELAY=/opt/ros/humble/lib/topic_tools/relay
pids=()

carrier() { cat /sys/class/net/eth0/carrier 2>/dev/null || echo 0; }

stop_all() {
  pkill -f "^${RELAY}" 2>/dev/null
  for p in "${pids[@]}"; do kill -9 "$p" 2>/dev/null; done
  pids=()
  sleep 1
}

start() {
  local name=$1; shift
  "$RELAY" "$@" --ros-args -r "__node:=$name" >/dev/null 2>&1 &
  pids+=($!)
}

trap 'stop_all; exit 0' TERM INT

while true; do
  while [ "$(carrier)" != "1" ]; do sleep 2; done
  stop_all                      # 先清干净，避免重复实例
  logger -t tb4-eth-gateway "eth0 up, starting relays"
  start gw_odom    /odom          /eth/odom
  start gw_tf      /tf            /eth/tf
  start gw_imu     /imu           /eth/imu
  start gw_scan    /scan          /eth/scan
  start gw_battery /battery_state /eth/battery_state
  start gw_dock    /dock_status   /eth/dock_status
  start gw_wheel   /wheel_status  /eth/wheel_status
  sleep 2
  while [ "$(carrier)" = "1" ]; do
    for p in "${pids[@]}"; do
      kill -0 "$p" 2>/dev/null || { stop_all; break 2; }
    done
    sleep 3
  done
  logger -t tb4-eth-gateway "eth0 down, stopping relays"
  stop_all
  sleep 1
done
