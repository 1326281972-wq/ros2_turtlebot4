#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
slam_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CYCLONEDDS_URI="file://${slam_dir%/*}/../network/cyclonedds/cyclonedds-tb4.xml"
ros2 launch turtlebot4_navigation slam.launch.py sync:=true &
slam_pid=$!
ros2 launch turtlebot4_viz view_robot.launch.py description:=true model:=standard &
viz_pid=$!
trap 'kill -INT "$slam_pid" "$viz_pid" 2>/dev/null || true; wait' EXIT INT TERM
wait
