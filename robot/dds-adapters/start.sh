#!/bin/bash
set -e
if [ "$1" = usb ]; then
 export CYCLONEDDS_URI=file:///etc/turtlebot4/cyclonedds_rpi.xml
else
 export CYCLONEDDS_URI=file:///home/ubuntu/tb4_slam/dds-adapters/tail.xml
fi
exec /home/ubuntu/robot_fabric/bin/zenoh-bridge-ros2dds -c "/home/ubuntu/tb4_slam/dds-adapters/$1.json"
