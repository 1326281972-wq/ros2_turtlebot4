#!/bin/bash
# source把环境变量设置到当前终端；直接bash执行不会改变父终端。
source /opt/ros/humble/setup.bash
# 0是DDS通信域，需与机器人一致。
export ROS_DOMAIN_ID=0
# 使用上一轮已经修好的CycloneDDS实现。
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# 找到本交付目录，供后续命令使用；不是系统HOME变量。
export TB4_NAV_LAB="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# 指向本项目的 CycloneDDS 配置文件。
export CYCLONEDDS_URI="file://${TB4_NAV_LAB%/*}/../network/cyclonedds/cyclonedds-tb4.xml"
if [[ -r "$TB4_NAV_LAB/../../private/cyclonedds-tb4.xml" ]]; then export CYCLONEDDS_URI="file://$(realpath "$TB4_NAV_LAB/../../private/cyclonedds-tb4.xml")"; fi
