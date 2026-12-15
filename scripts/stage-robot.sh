#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
dest=${1:-"$HOME/tb4_lab_patrol"}
[[ ! -e "$dest" && ! -L "$dest" ]] || { echo "目标已存在，保留原部署 $dest" >&2; exit 1; }
./tb4 check
mkdir -- "$dest"
p=experiments/tb4_lab_patrol
cp -a "$p"/{config,models,patrol_nav.xml,run_robot.sh,door_geometry.py,door_fusion.py,door_infer.py,mission_report.py,navigation.launch.py,patrol_config.py,patrol_engine.py,person_detector.py,probe_robot.py,robot_patrol.py,velocity_gate.py} "$dest/"
mkdir -p "$dest"/{tasks,logs,reports}
echo "已准备 $dest，未修改系统服务或启动运动。"
