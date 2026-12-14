#!/bin/bash
# 每次完整演示仅执行一次：创建新目录，保留旧实验文件。
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
demo_dir="${TB4_NAV_LAB%/*}/tb4_demo"
run_dir="$(mktemp -d "$demo_dir/run_$(date +%Y%m%d_%H%M%S)_XXXXXX")"
mkdir -p "$run_dir"/{maps,results,config,code,video}
cp /opt/ros/humble/share/turtlebot4_navigation/config/slam.yaml "$run_dir/config/slam_5cm.yaml"
cp "$run_dir/config/slam_5cm.yaml" "$run_dir/config/slam_10cm.yaml"
sed -i 's/resolution: 0.05/resolution: 0.10/' "$run_dir/config/slam_10cm.yaml"
cp "$TB4_NAV_LAB/config/nav2.yaml" "$TB4_NAV_LAB/config/localization.yaml" "$run_dir/config/"
cp "$TB4_NAV_LAB"/scripts/*.py "$run_dir/code/"
printf 'trial,fixed_obstacle_collision_0_or_1,dynamic_detour_pass_0_or_1,localization_lost_0_or_1,video_file,notes\n' >"$run_dir/results/manual_checks.csv"
for trial in {1..10}; do printf '%s,,,,,\n' "$trial" >>"$run_dir/results/manual_checks.csv"; done
printf 'Area dimensions and measured area:\nMap closure / ghosting / drift:\nManual mapping speed and duration:\nOcclusions / moving people:\nLoop closure observation:\nAutomatic exploration: NOT RUN (no exploration node installed)\nPatrol start/end and early-stop reason:\nDynamic obstacle placement / detour / collision observations:\nVideo filenames and timestamps:\n' >"$run_dir/results/quality_notes.txt"
printf 'export TB4_DEMO_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/%s"\n' "${run_dir##*/}" >"$demo_dir/current.env"
printf '本次演示目录：%s\n所有新终端请执行：\nsource %q\n' "$run_dir" "$TB4_NAV_LAB/demo_env.sh"
