#!/usr/bin/env bash
# Run on the Raspberry Pi after the marked map and route have been validated.
set -eo pipefail

if [[ $# -lt 1 || $# -gt 2 ]]; then
    echo "用法：bash run_robot.sh 已标定的任务.yaml [报告路径]" >&2
    exit 2
fi
# 调用方通常在机载 tasks/<任务>/ 目录里用相对路径，脚本却要切换到部署目录执行。
# 先按调用时的工作目录把任务和报告路径解析成绝对路径，再切换目录，避免读错位置。
root=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
mission=$(realpath -- "$1")
[[ -r "$mission" ]] || { echo "找不到任务文件：$1" >&2; exit 2; }
reports=$(realpath -m -- "${2:-$root/reports}")
cd -- "$root"
source /etc/turtlebot4/setup.bash
export ROS_LOG_DIR=/tmp PYTHONDONTWRITEBYTECODE=1
# The deployment may provide a larger receive buffer for camera messages.
if [[ "${RMW_IMPLEMENTATION:-}" == rmw_cyclonedds_cpp && -r "$PWD/config/cyclonedds_patrol.xml" ]]; then
    export CYCLONEDDS_URI="file://$PWD/config/cyclonedds_patrol.xml"
fi

python3 - "$mission" <<'PY'
import sys
from patrol_config import Mission
mission = Mission.load(sys.argv[1])
print('已核对地图及标点', [stop.name for stop in mission.stops], flush=True)
PY

exec 9>"$PWD/motion.lock"
flock -n 9 || { echo "另一轮巡检正在运行" >&2; exit 1; }

nodes=$(timeout -k 2s 9s ros2 node list --no-daemon --spin-time 3)
if grep -Eq '^/(slam_toolbox|controller_server|amcl|map_server|lab_robot_patrol|lab_velocity_gate|lab_collision_monitor)$' <<<"$nodes"; then
    echo "发现已有建图、导航或巡检节点，请结束旧任务后再启动" >&2
    exit 1
fi
if ! python3 "$PWD/probe_robot.py" --require-undocked; then
    echo "真机未达到已标定的离桩启动条件，尚未接管速度或启动导航" >&2
    exit 1
fi

stack_pid= mission_pid=
co_resident_units=(tb4-slam-dds@usb.service tb4-slam-dds@tail.service tb4-cmdvel-bridge.service
                   tb4-roman-rgb-resize tb4-roman-depth-throttle tb4-roman-depth-camera-info
                   tb4-qq-assistant tb4-qq-readonly)
paused_units=()
cleanup() {
    if [[ -n "$mission_pid" ]]; then
        kill -TERM "$mission_pid" 2>/dev/null || true
        wait "$mission_pid" 2>/dev/null || true
    fi
    if [[ -n "$stack_pid" ]]; then
        kill -INT "$stack_pid" 2>/dev/null || true
        wait "$stack_pid" 2>/dev/null || true
    fi
    if [[ ${#paused_units[@]} -gt 0 ]]; then
        sudo -n /usr/bin/systemctl start "${paused_units[@]}" \
            || echo "巡检已结束，请检查被暂停服务的恢复状态" >&2
    fi
}
trap cleanup EXIT
trap 'exit 143' INT TERM HUP

# Acquire exclusive velocity ownership and pause extra camera consumers for this run.
for unit in "${co_resident_units[@]}"; do
    if systemctl is-active --quiet "$unit"; then
        if ! sudo -n /usr/bin/systemctl stop "$unit"; then
            echo "无法暂停共驻服务：$unit" >&2
            exit 1
        fi
        paused_units+=("$unit")
    fi
done
if [[ ${#paused_units[@]} -gt 0 ]]; then
    echo "已暂停共驻采集管线：${paused_units[*]}（巡检结束后自动恢复）"
fi
# Only reopen a re-enumerated RPLIDAR when the original driver has a deleted fd.
recover_lidar() {
    local pid fd target
    [[ -c /dev/RPLIDAR ]] || return 1
    for pid in $(pgrep -x rplidar_composi); do
        grep -Eq '/(turtlebot4|tb4-lidar-recovery)\.service$' "/proc/$pid/cgroup" || continue
        for fd in /proc/"$pid"/fd/*; do
            target=$(sudo -n readlink "$fd") || continue
            [[ $target == /dev/ttyUSB*" (deleted)" ]] || continue
            if sudo -n fuser /dev/RPLIDAR >/dev/null 2>&1; then
                echo "雷达串口已有使用者，取消重开" >&2
                return 1
            fi
            echo "原雷达串口已断开，独立恢复雷达" >&2
            # A disconnected driver can busy-loop on the deleted tty.
            [[ $(sudo -n readlink "$fd") == "$target" ]] || return 1
            if grep -q '/tb4-lidar-recovery.service$' "/proc/$pid/cgroup"; then
                sudo -n systemctl stop tb4-lidar-recovery.service || return 1
            else
                kill -INT "$pid" || return 1
                sleep 2
                [[ ! -e /proc/$pid ]] || return 1
            fi
            sudo -n systemd-run --collect --unit=tb4-lidar-recovery \
                --property=BindsTo=turtlebot4.service --property=After=turtlebot4.service \
                --uid=ubuntu --property=KillSignal=SIGINT --property=TimeoutStopSec=5 \
                /bin/bash -c 'source /etc/turtlebot4/setup.bash && exec /opt/ros/humble/lib/rplidar_ros/rplidar_composition --ros-args -r __node:=patrol_lidar -p serial_port:=/dev/RPLIDAR -p serial_baudrate:=115200 -p frame_id:=rplidar_link -p angle_compensate:=true -p inverted:=false -p auto_standby:=false'
            return $?
        done
    done
    return 1
}

lidar_tf=false
lidar_status=0
for attempt in 1 2; do
    lidar_status=0
    python3 "$PWD/probe_robot.py" --lidar-tf-only || lidar_status=$?
    if [[ $lidar_status == 0 ]]; then
        break
    elif [[ $lidar_status == 1 ]]; then
        lidar_tf=true
        break
    elif [[ $attempt == 1 ]]; then
        if [[ $lidar_status == 2 ]] && recover_lidar; then
            sleep 4
        else
            echo "雷达探测失败，重启机载 bringup 后重试" >&2
            sudo -n /usr/bin/systemctl restart turtlebot4.service
            sleep 15
        fi
    else
        echo "激光雷达话题缺失或坐标系与 TB4 标准配置不匹配（重试后仍无有效 /scan）" >&2
        exit 1
    fi
done

mkdir -p logs reports
stack_log=$(mktemp "$PWD/logs/nav.XXXXXX")
timeout --signal=INT --kill-after=8s 2h ros2 launch "$PWD/navigation.launch.py" \
    mission:="$mission" person_backend:=camera motion_output:=/cmd_vel publish_lidar_tf:="$lidar_tf" >"$stack_log" 2>&1 9>&- &
stack_pid=$!
echo "机载导航日志 $stack_log"
python3 "$PWD/robot_patrol.py" "$mission" --reports "$reports" 9>&- &
mission_pid=$!
wait "$mission_pid"
mission_pid=
