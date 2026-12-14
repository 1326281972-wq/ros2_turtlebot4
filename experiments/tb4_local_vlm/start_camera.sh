#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /etc/turtlebot4/setup.bash
export ROS_LOG_DIR=/tmp RCUTILS_LOGGING_USE_STDOUT=0

exec 9>"$PWD/camera.lock"
if ! flock -n 9; then
    echo 'A door-monitor camera session is already running.' >&2
    exit 1
fi

camera_topic=/oakd/rgb/image_raw
nodes=$(timeout -k 1s 8s ros2 node list --no-daemon --spin-time 3)
if ! grep -Eq '(^|/)oakd(_container)?$' <<<"$nodes"; then
    export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=0
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" multicast="false"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
    camera_topic=/delivery_vision_probe/oakd/rgb/image_raw
    timeout --signal=INT --kill-after=4s 12h ros2 launch "$HOME/tb4_delivery_vision/camera_probe.launch.py" >&2 9>&- &
    camera_pid=$!
    trap 'kill -INT "$camera_pid" 2>/dev/null || true; wait "$camera_pid" || true' EXIT
    trap 'exit 143' TERM HUP
fi

nice -n 5 python3 camera_stream.py --topic "$camera_topic" 9>&-
