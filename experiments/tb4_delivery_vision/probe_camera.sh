#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /etc/turtlebot4/setup.bash
export ROS_LOG_DIR=/tmp

camera_topic=/oakd/rgb/image_raw
nodes=$(timeout -k 1s 8s ros2 node list --no-daemon --spin-time 3)
if ! grep -Eq '(^|/)oakd(_container)?$' <<<"$nodes"; then
    # Isolate the temporary camera from the robot's navigation ROS graph.
    export ROS_DOMAIN_ID=74 ROS_LOCALHOST_ONLY=0
    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" multicast="false"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
    camera_topic=/delivery_vision_probe/oakd/rgb/image_raw
    camera_log=$(mktemp /tmp/tb4-delivery-camera.XXXXXX)
    timeout --signal=INT --kill-after=4s 28s ros2 launch "$PWD/camera_probe.launch.py" >"$camera_log" 2>&1 &
    camera_pid=$!
fi

result_log=$(mktemp /tmp/tb4-delivery-output.XXXXXX)
cleanup() {
    if [[ -n ${echo_pid:-} ]]; then
        kill -INT "$echo_pid" 2>/dev/null || true
        wait "$echo_pid" || true
    fi
    if [[ -n ${camera_pid:-} ]]; then
        kill -INT "$camera_pid" 2>/dev/null || true
        wait "$camera_pid" || true
        echo "OAK-D driver log: $camera_log"
    fi
    echo "Detection output: $result_log"
}
trap cleanup EXIT

timeout --signal=INT --kill-after=2s 22s ros2 topic echo --no-daemon --once --field header \
    /delivery_vision/detections vision_msgs/msg/Detection2DArray >"$result_log" 2>&1 &
echo_pid=$!
nice -n 5 python3 delivery_vision.py --camera "$camera_topic" --max-frames 10 --timeout 19
wait "$echo_pid"
cat "$result_log"
