#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

case "${1:-}" in
    start)
        source ../tb4_nav2_lab/env.sh
        exec setsid --wait ros2 launch "$PWD/mapping.launch.py"
        ;;
    save)
        [[ $# == 2 ]] || { echo "用法：bash mapping.sh save /path/to/map" >&2; exit 2; }
        map_prefix="${2%.yaml}"
        [[ ! -e "$map_prefix.yaml" && ! -e "$map_prefix.pgm" ]] || { echo "地图已存在，请换一个名字" >&2; exit 1; }
        source ../tb4_nav2_lab/env.sh
        ros2 run nav2_map_server map_saver_cli -f "$map_prefix" --fmt pgm --ros-args -p save_map_timeout:=10.0
        python3 - "$map_prefix.yaml" <<'PY'
import sys
from patrol_config import GridMap
m = GridMap.load(sys.argv[1])
print(f'地图已保存 {m.path}，{m.image.shape[1]}×{m.image.shape[0]}，每像素 {m.resolution:g} 米')
PY
        ;;
    *) echo '用法：mapping.sh start | mapping.sh save /path/to/map' >&2; exit 2 ;;
esac
