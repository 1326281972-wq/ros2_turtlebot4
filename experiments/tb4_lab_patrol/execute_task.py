#!/usr/bin/env python3
"""Upload a validated desktop mission and start it once on the actual TB4."""

import os
import argparse
from datetime import datetime
from hashlib import sha256
import io
from pathlib import Path
import subprocess
import tarfile

import yaml

from patrol_config import Mission


def archive_mission(mission, source):
    route = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
    route["map"] = "map.yaml"
    config = yaml.safe_load(mission.grid.path.read_text(encoding="utf-8"))
    config["image"] = "map" + mission.grid.image_path.suffix
    map_bytes = yaml.safe_dump(config, sort_keys=False).encode()
    image_bytes = mission.grid.image_path.read_bytes()
    # The map's image path changes in the transferable bundle, so rebind its digest.
    route["map_sha256"] = sha256(map_bytes + b"\0" + image_bytes).hexdigest()
    paths = {"mission.yaml": yaml.safe_dump(route, allow_unicode=True, sort_keys=False).encode(),
             "map.yaml": map_bytes, config["image"]: image_bytes}
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w:gz") as archive:
        for name, content in paths.items():
            info = tarfile.TarInfo(name)
            info.size = len(content)
            archive.addfile(info, io.BytesIO(content))
    return buffer.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mission", type=Path)
    parser.add_argument("--host", default=os.environ.get("TB4_HOST", "ubuntu@tb4.local"))
    args = parser.parse_args()
    if args.host.startswith("-"):
        parser.error("无效 SSH 主机名")
    mission = Mission.load(args.mission)
    if mission.grid.fingerprint == "c229d384095332d8e946f69f18db8dac4d8947203a107e8bd92c9a44fcd09fff":
        parser.error("示例地图仅用于离线检查，请先建图并标定真实任务")
    ssh = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=6",
           "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2", args.host]
    job = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    remote = f'base="$HOME/tb4_lab_patrol"; job="$base/tasks/{job}"; '
    upload = remote + ('set -e; test -r "$base/run_robot.sh"; mkdir -p "$base/tasks"; '
                       'mkdir "$job" "$job/reports"; tar -xzf - -C "$job"')
    subprocess.run(ssh + [upload], input=archive_mission(mission, args.mission), check=True, timeout=25)
    start = remote + f'''
set -e
sudo -n /usr/bin/systemd-run --uid="$(id -un)" --gid="$(id -gn)" --quiet \
    --unit=tb4-lab-patrol-{job} --property=TimeoutStopSec=25s --property=RuntimeMaxSec=2h \
    /bin/bash -c 'cd "$1" || exit 1; bash "$2/run_robot.sh" "$1/mission.yaml" "$1/reports" > console.log 2>&1; echo "$?" > exit.status' bash "$job" "$base"
echo "真机任务 {job} 已进入启动流程"
echo "机载日志 $job/console.log"
'''
    subprocess.run(ssh + [start], check=True, timeout=20)
    follow = remote + '''
while ! test -f "$job/console.log"; do
    if test -f "$job/exit.status"; then cat "$job/exit.status"; exit 1; fi
    sleep 0.5
done
tail --sleep-interval=.3 -n +1 -F "$job/console.log" &
tail_pid=$!
trap 'kill "$tail_pid" 2>/dev/null || true' EXIT
while ! test -f "$job/exit.status"; do sleep 0.5; done
sleep .5
exit "$(cat "$job/exit.status")"
'''
    result = subprocess.call(ssh + [follow])
    destination = Path(__file__).resolve().parent / "reports" / job
    destination.mkdir(parents=True, exist_ok=True)
    remote_path = f"{args.host}:tb4_lab_patrol/tasks/{job}"
    copied = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-r",
                             f"{remote_path}/console.log", str(destination)], timeout=20, check=False)
    if copied.returncode == 0:
        subprocess.run(["scp", "-q", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-r",
                        f"{remote_path}/reports", str(destination)], timeout=30, check=False)
        print(f"本地任务记录 {destination}", flush=True)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
