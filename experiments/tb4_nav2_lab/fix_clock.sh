#!/bin/bash
# 需要root权限：使笔记本持续向已同步的Pi对时。
set -e
if [ "$EUID" -ne 0 ]; then printf '请使用 sudo bash %q\n' "$(realpath -- "${BASH_SOURCE[0]}")"; exit 1; fi
mkdir -p /etc/systemd/timesyncd.conf.d
conf=/etc/systemd/timesyncd.conf.d/90-tb4-pi.conf
if [ -f "$conf" ]; then cp -a "$conf" "$conf.backup.$(date +%Y%m%d-%H%M%S)"; fi
cat >"$conf" <<'EOF'
[Time]
NTP=
NTP=192.0.2.20
PollIntervalMinSec=16
PollIntervalMaxSec=64
EOF
timedatectl set-ntp true
systemctl restart systemd-timesyncd
for i in {1..30}; do
 if [ "$(timedatectl show -p NTPSynchronized --value)" = yes ]; then
  timedatectl timesync-status
  echo '对时成功。请重启旧Nav2/RViz，再设置初始位置，清除旧时间的TF缓存。'
  exit 0
 fi
 sleep 1
done
timedatectl timesync-status
echo '尚未确认同步，请将上述输出发回，暂不发送导航目标。'
exit 1
