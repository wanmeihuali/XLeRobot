#!/usr/bin/env bash
# 把树莓派上产生的数据拉回 Mac。
#
# 主要用途：标定是在网页里做的，网页跑在树莓派上，
# 所以标定结果写在树莓派的磁盘上。不拉回来就不在你的 git 里，
# 哪天卡坏了或重装系统，标定就白做了。
#
# 用法：
#   ./pull_pi.sh              拉 calibration/
#   ./pull_pi.sh --logs       顺便拉最近的 dashboard 日志
set -euo pipefail

PI="${PI:-andrew@10.0.0.218}"
HERE_EARLY="$(cd "$(dirname "$0")" && pwd)"
KNOWN="$HERE_EARLY/../.pi_known_hosts"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new -o "UserKnownHostsFile=$KNOWN")
SRC="${SRC:-/home/andrew/robotics/XLeRobot-bringup}"
HERE="$(cd "$(dirname "$0")" && pwd)"

mkdir -p "$HERE/calibration"
rsync -az -e "ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile=$KNOWN" "$PI:$SRC/calibration/" "$HERE/calibration/"
echo "✓ calibration/ 已拉回"

if [ "${1:-}" = "--logs" ]; then
  mkdir -p "$HERE/logs"
  ssh "${SSH_OPTS[@]}" "$PI" 'journalctl -u xlerobot-dashboard -n 500 --no-pager' > "$HERE/logs/dashboard-$(date +%Y%m%d-%H%M%S).log" || true
  echo "✓ 日志已保存到 logs/"
fi

echo
echo "提示：拉回来后记得 commit —— 否则标定只存在于你的工作区，没进版本库。"
