#!/usr/bin/env bash
# 把本目录（Mac 上的工作副本）同步到树莓派。
#
# 用法：
#   ./push_pi.sh              只同步
#   ./push_pi.sh --restart    同步后重启树莓派上的 dashboard 服务
#
# 环境变量（一般不用改）：
#   PI=andrew@xlerobot.local
#   DEST=/home/andrew/robotics/XLeRobot-bringup
#
# 说明：
# - 排除大文件和平台相关目录（.git / hardware / docs / simulation / .pydeps 等）
# - 不加 --delete：你在 Mac 上删掉的文件会留在树莓派上（无害，避免误删）
set -euo pipefail

PI="${PI:-andrew@10.0.0.218}"
HERE_EARLY="$(cd "$(dirname "$0")" && pwd)"
KNOWN="$HERE_EARLY/../.pi_known_hosts"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new -o "UserKnownHostsFile=$KNOWN")
DEST="${DEST:-/home/andrew/robotics/XLeRobot-bringup}"
SRC="$(cd "$(dirname "$0")" && pwd)/"

echo "→ 源:   $SRC"
echo "→ 目标: $PI:$DEST"
echo

ssh "${SSH_OPTS[@]}" "$PI" "mkdir -p '$DEST'"

rsync -az -e "ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile=$KNOWN" --stats \
  --exclude '.git' \
  --exclude '__pycache__' \
  --exclude '.venv' \
  --exclude '.pydeps' \
  --exclude '.pytest_cache' \
  --exclude '.DS_Store' \
  --exclude '/hardware' \
  --exclude '/docs' \
  --exclude '/docs_assets' \
  --exclude '/simulation' \
  --exclude 'dashboard/qa' \
  --exclude 'dashboard/mockups' \
  "$SRC" "$PI:$DEST/" | grep -E 'Number of (files|regular files) transferred|Total transferred file size|Total bytes sent' || true

# 插件本体（vendor/XLeRobot/software/src）用 editable 安装，改它也要同步
PLUGIN_SRC="$SRC../vendor/XLeRobot/software/src"
if [ -d "$PLUGIN_SRC" ]; then
  rsync -az -e "ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o UserKnownHostsFile=$KNOWN" \
    --exclude '__pycache__' \
    "$PLUGIN_SRC/" "$PI:/home/andrew/robotics/XLeRobot/software/src/"
  echo "✓ 插件源码已同步"
fi

echo
echo "✓ 已同步到 $PI:$DEST"

if [ "${1:-}" = "--restart" ]; then
  if ssh "${SSH_OPTS[@]}" "$PI" 'systemctl list-unit-files xlerobot-dashboard.service >/dev/null 2>&1 && systemctl is-enabled xlerobot-dashboard.service >/dev/null 2>&1'; then
    ssh "${SSH_OPTS[@]}" "$PI" 'sudo systemctl restart xlerobot-dashboard'
    echo "✓ 服务已重启"
  else
    echo "（xlerobot-dashboard 服务还没创建，跳过重启）"
  fi
fi
