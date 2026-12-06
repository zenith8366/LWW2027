#!/usr/bin/env bash
# deploy_to_pi.sh — 把本仓库的 pi/ 与 firmware/ 同步到树莓派
#
# 用法：
#   ./deploy_to_pi.sh                  # 用默认地址
#   PI_HOST=soei2607@192.168.43.14 ./deploy_to_pi.sh
#   ./deploy_to_pi.sh --dry-run        # 只打印将要同步的文件
#
# 前置：树莓派已开机、与电脑在同一热点/局域网、SSH 口令可登录
#      （首次会提示输入密码；若已配好免密则直接跑）
set -euo pipefail

PI="${PI_HOST:-soei2607@192.168.43.14}"
REMOTE_DIR="${PI_DIR:-/home/lyh35/vision_project}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DRY=""

for arg in "$@"; do
    case "$arg" in
        --dry-run) DRY="--dry-run" ;;
        *) echo "未知参数：$arg" >&2; exit 2 ;;
    esac
done

echo "==> 目标：$PI:$REMOTE_DIR"
if ! timeout 8 bash -c "(exec 3<>/dev/tcp/${PI#*@}/22)" 2>/dev/null; then
    echo "!! 连不上 ${PI#*@}:22 —— 先确认树莓派已开机、连的是同一个热点" >&2
    exit 1
fi

EXCLUDES=(--exclude '__pycache__/' --exclude '*.pyc' --exclude 'logs/' --exclude '.venv/')

if command -v rsync >/dev/null 2>&1; then
    echo "==> rsync pi/"
    rsync -av $DRY "${EXCLUDES[@]}" "$HERE/pi/" "$PI:$REMOTE_DIR/"
    echo "==> rsync firmware/"
    rsync -av $DRY "${EXCLUDES[@]}" "$HERE/firmware/" "$PI:$REMOTE_DIR/firmware/"
else
    echo "==> 没有 rsync，用 tar 管道"
    tar -C "$HERE" -czf - "${EXCLUDES[@]}" pi firmware \
        | ssh "$PI" "mkdir -p '$REMOTE_DIR' && tar -C '$REMOTE_DIR' -xzf -"
fi

echo "==> 远端自检"
ssh "$PI" "cd '$REMOTE_DIR' && python3 -m unittest discover -s tests -t . 2>&1 | tail -3"
echo "==> 完成。实机运行：ssh $PI 'cd $REMOTE_DIR && taskset -c 0-2 python3 main.py --mode auto'"
