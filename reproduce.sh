#!/usr/bin/env bash
# 一键复现：拉取官方基线 -> 切到测试 SHA -> 应用补丁 -> 编译
set -euo pipefail

DEST="${1:-$HOME/sdk_deploy_s10_low_speed}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE_SHA="aebe93a7db39ecfec01af40ba269b8456b733d94"

if [ -e "$DEST" ]; then
  echo "目标目录已存在: $DEST" >&2
  exit 1
fi

git clone https://github.com/DeepRoboticsLab/sdk_deploy.git "$DEST"
cd "$DEST"
git checkout "$BASE_SHA"

git apply "$HERE/patch/solution_low_speed_assist_v2.diff"

if ! command -v colcon >/dev/null 2>&1; then
  echo "未找到 colcon，请先 source /opt/ros/humble/setup.bash" >&2
  exit 1
fi

colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=x86
echo "完成: $DEST"
