#!/bin/bash
# 运行单个 trial：先激活 ROS + motion_baseline 工作区；90 s 硬超时防止清理阶段挂死
set -o pipefail
ROOT="$HOME/work/deep_s10_bounty"
source /opt/ros/humble/setup.bash
source "$ROOT/workspaces/motion_baseline/install/setup.bash"
timeout --signal=KILL 90s python3 "$ROOT/evidence/01_motion/$1/scripts/run_trial.py" "$2" "$3" "$1" "$4"
