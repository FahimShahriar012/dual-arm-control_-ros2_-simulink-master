#!/usr/bin/env bash
# Run after the Gazebo MoveIt teaching launcher, in a separate terminal.
set -eo pipefail
source /opt/ros/humble/setup.bash
GUI_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# 测试模式：TBD6_SKIP_CHECKS=1 bash run.sh
export TBD6_SKIP_CHECKS="${TBD6_SKIP_CHECKS:-0}"
exec python3 "$GUI_DIR/teach_gui.py" "$@"