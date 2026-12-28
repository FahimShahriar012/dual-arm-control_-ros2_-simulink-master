#!/usr/bin/env bash
# RViz endpoint teaching in the shared Gazebo teaching scene.
set -e
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export TBD6_TEACH_MODE=moveit
exec bash "$ROOT/scripts/gz_teach_start.sh" "$@"
