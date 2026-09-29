#!/usr/bin/env bash
# =============================================================================
# replay_demo.sh : show a recorded run without Gazebo, WSL graphics, or luck.
#
#     bash tools/replay_demo.sh ~/hexapod_demo_20260929_181500/bag
#
# Starts RViz and plays the bag into it. Nothing else runs: no simulator, no
# controllers, no mission node. What you see is what was recorded.
#
# This is what makes the bag worth having. A run that can only be reproduced
# by relaunching the whole stack is not evidence, it is a demonstration that
# happens to have worked once.
# =============================================================================
set -uo pipefail

BAG="${1:-}"
[ -n "${BAG}" ] || { echo "usage: bash tools/replay_demo.sh <bag directory>"; exit 1; }
[ -d "${BAG}" ] || { echo "no such bag: ${BAG}"; exit 1; }

RVIZ=$(ros2 pkg prefix hexapod_description 2>/dev/null)/share/hexapod_description/rviz/hexapod_demo.rviz

echo "=== what is in this bag ==="
ros2 bag info "${BAG}"
echo
echo "=== replaying. Ctrl-C to stop. ==="

# use_sim_time so RViz follows the bag's clock rather than the wall clock
ros2 run rviz2 rviz2 -d "${RVIZ}" --ros-args -p use_sim_time:=true &
RV=$!
trap 'kill ${RV} 2>/dev/null' EXIT INT

sleep 3
ros2 bag play "${BAG}" --clock --loop
