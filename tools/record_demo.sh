#!/usr/bin/env bash
# =============================================================================
# record_demo.sh : capture the demo run as evidence that outlives the session.
#
#   Terminal A   ros2 launch hexapod_bringup farm.launch.py
#   Terminal B   bash tools/record_demo.sh              (start it once the
#                                                        gait ramp has finished)
#
# WHY A BAG AND NOT JUST A SCREEN RECORDING
# A video proves it looked right. A bag proves it WAS right, and can be
# replayed by anyone without WSL, Gazebo, or a working install -- including an
# examiner on a different machine, and including you in six months when the
# stack has moved on. It is also the only way to re-examine a run you have
# already torn down, which is how most of this project's debugging time was
# spent.
#
# The bag is small: the camera stream is deliberately EXCLUDED, because raw
# 640x480 at 15 Hz is about 55 MB per minute and adds nothing the debug image
# does not. Everything needed to redraw the run in RViz is kept.
#
# WHAT ELSE IT CAPTURES
# The map, the final mission state, the parameters actually in force, and the
# git commit. A bag without the configuration that produced it is half a
# result.
# =============================================================================
set -uo pipefail

STAMP=$(date +%Y%m%d_%H%M%S)
OUT="${HOME}/hexapod_demo_${STAMP}"
DURATION="${1:-90}"

mkdir -p "${OUT}"
echo "============================================================"
echo " RECORDING to ${OUT}"
echo " for ${DURATION} s. Ctrl-C stops early and keeps what it has."
echo "============================================================"
echo
echo " START YOUR SCREEN RECORDER NOW:  Win + Alt + R"
echo " (Windows Game Bar. It writes to Videos\\Captures.)"
echo
sleep 3

# provenance first, so it exists even if the run is interrupted
{
  echo "recorded   $(date)"
  echo "host       $(hostname)"
  echo "commit     $(git -C "$(dirname "$0")/.." rev-parse --short HEAD 2>/dev/null || echo unknown)"
  echo
  echo "=== detector parameters in force ==="
  for p in h_min h_max s_min v_min min_area_px min_aspect camera_height camera_pitch; do
    echo "  ${p}: $(ros2 param get /stem_detector ${p} 2>/dev/null | tail -1)"
  done
  echo
  echo "=== mission parameters in force ==="
  for p in max_stems standoff spray_time safety_distance safety_arc_deg; do
    echo "  ${p}: $(ros2 param get /stem_mission ${p} 2>/dev/null | tail -1)"
  done
  echo
  echo "=== nodes ==="
  ros2 node list 2>/dev/null
} > "${OUT}/manifest.txt" 2>&1
echo "wrote manifest"

# Topics chosen so RViz can redraw the whole run. /camera/image_raw is left
# out on purpose (see the header); the debug image carries the detection.
ros2 bag record -o "${OUT}/bag" \
  /tf /tf_static /joint_states /scan /map /map_metadata \
  /odom /leg_odom /cmd_vel \
  /stem/position /stem/detected /stem/bearing /stem/debug_image \
  /mission/state /spray \
  > "${OUT}/bag.log" 2>&1 &
BAG=$!
echo "recording bag (pid ${BAG})"

trap 'echo; echo "stopping early"; kill -INT ${BAG} 2>/dev/null' INT

for i in $(seq "${DURATION}" -10 1); do
  STATE=$(timeout 2 ros2 topic echo /mission/state --once 2>/dev/null | grep -o 'data:.*' | cut -d' ' -f2-)
  echo "  ${i}s left   mission state: ${STATE:-?}"
  if [ "${STATE:-}" = "DONE" ]; then
    echo "  mission reports DONE, stopping"
    break
  fi
  sleep 10
done

kill -INT ${BAG} 2>/dev/null
wait ${BAG} 2>/dev/null
echo "bag closed"

# the map is a deliverable in its own right
ros2 run nav2_map_server map_saver_cli -f "${OUT}/map" >> "${OUT}/manifest.txt" 2>&1 \
  && echo "map saved" || echo "map not saved (was SLAM running?)"

{
  echo
  echo "=== final mission state ==="
  timeout 3 ros2 topic echo /mission/state --once 2>/dev/null
} >> "${OUT}/manifest.txt" 2>&1

echo
echo "============================================================"
du -sh "${OUT}" 2>/dev/null
ls -la "${OUT}"
echo
echo " STOP YOUR SCREEN RECORDER:  Win + Alt + R"
echo " Then move the .mp4 from Videos\\Captures into ${OUT}/"
echo
echo " Replay it later, with no Gazebo, with:"
echo "     bash tools/replay_demo.sh ${OUT}/bag"
echo "============================================================"
