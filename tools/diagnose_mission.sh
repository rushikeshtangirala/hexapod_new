#!/usr/bin/env bash
# =============================================================================
# diagnose_mission.sh : why is the robot not spraying?
#
# Run this in a NEW WSL terminal while farm.launch.py is running and the robot
# has already stopped moving:
#
#     source ~/hexapod_ws/install/setup.bash
#     bash "/mnt/c/Users/Rushi Tangirala/OneDrive/Desktop/hexapod_scratch/tools/diagnose_mission.sh"
#
# It walks the mission pipeline from the camera to /cmd_vel and reports where
# the chain goes dead. Every check is bounded by `timeout` so it cannot hang.
# =============================================================================
set -u
T=4   # seconds to listen on each topic

hdr() { echo; echo "----- $1"; }
rate() {  # rate <topic> <seconds>
  local out
  out=$(timeout "${2:-$T}" ros2 topic hz "$1" 2>/dev/null | grep -m1 "average rate")
  if [ -n "$out" ]; then echo "  ALIVE  $1   $out"
  else echo "  SILENT $1"; fi
}
one() {   # one <topic> <seconds>
  echo "  last message on $1:"
  timeout "${2:-$T}" ros2 topic echo "$1" --once 2>/dev/null | sed 's/^/    /' \
    || echo "    (nothing arrived in ${2:-$T}s)"
}

echo "============================================================"
echo " MISSION DIAGNOSIS"
echo "============================================================"

hdr "1. are the nodes actually running?"
NODES=$(ros2 node list 2>/dev/null)
for n in stem_detector stem_mission hexapod_body_driver slam_toolbox; do
  if echo "$NODES" | grep -q "$n"; then echo "  running  $n"
  else echo "  MISSING  $n   <-- it died or never started"; fi
done

hdr "2. the camera (the input to everything)"
rate /camera/image_raw 6

hdr "3. does the detector SEE a weed?"
rate /stem/position 6
echo "  if SILENT, the colour window is rejecting every pixel in this world."
one /stem/position 5

hdr "4. what state is the mission in?"
one /mission/state 5
echo "  SEARCH  = turning, has no target"
echo "  APPROACH= has a target, walking to it"
echo "  SPRAY   = standing over it"
echo "  DONE    = it thinks it finished"

hdr "5. is the mission commanding motion?"
rate /cmd_vel 5
one /cmd_vel 5

hdr "6. is the lidar safety stop holding it?"
echo "  closest return within the front arc:"
timeout 6 ros2 topic echo /scan --once 2>/dev/null \
  | python3 -c "
import sys,re
txt=sys.stdin.read()
m=re.search(r'ranges:\s*\n((?:\s*-\s*[-\w.einf]+\n)+)',txt)
if not m: print('    (no scan)'); sys.exit()
v=[float(x) for x in re.findall(r'-\s*([-\w.einf]+)',m.group(1)) if x not in ('inf','nan')]
if not v: print('    (all returns inf: nothing in range)'); sys.exit()
v=[x for x in v if x>0.05]
print(f'    {len(v)} valid returns, closest {min(v):.3f} m')
print('    safety_distance is 0.30 m -> ' + ('BLOCKED' if min(v)<0.30 else 'clear'))
" 2>/dev/null || echo "    (could not parse the scan)"

hdr "7. detector parameters in force"
ros2 param get /stem_detector h_min 2>/dev/null
ros2 param get /stem_detector h_max 2>/dev/null
ros2 param get /stem_detector s_min 2>/dev/null
ros2 param get /stem_detector v_min 2>/dev/null
ros2 param get /stem_detector min_aspect 2>/dev/null

hdr "8. which world is loaded?"
W=$(ros2 param get /gazebo world_name 2>/dev/null)
echo "  ${W:-unknown}"
grep -o "revision [0-9]*" ~/hexapod_ws/install/hexapod_gazebo/share/hexapod_gazebo/worlds/hexapod_farm.world 2>/dev/null | head -1 | sed 's/^/  world file says: /'

echo
echo "============================================================"
echo " READ IT LIKE THIS"
echo "============================================================"
echo " camera SILENT           -> Gazebo is not rendering; nothing else matters"
echo " camera alive, stem SILENT -> colour window wrong for this world (step 7)"
echo " stem alive, state SEARCH  -> detections arriving but not being locked"
echo " state APPROACH, cmd_vel 0 -> the safety stop is holding it (step 6)"
echo " state DONE                -> it sprayed, or gave up on all targets;"
echo "                              scroll terminal A for 'sprayed N stems'"
echo "============================================================"
