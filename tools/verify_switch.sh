#!/usr/bin/env bash
# =============================================================================
# verify_switch.sh : the Phase 9 gate. Does the sim/real switch actually work?
#
#     source ~/hexapod_ws/install/setup.bash
#     bash tools/verify_switch.sh
#
# Needs xacro, so it runs in WSL with the workspace sourced. It starts no
# simulator, no controller manager and no robot: it expands the model both
# ways and compares the two documents.
#
# WHAT IT PROVES
# The architecture's claim is not "there is a flag". It is that ONLY the
# hardware component changes, and that the controllers, joints, limits and
# interfaces are identical either way. Check 5 is the one that proves it: it
# strips the <hardware> block and the Gazebo section from both expansions and
# diffs everything that is left. If that diff is empty, the claim holds.
# =============================================================================
set -uo pipefail

PKG=$(ros2 pkg prefix hexapod_description 2>/dev/null)/share/hexapod_description
URDF="${PKG}/urdf/hexapod.urdf.xacro"
SIM=/tmp/hexapod_sim.urdf
HW=/tmp/hexapod_hw.urdf
FAILED=0

ok()   { echo "  PASS  $1"; }
bad()  { echo "  FAIL  $1"; [ -n "${2:-}" ] && echo "        $2"; FAILED=$((FAILED+1)); }

echo "============================================================"
echo " PHASE 9 GATE : the sim/real switch"
echo "============================================================"

[ -f "${URDF}" ] || { echo "cannot find ${URDF} -- is the workspace sourced and built?"; exit 2; }

echo
echo "1. both expansions succeed"
if xacro "${URDF}" sim:=true control_mode:=position > "${SIM}" 2>/tmp/sim_err; then
  ok "sim:=true expands ($(wc -l < "${SIM}") lines)"
else
  bad "sim:=true failed to expand" "$(tail -3 /tmp/sim_err)"
fi
if xacro "${URDF}" sim:=false use_hardware:=true control_mode:=position > "${HW}" 2>/tmp/hw_err; then
  ok "sim:=false use_hardware:=true expands ($(wc -l < "${HW}") lines)"
else
  bad "hardware expansion failed" "$(tail -3 /tmp/hw_err)"
fi
[ -s "${SIM}" ] && [ -s "${HW}" ] || { echo; echo "FAILED: ${FAILED}"; exit 1; }

echo
echo "2. the simulation model loads the Gazebo component, and only that"
grep -q "gazebo_ros2_control/GazeboSystem" "${SIM}" \
  && ok "GazeboSystem present" || bad "GazeboSystem missing from the sim model"
grep -q "libgazebo_ros2_control.so" "${SIM}" \
  && ok "the in-process controller manager plugin is present" \
  || bad "libgazebo_ros2_control.so missing from the sim model"

echo
echo "3. the hardware model loads the hardware component, and NO Gazebo"
grep -q "mock_components/GenericSystem" "${HW}" \
  && ok "hardware component present" || bad "hardware component missing"
if grep -qi "gazebo" "${HW}"; then
  bad "the hardware model still mentions Gazebo" \
      "$(grep -i -m3 -n gazebo "${HW}")"
else
  ok "not one mention of Gazebo in the hardware model"
fi

echo
echo "4. the hardware model is commanded by position, as servos are"
N=$(grep -c '<command_interface name="position"' "${HW}")
[ "${N}" = "18" ] && ok "18 position command interfaces" \
  || bad "expected 18 position command interfaces, found ${N}"
M=$(grep -c '<joint name=' "${HW}")
ok "${M} joint elements in the hardware model"

echo
echo "5. THE ARCHITECTURAL CLAIM: everything except the hardware component"
echo "   is identical between the two models"
strip() {
  python3 - "$1" <<'PY'
import re, sys
src = open(sys.argv[1]).read()
# remove the one block that is SUPPOSED to differ, and the simulation-only
# <gazebo> sections, then normalise whitespace
src = re.sub(r"<hardware>.*?</hardware>", "<hardware/>", src, flags=re.S)
src = re.sub(r"<gazebo>.*?</gazebo>", "", src, flags=re.S)
src = re.sub(r"<gazebo\s+[^>]*>.*?</gazebo>", "", src, flags=re.S)
src = re.sub(r"<!--.*?-->", "", src, flags=re.S)
print("\n".join(l.strip() for l in src.splitlines() if l.strip()))
PY
}
strip "${SIM}" > /tmp/sim_stripped
strip "${HW}"  > /tmp/hw_stripped
if diff -q /tmp/sim_stripped /tmp/hw_stripped >/dev/null; then
  ok "identical once the hardware component and the Gazebo sections are removed"
else
  bad "the two models differ beyond the hardware component" \
      "$(diff /tmp/sim_stripped /tmp/hw_stripped | head -20)"
fi

echo
echo "============================================================"
if [ "${FAILED}" -eq 0 ]; then
  echo " all checks passed -- the switch is real"
  echo
  echo " to bring the robot up without a simulator:"
  echo "     ros2 launch hexapod_bringup hardware.launch.py"
  echo " then, in another terminal:"
  echo "     ros2 control list_controllers      # both active"
  echo "     ros2 topic echo /joint_states --once"
else
  echo " FAILED: ${FAILED}"
fi
echo "============================================================"
exit $([ "${FAILED}" -eq 0 ] && echo 0 || echo 1)
