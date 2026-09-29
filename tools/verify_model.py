#!/usr/bin/env python3
"""
verify_model.py : the URDF and the kinematics must describe the SAME robot.

    python3 tools/verify_model.py

=============================================================================
WHY THIS EXISTS
=============================================================================
On 2026-09-17 the robot's feet sat 48 mm below the ground in Gazebo. The gait
was right, the IK was right, verify_ik.py passed 32/32 and verify_gait.py
passed 498/498 -- and the robot was still wrong, because those two verifiers
only ever check the mathematics against ITSELF.

The actual fault: kinematics.py carried leg lengths 0.061 / 0.120 / 0.110 while
common_properties.xacro declared 0.1172 / 0.0911 / 0.1602. The gait solved for
a leg the simulator did not have. Applying those joint angles to the real link
lengths put the foot 48 mm low and 32 mm too far out, which is exactly what
tf2_echo measured.

That is a whole CLASS of bug: any number duplicated between the model and the
control code can drift, and nothing downstream notices. This file closes the
class. It parses the xacro and asserts every shared number matches.

WHY PARSE THE XACRO RATHER THAN THE GENERATED URDF
No xacro or ROS dependency, so it runs anywhere, including CI, in about 20 ms.
The properties are the authored source of truth; the generated URDF is derived
from exactly these values.

THE PROPER FIX, AND WHY THIS IS STILL WORTH HAVING
Reading the lengths from /robot_description at startup would remove the
duplication entirely. That changes the gait node's startup path, which is a
risk we are not taking days before a review. A test that catches the drift is
worth most of the benefit at none of the risk -- and it should stay in place
afterwards, because the same numbers also live in tools, launch files and the
detector.
"""

from __future__ import annotations

import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "src", "hexapod_gait"))

from hexapod_gait import kinematics as k           # noqa: E402
from hexapod_gait.gait import GaitParams           # noqa: E402

XACRO = os.path.join(ROOT, "src", "hexapod_description", "urdf",
                     "common_properties.xacro")
DETECTOR = os.path.join(ROOT, "src", "hexapod_vision", "hexapod_vision",
                        "stem_detector.py")

FAILED = 0
TOL = 1e-6


def check(ok: bool, label: str, detail: str = "") -> None:
    global FAILED
    if ok:
        print(f"  PASS  {label}")
    else:
        FAILED += 1
        print(f"  FAIL  {label}")
        if detail:
            print(f"        {detail}")


def close(a: float, b: float, label: str, tol: float = TOL) -> None:
    check(abs(a - b) <= tol, label,
          f"xacro {b:.6f} vs kinematics {a:.6f}, difference {abs(a-b):.6f}")


# ---------------------------------------------------------------------------
# Reading the xacro.
#
# <xacro:property name="X" value="V"/> where V is a number or a small
# expression in pi. eval is restricted to a namespace holding pi and nothing
# else, so a hostile xacro cannot do anything interesting here -- and the file
# is ours anyway.
#
# Later definitions overwrite earlier ones, which matches xacro's own scoping.
# It matters because sim_profile:=repo redefines several of these further down
# the file; we want the LAST value, as the default profile sees it... except
# that the repo block is inside <xacro:if>, so we stop at that block.
# ---------------------------------------------------------------------------
def load_properties(path: str) -> dict[str, float]:
    text = open(path).read()
    cut = text.find('<xacro:if value="${repo_mode}">')
    if cut > 0:
        text = text[:cut]
    props: dict[str, float] = {}
    pattern = re.compile(
        r'<xacro:property\s+name="([A-Za-z_0-9]+)"\s+value="\$?\{?([^"{}]+)\}?"\s*/>')
    for name, raw in pattern.findall(text):
        try:
            props[name] = float(eval(raw, {"__builtins__": {}}, {"pi": math.pi}))
        except Exception:
            pass          # non-numeric properties (names, paths, flags)
    return props


def main() -> int:
    print("=" * 74)
    print("MODEL CONSISTENCY VERIFICATION   (URDF xacro  vs  kinematics.py)")
    print("=" * 74)

    p = load_properties(XACRO)
    missing = [n for n in ("coxa_length", "femur_length", "tibia_length",
                           "mount_x_front", "mount_y_front", "mount_yaw_front",
                           "mount_x_mid", "mount_y_mid", "mount_yaw_mid",
                           "mount_x_rear", "mount_y_rear", "mount_yaw_rear",
                           "coxa_lower", "coxa_upper", "femur_lower",
                           "femur_upper", "tibia_lower", "tibia_upper",
                           "stance_femur_angle", "stance_tibia_angle",
                           "foot_radius") if n not in p]
    if missing:
        print(f"  FAIL  could not read from the xacro: {missing}")
        return 1

    # -----------------------------------------------------------------
    print("\n1. Link lengths")
    # -----------------------------------------------------------------
    close(k.L1, p["coxa_length"],  "coxa  L1 matches coxa_length")
    close(k.L2, p["femur_length"], "femur L2 matches femur_length")
    close(k.L3, p["tibia_length"], "tibia L3 matches tibia_length")
    print(f"  L1={k.L1:.4f}  L2={k.L2:.4f}  L3={k.L3:.4f} m")

    # -----------------------------------------------------------------
    print("\n2. Leg mount positions and splay, all six legs")
    #
    # The xacro mirrors the right side by negating y and yaw, so the check
    # mirrors it the same way rather than trusting six typed-out numbers.
    # -----------------------------------------------------------------
    expect = {
        "lf": (p["mount_x_front"],  p["mount_y_front"],  p["mount_yaw_front"]),
        "lm": (p["mount_x_mid"],    p["mount_y_mid"],    p["mount_yaw_mid"]),
        "lr": (p["mount_x_rear"],   p["mount_y_rear"],   p["mount_yaw_rear"]),
        "rf": (p["mount_x_front"], -p["mount_y_front"], -p["mount_yaw_front"]),
        "rm": (p["mount_x_mid"],   -p["mount_y_mid"],   -p["mount_yaw_mid"]),
        "rr": (p["mount_x_rear"],  -p["mount_y_rear"],  -p["mount_yaw_rear"]),
    }
    for leg in k.LEGS:
        ex, ey, eyaw = expect[leg.name]
        ok = (abs(leg.mount_x - ex) <= TOL and abs(leg.mount_y - ey) <= TOL
              and abs(leg.mount_yaw - eyaw) <= TOL)
        check(ok, f"[{leg.name}] mount matches the xacro",
              f"xacro ({ex:.4f}, {ey:.4f}, {math.degrees(eyaw):.1f} deg) vs "
              f"kinematics ({leg.mount_x:.4f}, {leg.mount_y:.4f}, "
              f"{math.degrees(leg.mount_yaw):.1f} deg)")

    # -----------------------------------------------------------------
    print("\n3. Joint limits")
    #
    # A gait that plans inside limits the URDF does not grant gets silently
    # clamped by the controller, and a clamped joint is a foot in the wrong
    # place with no error anywhere.
    # -----------------------------------------------------------------
    leg = k.LEGS[0]
    close(leg.coxa_min,  p["coxa_lower"],  "coxa lower limit")
    close(leg.coxa_max,  p["coxa_upper"],  "coxa upper limit")
    close(leg.femur_min, p["femur_lower"], "femur lower limit")
    close(leg.femur_max, p["femur_upper"], "femur upper limit")
    close(leg.tibia_min, p["tibia_lower"], "tibia lower limit")
    close(leg.tibia_max, p["tibia_upper"], "tibia upper limit")

    # -----------------------------------------------------------------
    print("\n4. Spawn stance equals the gait's stance")
    #
    # The URDF spawns the robot at stance_*_angle and the gait immediately
    # commands its own stance. If the two disagree the first command is a
    # step, which over a position interface is a teleport: the failure that
    # threw the robot across the world before the startup ramp existed.
    # -----------------------------------------------------------------
    gp = GaitParams()
    t2, t3 = p["stance_femur_angle"], p["stance_tibia_angle"]
    r, z = k.forward_kinematics(leg, 0.0, t2, t3)[0], \
        k.forward_kinematics(leg, 0.0, t2, t3)[2]
    close(r, gp.stance_radius, "spawn pose radial reach equals stance_radius",
          tol=2e-3)
    close(z, gp.stance_height, "spawn pose depth equals stance_height",
          tol=2e-3)
    print(f"  spawn angles femur {math.degrees(t2):+.2f} deg, "
          f"tibia {math.degrees(t3):+.2f} deg  ->  foot r={r:.4f} z={z:.4f} m")

    # -----------------------------------------------------------------
    print("\n5. Camera height used by the detector")
    #
    # stem_detector recovers range by intersecting the pixel ray with the
    # ground, and that needs the camera's height above the GROUND: the stance
    # depth plus the foot radius, since the foot sphere holds the body up. A
    # wrong value scales every reported distance linearly, so the robot stops
    # at the wrong place while looking perfectly healthy.
    # -----------------------------------------------------------------
    expected_h = abs(gp.stance_height) + p["foot_radius"]
    m = re.search(r'declare_parameter\("camera_height",\s*([0-9.]+)\)',
                  open(DETECTOR).read())
    if not m:
        check(False, "camera_height found in stem_detector.py")
    else:
        close(float(m.group(1)), expected_h,
              "detector camera_height equals stance depth + foot radius",
              tol=1e-3)
        print(f"  |stance_height| {abs(gp.stance_height):.3f} + foot "
              f"{p['foot_radius']:.3f} = {expected_h:.3f} m")

    print("\n" + "=" * 74)
    print(f" {'FAILED' if FAILED else 'all checks passed'}"
          f"{f': {FAILED}' if FAILED else ''}")
    print("=" * 74)
    return 1 if FAILED else 0


if __name__ == "__main__":
    raise SystemExit(main())
