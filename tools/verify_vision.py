#!/usr/bin/env python3
"""
verify_vision.py : does the detector's window still match the world?

    python3 tools/verify_vision.py
    python3 tools/verify_vision.py --sweep          # choose a camera pitch
    python3 tools/verify_vision.py --pitch 18       # try one, without editing

=============================================================================
WHY THIS EXISTS
=============================================================================
farm.launch.py carries six numbers -- h_min, h_max, s_min, v_min,
min_area_px, min_aspect -- with a comment calling them measured properties of
the field. They were, once. Then the world was rebuilt and nothing checked
that they still were.

This is the same failure as the 48 mm ground penetration: two files that must
agree, and nothing comparing them. verify_model.py closed that gap between
common_properties.xacro and kinematics.py. This closes the gap between the
world file, the camera mount in the xacro, and the detector parameters.

It needs no simulator and no camera.

=============================================================================
THE TWO GATES
=============================================================================
stem_detector.py rejects a contour unless BOTH hold:

    colour     h_min <= H <= h_max, S >= s_min, V >= v_min   (cv2.inRange)
    geometry   area >= min_area_px  AND  height/width >= min_aspect

The colour gate is the one with a comment explaining it, so it is the one
people check. The geometry gate is an unstated assumption about the SHAPE of
the weed, and it is the one that broke.

=============================================================================
WHAT A DOWNWARD-PITCHED CAMERA CAN ACTUALLY SEE
=============================================================================
The camera sits 0.132 m up and is pitched 25 degrees down, with a 46.8 degree
vertical field of view. So the TOP edge of the image points

    -25 + 46.8/2 = -1.6 degrees

that is, still downward. A ray that only ever descends cannot see anything
much above the camera's own height, and the highest visible point at range d
is

    z_max(d) = camera_height - d * tan(1.6 deg)

At 2 m that is 0.076 m. The weeds are 0.315 m tall. So beyond about a metre
the camera sees only the bottom of the plant -- and revision 6 put a rosette
of six discs of radius 0.045 down there at z = 0.02. The visible silhouette
is therefore WIDE AND FLAT exactly where the aspect test demands TALL AND
THIN, and every detection is thrown away.

Revision 5 survived this because its weed was a bare stem: the visible slice
was a narrow vertical sliver, which passes an aspect test at any range. The
rosette is what changed, and no colour moved at all -- which is why staring
at the HSV numbers found nothing.

This tool reports the visible silhouette at each range, and --sweep searches
the camera pitch for a value that keeps the whole plant in frame out to the
ranges the mission searches from, without losing sight of the ground at the
spray standoff. Those two pull in opposite directions, which is the real
design constraint and is worth a slide.
"""

from __future__ import annotations

import argparse
import colorsys
import math
import os
import re
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

FAILED = 0
WARNED = 0

# material ambient by diffuse colour, filled in while parsing the world
AMBIENTS: dict = {}

# HOW BRIGHT A SURFACE ACTUALLY COMES OUT
#
# The first version of this tool compared the detector's window against raw
# <diffuse> values. That is not what the camera sees. Gazebo renders roughly
#
#     pixel = material_ambient * scene_ambient + material_diffuse * k
#
# where k folds in the sun's intensity and the angle the surface makes to it.
# The scene ambient here is 0.55, which is bright, and k varies over the run
# as the robot moves around a plant.
#
# That mattered. The decoy's foliage had hue 37.3, dead centre of the weed
# window, and was excluded ONLY by the value floor: 133 against a floor of
# 150 in raw diffuse terms. Add the ambient and it renders at 165 and the
# robot sprays the plant it is supposed to ignore. The margin was never real.
#
# So every colour verdict is now taken across a range of k, and a material
# whose verdict CHANGES over that range is a failure rather than a pass. Hue
# survives lighting; a brightness threshold does not, and anything relying on
# one is a bug waiting for a sunny day.
SCENE_AMBIENT = 0.55
K_RANGE = (0.6, 0.8, 1.0, 1.2, 1.4)


def rendered_hsv(rgb, k):
    amb = AMBIENTS.get(rgb, (0.0, 0.0, 0.0))
    c = tuple(min(1.0, amb[i] * SCENE_AMBIENT + rgb[i] * k) for i in range(3))
    h, s, v = colorsys.rgb_to_hsv(*c)
    return h * 179.0, s * 255.0, v * 255.0

SEARCH_LO, SEARCH_HI = 0.6, 3.0          # the band the mission searches in
RANGES = [0.30, 0.60, 1.00, 1.50, 2.00, 3.00, 4.00]


def check(ok: bool, label: str, detail: str = "") -> bool:
    global FAILED
    if ok:
        print(f"  PASS  {label}")
    else:
        FAILED += 1
        print(f"  FAIL  {label}")
    if detail:
        print(f"        {detail}")
    return ok


def warn(label: str, detail: str = "") -> None:
    global WARNED
    WARNED += 1
    print(f"  WARN  {label}")
    if detail:
        print(f"        {detail}")


# ---------------------------------------------------------------------------
# Reading the files we are comparing
# ---------------------------------------------------------------------------
def detector_params(launch_path: str) -> dict:
    src = open(launch_path).read()
    m = re.search(r'executable="stem_detector".*?\n\s*\)\,', src, re.S)
    block = m.group(0) if m else src
    out = {}
    for key in ("h_min", "h_max", "s_min", "v_min", "min_area_px",
                "min_aspect", "camera_height", "camera_pitch", "camera_x"):
        mm = re.search(rf'"{key}"\s*:\s*([-\d.]+)', block)
        if mm:
            out[key] = float(mm.group(1))
    return out


def detector_defaults(detector_path: str) -> dict:
    src = open(detector_path).read()
    out = {}
    for key in ("camera_height", "camera_x", "min_area_px", "min_aspect",
                "h_min", "h_max", "s_min", "v_min",
                "target_base_height", "target_radius", "merge_px", "open_px"):
        m = re.search(rf'declare_parameter\("{key}",\s*([-\d.]+)\)', src)
        if m:
            out[key] = float(m.group(1))
    m = re.search(r'declare_parameter\("camera_pitch",\s*([-\d.]+)\s*\*\s*math\.pi\s*/\s*180', src)
    if m:
        out["camera_pitch"] = float(m.group(1)) * math.pi / 180.0
    return out


def xacro_camera(sensors_path: str) -> dict:
    """The camera mount as the ROBOT actually has it, from the xacro."""
    src = open(sensors_path).read()
    out = {}
    m = re.search(r'name="cam_pitch"\s+value="\$\{([\d.]+)\s*\*\s*pi\s*/\s*180', src)
    if m:
        out["cam_pitch"] = float(m.group(1)) * math.pi / 180.0
    m = re.search(r'name="cam_x"\s+value="\$\{([^}"]+)\}"', src)
    if m:
        out["cam_x_expr"] = m.group(1).strip()
    fov = float(re.search(r"<horizontal_fov>([\d.]+)</horizontal_fov>", src).group(1))
    w = int(re.search(r"<width>(\d+)</width>", src).group(1))
    h = int(re.search(r"<height>(\d+)</height>", src).group(1))
    fx = (w / 2.0) / math.tan(fov / 2.0)
    out.update({"w": w, "h": h, "fov": fov, "fx": fx, "fy": fx,
                "cx": w / 2.0, "cy": h / 2.0,
                "vfov": 2.0 * math.atan((h / 2.0) / fx)})
    return out


def rgb_to_ocv_hsv(r: float, g: float, b: float):
    h, s, v = colorsys.rgb_to_hsv(r, g, b)
    return h * 179.0, s * 255.0, v * 255.0


def parse_world(path: str):
    """
    Returns (targets, decoy, others).

    targets  visuals named weed_* inside the weeds model -- must be DETECTED
    decoy    visuals named decoy_* -- must be REJECTED, that is its whole job
    others   every distinct material elsewhere in the world
    """
    root = ET.parse(path).getroot()
    world = root.find("world") if root.find("world") is not None else root

    targets, decoy, others = [], [], {}
    for model in world.iter("model"):
        mname = model.get("name", "")
        for vis in model.iter("visual"):
            dif = vis.find("./material/diffuse")
            if dif is None or not dif.text:
                continue
            rgb = tuple(round(float(x), 4) for x in dif.text.split()[:3])
            amb_el = vis.find("./material/ambient")
            amb = tuple(round(float(x), 4) for x in amb_el.text.split()[:3]) \
                if amb_el is not None and amb_el.text else (0.0, 0.0, 0.0)
            AMBIENTS[rgb] = amb
            vname = vis.get("name", "?")
            if mname == "weeds":
                cyl = vis.find("./geometry/cylinder")
                if cyl is None:
                    continue
                pose_el = vis.find("pose")
                pose = tuple(float(x) for x in pose_el.text.split()) \
                    if pose_el is not None else (0, 0, 0, 0, 0, 0)
                rec = {"name": vname, "pose": pose,
                       "r": float(cyl.find("radius").text),
                       "length": float(cyl.find("length").text), "rgb": rgb}
                (decoy if vname.startswith("decoy") else targets).append(rec)
            else:
                others.setdefault(rgb, []).append(f"{mname}/{vname}")
    return targets, decoy, others


# ---------------------------------------------------------------------------
# Projection
# ---------------------------------------------------------------------------
def rot_xyz(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp,     cp * sr,                cp * cr))


def cylinder_points(vis, n: int = 24):
    x, y, z, roll, pitch, yaw = vis["pose"]
    R = rot_xyz(roll, pitch, yaw)
    r, L = vis["r"], vis["length"]
    pts = []
    for cap in (-L / 2.0, L / 2.0):
        for i in range(n):
            a = 2.0 * math.pi * i / n
            lx, ly, lz = r * math.cos(a), r * math.sin(a), cap
            pts.append((x + R[0][0] * lx + R[0][1] * ly + R[0][2] * lz,
                        y + R[1][0] * lx + R[1][1] * ly + R[1][2] * lz,
                        z + R[2][0] * lx + R[2][1] * ly + R[2][2] * lz))
    return pts


def silhouette(pts, stem_xy, dist, pitch, cam_x, cam_h, K):
    """
    Bounding box of the plant as the camera sees it, clipped to the image.
    Returns (w_px, h_px, fraction_of_points_in_frame) or None.
    """
    us, vs, seen, total = [], [], 0, 0
    for (wx, wy, wz) in pts:
        total += 1
        bx, by, bz = wx - stem_xy[0] + dist, wy - stem_xy[1], wz
        dx, dy, dz = bx - cam_x, by, bz - cam_h
        cxv = math.cos(pitch) * dx - math.sin(pitch) * dz
        cyv = dy
        czv = math.sin(pitch) * dx + math.cos(pitch) * dz
        xo, yo, zo = -cyv, -czv, cxv
        if zo <= 1e-6:
            continue
        u = K["fx"] * xo / zo + K["cx"]
        v = K["fy"] * yo / zo + K["cy"]
        if not (0 <= u < K["w"] and 0 <= v < K["h"]):
            continue
        seen += 1
        us.append(u)
        vs.append(v)
    if seen < 3:
        return None
    w, h = max(us) - min(us), max(vs) - min(vs)
    if w <= 0.5 or h <= 0.5:
        return None
    return (w, h, seen / total)


def plant_groups(targets):
    stems = [v for v in targets if v["name"].endswith("_stem")]
    out = []
    for s in stems:
        tag = s["name"].rsplit("_", 1)[0]
        parts = [v for v in targets if v["name"].startswith(tag + "_")]
        out.append((tag, s, parts))
    return out


def near_ground(pitch, cam_x, cam_h, K):
    """Distance from base_link to the nearest ground the camera can see."""
    ang = pitch + K["vfov"] / 2.0
    return cam_x + cam_h / math.tan(ang)


def full_plant_range(pitch, cam_h, K, plant_top):
    """Furthest distance at which the plant top is still inside the frame."""
    top_elev = K["vfov"] / 2.0 - pitch      # +ve means above horizontal
    if top_elev >= 0:
        return float("inf")
    rise = plant_top - cam_h
    if rise <= 0:
        return float("inf")
    return rise / math.tan(-top_elev) if math.tan(-top_elev) > 0 else 0.0



# ---------------------------------------------------------------------------
# Route clearance
# ---------------------------------------------------------------------------
ROBOT_R = 0.254          # centre to the outermost foot, from the URDF stance


def route_from_launch(launch_path: str):
    """Pull patrol_waypoints out of farm.launch.py, ignoring its comments."""
    src = open(launch_path).read()
    m = re.search(r'"patrol_waypoints"\s*:\s*\[(.*?)\]', src, re.S)
    if not m:
        return []
    body = "\n".join(l.split("#")[0] for l in m.group(1).splitlines())
    nums = [float(v) for v in re.findall(r"-?\d+\.\d+", body)]
    return [(nums[i], nums[i + 1]) for i in range(0, len(nums) - 1, 2)]


def seg_distance(p, a, b):
    """Distance from point p to the segment a-b."""
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def plant_footprints(path: str):
    """Every plant in the world as (name, centre, radius) in the ground plane."""
    root = ET.parse(path).getroot()
    world = root.find("world") if root.find("world") is not None else root
    out = []
    for model in world.iter("model"):
        mname = model.get("name", "")
        if mname not in ("weeds", "crop_rows"):
            continue
        groups = {}
        for vis in model.iter("visual"):
            pe = vis.find("pose")
            cyl = vis.find("./geometry/cylinder")
            if pe is None:
                continue
            v = [float(a) for a in pe.text.split()]
            r = float(cyl.find("radius").text) if cyl is not None else 0.0
            tag = vis.get("name", "?").rsplit("_", 1)[0]
            groups.setdefault(tag, []).append((v[0], v[1], r))
        for tag, ps in groups.items():
            cx = sum(a for a, _, _ in ps) / len(ps)
            cy = sum(b for _, b, _ in ps) / len(ps)
            rad = max(math.hypot(a - cx, b - cy) + r for a, b, r in ps)
            out.append((f"{mname}/{tag}", (cx, cy), rad))
    return out



# Top of the soil bed. Anything below this is buried and the renderer never
# shows it, so it must not contribute to the silhouette. Leaving it in was
# what made the first version of this check disagree with reality: the weed's
# rosette discs stand nearly upright and reach 0.023 m BELOW the surface.
Z_SOIL = 0.015


def bbox_uv(pts, stem_xy, dist, pitch, cam_x, cam_h, K):
    """Image bounding box of the visible points: (umin, vmin, umax, vmax)."""
    us, vs = [], []
    for (wx, wy, wz) in pts:
        if wz < Z_SOIL:
            continue
        bx, by, bz = wx - stem_xy[0] + dist, wy - stem_xy[1], wz
        dx, dy, dz = bx - cam_x, by, bz - cam_h
        cxv = math.cos(pitch) * dx - math.sin(pitch) * dz
        cyv = dy
        czv = math.sin(pitch) * dx + math.cos(pitch) * dz
        xo, yo, zo = -cyv, -czv, cxv
        if zo <= 1e-6:
            continue
        u = K["fx"] * xo / zo + K["cx"]
        v = K["fy"] * yo / zo + K["cy"]
        if 0 <= u < K["w"] and 0 <= v < K["h"]:
            us.append(u)
            vs.append(v)
    if len(us) < 3:
        return None
    return (min(us), min(vs), max(us), max(vs))


def solver_ground_point(u, v, pitch, cam_x, cam_h, K, z_base, radius):
    """Exactly what stem_detector.ground_point() computes, for checking."""
    rx = (u - K["cx"]) / K["fx"]
    ry = (v - K["cy"]) / K["fy"]
    cxv, cyv, czv = 1.0, -rx, -ry
    bx = math.cos(pitch) * cxv + math.sin(pitch) * czv
    by = cyv
    bz = -math.sin(pitch) * cxv + math.cos(pitch) * czv
    if bz > -1e-6:
        return None
    h = cam_h - z_base
    if h <= 0:
        return None
    t = h / (-bz)
    gx, gy = cam_x + t * bx, t * by
    if radius > 0:
        dx, dy = gx - cam_x, gy
        d = math.hypot(dx, dy)
        if d > 1e-6:
            gx += dx / d * radius
            gy += dy / d * radius
    return (gx, gy)



OPEN_PX = 3.0            # the MORPH_OPEN ellipse in stem_detector.on_image


def v_interval(vis, stem_xy, dist, pitch, cam_x, cam_h, K):
    """Vertical extent of one visual in the image, or None."""
    vs = []
    for (wx, wy, wz) in cylinder_points(vis):
        if wz < Z_SOIL:
            continue
        bx, by, bz = wx - stem_xy[0] + dist, wy - stem_xy[1], wz
        dx, dy, dz = bx - cam_x, by, bz - cam_h
        cxv = math.cos(pitch) * dx - math.sin(pitch) * dz
        czv = math.sin(pitch) * dx + math.cos(pitch) * dz
        xo, yo, zo = -dy, -czv, cxv
        if zo <= 1e-6:
            continue
        v = K["fy"] * yo / zo + K["cy"]
        if 0 <= v < K["h"]:
            vs.append(v)
    return (min(vs), max(vs)) if len(vs) >= 2 else None


def largest_vertical_gap(parts, stem_xy, dist, pitch, cam_x, cam_h, K,
                         drop_stem: bool):
    """
    Biggest vertical gap, in pixels, between the plant's surviving pieces.

    This is what the merging close has to bridge once the opening has eaten
    the stem. Without the stem the plant is a rosette and some flower discs
    with clear air between them, and each piece on its own is wider than it
    is tall.
    """
    spans = []
    for v in parts:
        if drop_stem and v["name"].endswith("_stem"):
            continue
        iv = v_interval(v, stem_xy, dist, pitch, cam_x, cam_h, K)
        if iv:
            spans.append(iv)
    if len(spans) < 2:
        return 0.0
    spans.sort()
    merged = [list(spans[0])]
    for a, b in spans[1:]:
        if a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return max((merged[i + 1][0] - merged[i][1]
                for i in range(len(merged) - 1)), default=0.0)


# ---------------------------------------------------------------------------
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=os.path.join(
        ROOT, "src", "hexapod_gazebo", "worlds", "hexapod_farm.world"))
    ap.add_argument("--launch", default=os.path.join(
        ROOT, "src", "hexapod_bringup", "launch", "farm.launch.py"))
    ap.add_argument("--detector", default=os.path.join(
        ROOT, "src", "hexapod_vision", "hexapod_vision", "stem_detector.py"))
    ap.add_argument("--sensors", default=os.path.join(
        ROOT, "src", "hexapod_description", "urdf", "hexapod.sensors.xacro"))
    ap.add_argument("--sweep", action="store_true",
                    help="search camera pitch for one that sees the plants")
    ap.add_argument("--pitch", type=float, default=None,
                    help="evaluate this pitch in degrees instead of the xacro's")
    args = ap.parse_args()

    print("=" * 78)
    print("VISION VERIFICATION : detector parameters against the world file")
    print("=" * 78)

    p = detector_defaults(args.detector)
    p.update(detector_params(args.launch))
    K = xacro_camera(args.sensors)
    targets, decoy, others = parse_world(args.world)

    pitch = math.radians(args.pitch) if args.pitch is not None else p["camera_pitch"]
    cam_x, cam_h = p["camera_x"], p["camera_height"]

    print(f"\nworld    {os.path.basename(args.world)}")
    print(f"camera   {K['w']}x{K['h']}, hfov {math.degrees(K['fov']):.0f} deg, "
          f"vfov {math.degrees(K['vfov']):.1f} deg, fx {K['fx']:.1f} px")
    print(f"mounted  x {cam_x:.3f} m, height {cam_h:.3f} m, "
          f"pitch {math.degrees(pitch):.1f} deg down")
    print(f"window   H {p['h_min']:.0f}..{p['h_max']:.0f}  S >= {p['s_min']:.0f}  "
          f"V >= {p['v_min']:.0f}  area >= {p['min_area_px']:.0f} px  "
          f"aspect >= {p['min_aspect']:.2f}")

    # ---------------------------------------------------- 0. the two files agree
    print("\n0. THE CAMERA MOUNT: does the detector believe the xacro?")
    if "cam_pitch" in K:
        check(abs(K["cam_pitch"] - p["camera_pitch"]) < 1e-6,
              "camera_pitch parameter equals cam_pitch in the xacro",
              f"xacro {math.degrees(K['cam_pitch']):.2f} deg, "
              f"detector {math.degrees(p['camera_pitch']):.2f} deg")
    else:
        warn("could not read cam_pitch from the xacro")

    # ---------------------------------------------------------------- 1. colour
    print("\n1. COLOUR: the weeds pass, the decoy and the field do not")

    def admits_at(rgb, k):
        H, S, V = rendered_hsv(rgb, k)
        return (p["h_min"] <= H <= p["h_max"] and S >= p["s_min"]
                and V >= p["v_min"]), (H, S, V)

    def admits(rgb):
        """Verdict across the whole lighting range, plus a stability flag."""
        verdicts = [admits_at(rgb, k) for k in K_RANGE]
        oks = [v[0] for v in verdicts]
        mid = verdicts[len(verdicts) // 2][1]
        return all(oks), mid, (any(oks) != all(oks))

    tcols = {}
    for v in targets:
        tcols.setdefault(v["rgb"], []).append(v["name"])
    n_admit = 0
    for rgb, names in sorted(tcols.items()):
        ok, (H, S, V), unstable = admits(rgb)
        n_admit += len(names) if ok else 0
        if unstable:
            check(False, f"weed material {rgb} verdict DEPENDS ON LIGHTING",
                  f"H {H:.1f} S {S:.0f} V {V:.0f}: admitted at some light levels "
                  f"and not others. Discriminate on hue, not brightness.")
        elif ok:
            check(True, f"weed material {rgb} admitted at every light level "
                        f"({len(names)} surfaces)",
                  f"H {H:.1f}  S {S:.0f}  V {V:.0f}")
        else:
            warn(f"weed material {rgb} NOT admitted ({len(names)} surfaces)",
                 f"H {H:.1f}  S {S:.0f}  V {V:.0f} -- lower leaves, not required")
    check(n_admit > 0, f"{n_admit} weed surfaces are visible to the detector")

    dcols = {}
    for v in decoy:
        dcols.setdefault(v["rgb"], []).append(v["name"])
    for rgb, names in sorted(dcols.items()):
        ok, (H, S, V), unstable = admits(rgb)
        check(not ok and not unstable,
              f"decoy material {rgb} rejected at every light level "
              f"({len(names)} surfaces)",
              f"H {H:.1f}  S {S:.0f}  V {V:.0f}"
              + ("   <-- rejected only at some light levels" if unstable else ""))

    bad = [(rgb, n) for rgb, n in others.items()
           if admits(rgb)[0] or admits(rgb)[2]]
    check(not bad, f"all {len(others)} non-weed materials in the field rejected",
          "" if not bad else f"{bad[0][0]} on e.g. {bad[0][1][0]}")

    worst = None
    for rgb in others:
        H, S, V = rendered_hsv(rgb, 1.0)
        if S >= p["s_min"] and V >= p["v_min"]:
            d = min(abs(H - p["h_min"]), abs(H - p["h_max"]))
            if worst is None or d < worst[0]:
                worst = (d, rgb, H, S, V)
    if worst:
        d, rgb, H, S, V = worst
        check(d >= 3.0, "hue margin to the nearest admissible non-weed material",
              f"{d:.1f} units: {rgb} at H {H:.1f} S {S:.0f} V {V:.0f}"
              + ("  <-- one edit away from a false positive" if d < 3.0 else ""))

    # -------------------------------------------------------------- 2. geometry
    print("\n2. GEOMETRY: does a weed clear the area and aspect gates?")
    plants = plant_groups(targets)
    print(f"        {len(plants)} weeds and {len(plant_groups(decoy))} decoy, "
          f"{len(targets)} target visuals")

    # only the surfaces the colour gate admits form the blob
    def visible_pts(parts):
        pts = []
        for v in parts:
            if admits(v["rgb"])[0]:
                pts.extend(cylinder_points(v))
        return pts

    tag, stem, parts = plants[0]
    top = max(v["pose"][2] + v["length"] / 2.0 for v in parts)
    pts = visible_pts(parts)
    stem_xy = (stem["pose"][0], stem["pose"][1])

    print(f"        {tag}: {len(parts)} visuals, top of plant at z = {top:.3f} m")
    print(f"        camera sees ground from {near_ground(pitch, cam_x, cam_h, K):.2f} m out;"
          f" whole plant in frame to {full_plant_range(pitch, cam_h, K, top):.2f} m")
    print()
    print("        range    width  height   aspect    area    visible   verdict")
    print("        (m)      (px)    (px)              (px)    of plant")
    print("        " + "-" * 64)

    rows = []
    for d in RANGES:
        s = silhouette(pts, stem_xy, d, pitch, cam_x, cam_h, K)
        if s is None:
            print(f"        {d:4.2f}       --      --       --      --        --   not visible")
            rows.append((d, None))
            continue
        w, h, frac = s
        asp, area = h / w, w * h
        ok = asp >= p["min_aspect"] and area >= p["min_area_px"]
        print(f"        {d:4.2f}   {w:7.1f} {h:7.1f}   {asp:6.2f} {area:8.0f}   "
              f"{frac*100:5.0f}%   {'detected' if ok else 'REJECTED'}")
        rows.append((d, (w, h, asp, area, frac)))

    searched = [r for r in rows if SEARCH_LO <= r[0] <= SEARCH_HI]
    bad_asp = [r for r in searched if r[1] is None or r[1][2] < p["min_aspect"]]
    bad_area = [r for r in searched if r[1] is None or r[1][3] < p["min_area_px"]]

    print()
    check(not bad_area, f"area >= {p['min_area_px']:.0f} px across {SEARCH_LO}-{SEARCH_HI} m",
          "" if not bad_area else "fails at " + ", ".join(f"{r[0]:.2f} m" for r in bad_area))
    check(not bad_asp, f"aspect >= {p['min_aspect']:.2f} across {SEARCH_LO}-{SEARCH_HI} m",
          "" if not bad_asp else "fails at " + ", ".join(
              f"{r[0]:.2f} m ({'not visible' if r[1] is None else format(r[1][2], '.2f')})"
              for r in bad_asp))

    ng = near_ground(pitch, cam_x, cam_h, K)
    check(ng <= 0.30, "the ground at the 0.30 m spray standoff is in frame",
          f"nearest visible ground is {ng:.2f} m from base_link")

    # ------------------------------------------- 2b. does the plant stay one blob
    print("\n2b. MORPHOLOGY: is the plant still ONE contour after filtering?")
    merge_px = p.get("merge_px", 0.0)
    stem_w_at = lambda d: 2.0 * stem["r"] * K["fx"] / d
    d_stem = 2.0 * stem["r"] * K["fx"] / OPEN_PX
    print(f"        stem is {2*stem['r']*1000:.0f} mm; the {OPEN_PX:.0f} px opening "
          f"erases it beyond {d_stem:.2f} m")
    print(f"        merging close kernel is {merge_px:.0f} px")
    print()
    print("        range   stem px   survives?   gap to bridge   bridged?")
    print("        " + "-" * 56)
    morph_bad = []
    for d in (0.60, 1.00, 1.50, 2.00, 2.50, 3.00):
        sw = stem_w_at(d)
        alive = sw >= OPEN_PX
        gap = largest_vertical_gap(parts, stem_xy, d, pitch, cam_x, cam_h, K,
                                   drop_stem=not alive)
        ok = alive or gap <= merge_px
        if not ok:
            morph_bad.append((d, gap))
        print(f"        {d:4.2f}   {sw:7.1f}   {'yes' if alive else 'NO ':>9s}   "
              f"{gap:13.1f}   {'yes' if ok else 'NO'}")
    print()
    check(not morph_bad,
          "the plant survives as one contour across the search band",
          "" if not morph_bad else
          "fragments at " + ", ".join(f"{d:.2f} m (gap {g:.0f} px)"
                                      for d, g in morph_bad)
          + ". Each piece is wider than it is tall, so the aspect gate "
            "discards a plant in plain view.")

    # --------------------------------------------------------- 3. range accuracy
    print("\n3. RANGE: does the solver put the weed where the weed is?")
    zb = p.get("target_base_height", 0.0)
    rad = p.get("target_radius", 0.0)
    print(f"        solving for the plane z = {zb:.3f} m, "
          f"plant radius {rad:.3f} m")
    print()
    print("        true range   estimated   error     (error is bias, not noise:")
    print("        (m)          (m)         (cm)       nothing here is random)")
    print("        " + "-" * 60)
    rng_bad = []
    for d in (0.60, 1.00, 1.50, 2.00, 2.50, 3.00):
        bb = bbox_uv(pts, stem_xy, d, pitch, cam_x, cam_h, K)
        if bb is None:
            print(f"        {d:5.2f}          not visible")
            continue
        umin, vmin, umax, vmax = bb
        if vmax >= K["h"] - 2:
            print(f"        {d:5.2f}          base below the frame, "
                  f"no position published")
            continue
        g = solver_ground_point((umin + umax) / 2.0, vmax,
                                pitch, cam_x, cam_h, K, zb, rad)
        if g is None:
            print(f"        {d:5.2f}          ray never reaches the plane")
            continue
        err = math.hypot(g[0] - d, g[1])
        rng_bad.append((d, err))
        print(f"        {d:5.2f}        {g[0]:7.2f}     {err*100:6.1f}")
    print()
    if rng_bad:
        worst = max(e for _, e in rng_bad)
        check(worst < 0.10,
              "range error under 10 cm at every distance the mission uses",
              f"worst is {worst*100:.1f} cm"
              + ("   <-- the solver's ground plane is wrong; every target lands "
                 "past the plant" if worst >= 0.10 else ""))

    # ------------------------------------------------------- 4. route clearance
    print("\n4. ROUTE: does the robot drive over anything?")
    route = route_from_launch(args.launch)
    if not route:
        warn("no patrol_waypoints in the launch file", "nothing to check")
    else:
        print(f"        {len(route)} waypoints, "
              f"{sum(math.dist(route[i], route[i+1]) for i in range(len(route)-1)):.2f} m of travel")
        plants = plant_footprints(args.world)
        worst = []
        for name, centre, rad in plants:
            need = ROBOT_R + rad
            d = min(seg_distance(centre, route[i], route[i + 1])
                    for i in range(len(route) - 1))
            worst.append((d - need, name, d, need))
        worst.sort()
        for slack, name, d, need in worst[:4]:
            check(slack >= 0.0,
                  f"clears {name}",
                  f"route passes {d:.3f} m from it, needs {need:.3f} m "
                  f"({'margin' if slack >= 0 else 'SHORT BY'} {abs(slack):.3f} m)")
        n_ok = sum(1 for s, *_ in worst if s >= 0.0)
        print(f"        {n_ok} of {len(worst)} plants cleared; "
              f"tightest margin {worst[-1][0]:.3f} m is at {worst[-1][1]}"
              if False else
              f"        {n_ok} of {len(worst)} plants cleared")

    # ----------------------------------------------------------------- sweep
    if args.sweep:
        print("\n5. SWEEP: which camera pitch sees the plants AND the standoff?")
        print("        pitch   near ground   full plant   worst aspect   worst")
        print("        (deg)   (m)           to (m)       0.6-3.0 m      area")
        print("        " + "-" * 64)
        best = []
        for deg in range(8, 31):
            th = math.radians(deg)
            asps, areas = [], []
            for d in RANGES:
                if not (SEARCH_LO <= d <= SEARCH_HI):
                    continue
                s = silhouette(pts, stem_xy, d, th, cam_x, cam_h, K)
                if s is None:
                    asps.append(0.0)
                    areas.append(0.0)
                else:
                    w, h, _ = s
                    asps.append(h / w)
                    areas.append(w * h)
            ng2 = near_ground(th, cam_x, cam_h, K)
            fpr = full_plant_range(th, cam_h, K, top)
            wa, war = min(asps), min(areas)
            flag = ""
            if ng2 <= 0.30 and wa >= p["min_aspect"] and war >= p["min_area_px"]:
                flag = "  <-- works as-is"
                best.append((deg, wa, ng2))
            print(f"        {deg:4d}    {ng2:8.2f}      {fpr:8.2f}     {wa:8.2f}     "
                  f"{war:8.0f}{flag}")
        print()
        if best:
            print(f"        {len(best)} pitch values satisfy both constraints "
                  f"with the CURRENT min_aspect of {p['min_aspect']:.2f}.")
        else:
            print("        No pitch satisfies both with the current min_aspect.")
            print("        The two constraints are in genuine conflict: pitching up to")
            print("        see the top of the plant at range lifts the near ground out")
            print("        of frame at the spray standoff. Either lower min_aspect, or")
            print("        raise the camera, or accept detection only at close range.")

    print("\n" + "=" * 78)
    if FAILED:
        print(f" FAILED: {FAILED}" + (f"   ({WARNED} warnings)" if WARNED else ""))
    else:
        print(" all checks passed" + (f", {WARNED} warnings" if WARNED else ""))
    print("=" * 78)
    return 1 if FAILED else 0


if __name__ == "__main__":
    raise SystemExit(main())
