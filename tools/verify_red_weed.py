#!/usr/bin/env python3
"""
verify_red_weed.py : will the robot find, range and spray the RED weed?

    python3 tools/verify_red_weed.py

No simulator, no ROS install needed (ROS imports are stubbed). Four checks:

  1. COLOUR  every material in the farm world and on the robot, rendered
             from fully shaded to fully lit, against config/farm/
             detector_red.yaml. The red flower must pass at EVERY light level
             (the camera sees its unlit underside), everything else must fail.
  2. DETECT  the real stem_detector.py, fed synthetic camera frames of the
             field rendered from the lane, must report the red weed and not
             the yellow plants, at the right place in the world.
  3. REACH   the lane passes the weed within the nozzle's spray_reach.
  4. JET     jet_geometry() in stem_mission.py points +Z at the weed.
"""

from __future__ import annotations

import ast
import colorsys
import math
import os
import re
import sys
import types
import xml.etree.ElementTree as ET

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, "src", "hexapod_gazebo", "worlds", "hexapod_farm.world")
LAUNCH = os.path.join(ROOT, "src", "hexapod_bringup", "launch", "farm.launch.py")
FAILED = 0


def check(ok, label, detail=""):
    global FAILED
    print(f"  {'PASS' if ok else 'FAIL'}  {label}")
    if detail:
        print(f"        {detail}")
    if not ok:
        FAILED += 1


def launch_dict(name):
    tree = ast.parse(open(LAUNCH).read())
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == name:
            return ast.literal_eval(node.value)
    raise KeyError(name)


sys.path.insert(0, os.path.join(ROOT, "tools"))
import farm_params  # noqa: E402
P = farm_params.detector("red")
M = farm_params.mission("red")


def admits(h, s, v):
    lo, hi = P["h_min"], P["h_max"]
    hue_ok = (lo <= h <= hi) if lo <= hi else (h >= lo or h <= hi)
    return hue_ok and s >= P["s_min"] and v >= P["v_min"]


def hsv(rgb):
    h, s, v = colorsys.rgb_to_hsv(*rgb)
    return round(h * 179.0) % 180, s * 255.0, v * 255.0


# --------------------------------------------------------------- world parse
def materials():
    root = ET.parse(WORLD).getroot()
    out = {}
    for vis in root.iter("visual"):
        mat = vis.find("material")
        if mat is None or mat.find("diffuse") is None:
            continue
        d = tuple(float(x) for x in mat.find("diffuse").text.split()[:3])
        a = mat.find("ambient")
        a = tuple(float(x) for x in a.text.split()[:3]) if a is not None else d
        out.setdefault((d, a), []).append(vis.get("name"))
    return out


def plant(prefix):
    """(name, xyz, radius, colour) of every disc / stem of a plant."""
    root = ET.parse(WORLD).getroot()
    parts = []
    for vis in root.iter("visual"):
        n = vis.get("name", "")
        if not n.startswith(prefix):
            continue
        pose = [float(x) for x in vis.find("pose").text.split()]
        cyl = vis.find("geometry/cylinder")
        if cyl is None:
            continue
        r = float(cyl.find("radius").text)
        L = float(cyl.find("length").text)
        d = tuple(float(x) for x in vis.find("material/diffuse").text.split()[:3])
        parts.append((n, pose, r, L, d))
    return parts


# ------------------------------------------------------------- 1. colour
print("=" * 72)
print("RED WEED VERIFICATION")
print("=" * 72)
print(f"window  H {P['h_min']}..179 + 0..{P['h_max']}  S >= {P['s_min']}  "
      f"V >= {P['v_min']}")
print("\n1. COLOUR")
SCENE_AMB = 0.55
KS = (0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4)
ROBOT = {"coxa_orange": (0.90, 0.45, 0.10), "femur_blue": (0.15, 0.45, 0.80),
         "tibia_green": (0.20, 0.65, 0.35), "body_grey": (0.25, 0.25, 0.28),
         "nozzle_brass": (0.78, 0.62, 0.25)}
red_ok, bad = True, []
for (d, a), names in materials().items():
    verdicts = {admits(*hsv(tuple(min(1.0, a[i] * SCENE_AMB + d[i] * k)
                                  for i in range(3)))) for k in KS}
    is_red = any(n.startswith("decoy") and "_fl" in n for n in names)
    if is_red:
        red_ok = verdicts == {True}
    elif True in verdicts:
        bad.append(names[0])
check(red_ok, "red flower admitted at every light level, shaded to full sun")
check(not bad, "every other material in the field rejected", ", ".join(bad[:5]))
rb = [n for n, c in ROBOT.items()
      if any(admits(*hsv(tuple(min(1.0, c[i] * k) for i in range(3))))
             for k in KS)]
check(not rb, "the robot's own legs and nozzle rejected", ", ".join(rb))

# ------------------------------------------------------------- 2. detect
print("\n2. DETECT: real stem_detector.py on synthetic frames")


def stub_ros():
    class Param:
        def __init__(self, v): self.value = v

    class Node:
        def __init__(self, name):
            self._p, self.pubs = {}, {}

        def declare_parameter(self, k, v):
            self._p.setdefault(k, v)
            return Param(self._p[k])

        def get_parameter(self, k): return Param(self._p[k])

        def create_publisher(self, t, topic, q):
            rec = types.SimpleNamespace(msgs=[])
            rec.publish = rec.msgs.append
            self.pubs[topic] = rec
            return rec

        def create_subscription(self, *a, **k): pass

        def get_logger(self):
            return types.SimpleNamespace(info=lambda *a, **k: None,
                                         warn=lambda *a, **k: None)

    def ns(**kw): return types.SimpleNamespace(**kw)

    class Msg:
        def __init__(self, **kw):
            self.header = ns(stamp=0, frame_id="")
            self.point = ns(x=0.0, y=0.0, z=0.0)
            for k, v in kw.items():
                setattr(self, k, v)

    class Bridge:
        def imgmsg_to_cv2(self, m, desired_encoding=None): return m.data
        def cv2_to_imgmsg(self, a, encoding=None): return Msg(data=a)

    mods = {
        "rclpy": ns(), "rclpy.node": ns(Node=Node),
        "cv_bridge": ns(CvBridge=Bridge),
        "geometry_msgs": ns(), "geometry_msgs.msg": ns(PointStamped=Msg),
        "sensor_msgs": ns(), "sensor_msgs.msg": ns(CameraInfo=Msg, Image=Msg),
        "std_msgs": ns(), "std_msgs.msg": ns(Bool=Msg, Float32=Msg),
    }
    sys.modules.update(mods)


stub_ros()
sys.path.insert(0, os.path.join(ROOT, "src", "hexapod_vision"))
from hexapod_vision.stem_detector import StemDetector   # noqa: E402

W, H = 640, 480
FOV = float(re.search(r"<horizontal_fov>([\d.]+)<", open(os.path.join(
    ROOT, "src", "hexapod_description", "urdf", "hexapod.sensors.xacro")).read()).group(1))
FX = (W / 2) / math.tan(FOV / 2)


def make_detector():
    det = StemDetector()
    for k, v in P.items():
        det._p[k] = v
    det.on_camera_info(types.SimpleNamespace(k=[FX, 0, W / 2, 0, FX, H / 2, 0, 0, 1],
                                             width=W, height=H))
    return det


def render(det, rx, ry, yaw, parts, rng):
    """Project sampled points of every plant part into the camera."""
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = (int(0.11 * 200), int(0.18 * 200), int(0.26 * 200))   # soil, BGR
    th = det._p["camera_pitch"]
    ch = det._p["camera_height"]
    camx = det._p["camera_x"]
    for name, pose, r, L, col in parts:
        x0, y0, z0 = pose[:3]
        pts = []
        if L > 0.1:     # stem: a vertical line
            for z in np.arange(z0 - L / 2, z0 + L / 2, 0.003):
                for a in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                    pts.append((x0 + r * math.cos(a), y0 + r * math.sin(a), z))
        else:           # disc
            for rr in np.arange(0, r, 0.0015):
                for a in np.linspace(0, 2 * math.pi, max(6, int(rr * 4000)),
                                     endpoint=False):
                    pts.append((x0 + rr * math.cos(a), y0 + rr * math.sin(a), z0))
        # flower undersides seen from below are ambient-lit only
        shade = 0.30 if (name.startswith("decoy") and "_fl" in name) else 0.8
        bgr = tuple(int(255 * min(1.0, c * shade + 0.02)) for c in col[::-1])
        c, s = math.cos(yaw), math.sin(yaw)
        for (wx, wy, wz) in pts:
            bx = c * (wx - rx) + s * (wy - ry) - camx
            by = -s * (wx - rx) + c * (wy - ry)
            bz = wz - ch
            cxv = math.cos(th) * bx - math.sin(th) * bz
            czv = math.sin(th) * bx + math.cos(th) * bz
            if cxv <= 0.02:
                continue
            u = W / 2 + FX * (-by) / cxv
            v = H / 2 + FX * (-czv) / cxv
            if 0 <= u < W and 0 <= v < H:
                img[int(v), int(u)] = bgr
    noise = rng.normal(0, 0.007 * 255, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


red = plant("decoy")
yellow = plant("weed_")
truths = [tuple(p[1][:2]) for p in red if p[0].endswith("_stem")]
check(len(truths) == 2, f"{len(truths)} red weeds in the world",
      ", ".join(f"({t[0]:.2f}, {t[1]:.2f})" for t in truths))
rng = np.random.default_rng(0)
det = make_detector()
lane_y = M["patrol_waypoints"][1]
errs, false_hits, seen = [], 0, set()
print(f"        robot on the lane y = {lane_y}, heading down the row")
for rx in (0.4, 0.8, 1.2, 1.6, 2.0, 2.4, 2.8):
    det.pubs["/stem/position"].msgs.clear()
    frame = render(det, rx, lane_y, 0.0, red + yellow, rng)
    det.on_image(types.SimpleNamespace(data=frame, header=types.SimpleNamespace(stamp=0)))
    world = [(rx + m.point.x, lane_y + m.point.y)
             for m in det.pubs["/stem/position"].msgs]
    line = []
    for w in world:
        t = min(truths, key=lambda t: math.dist(w, t))
        e = math.dist(w, t)
        if e < 0.25:
            rng_m = math.dist((rx, lane_y), t)
            # Pixel quantisation grows with range: one pixel at 2.6 m on the
            # flower head is several cm. Allow 8% of range, and 5 cm near.
            # The mission refines the stored position on every frame as it
            # closes in, so the far estimate only has to be good enough to
            # recognise the same plant again.
            errs.append(e / max(0.05, 0.08 * rng_m))
            seen.add(t)
            line.append(f"weed({t[0]:.2f}) err {e * 100:.1f} cm")
        else:
            false_hits += 1
            line.append(f"FALSE ({w[0]:.2f}, {w[1]:.2f})")
    print(f"        robot x={rx:.1f}  ->  " + ("; ".join(line) or "nothing"))
check(len(seen) == 2, f"both red weeds reported ({len(seen)} of 2)")
check(errs and max(errs) < 1.0,
      "every estimate within 8% of range (5 cm near) of the true plant",
      f"worst at {max(errs) * 100:.0f}% of that allowance" if errs else "")
check(false_hits == 0, "no yellow plant ever reported", f"{false_hits} false hits")

# ------------------------------------------------------------- 3. reach
print("\n3. REACH")
for t in truths:
    d_lane = abs(lane_y - t[1])
    check(0.343 < d_lane <= M["spray_reach"],
          f"weed ({t[0]:.2f}, {t[1]:.2f}): lane passes {d_lane:.2f} m away, "
          f"feet need > 0.343 m, nozzle reaches {M['spray_reach']:.2f} m")

# ------------------------------------------------------------- 3b. mission
print("\n3b. MISSION: turn to face each weed, then spray")
from hexapod_vision.stem_mission import MissionLogic, _pairs, wrap   # noqa: E402
L = MissionLogic(max_lin=M["max_linear_speed"], max_ang=M["max_angular_speed"],
                 standoff=M["standoff"], spray_time=M["spray_time"],
                 max_stems=M["max_stems"], safety_distance=M["safety_distance"],
                 waypoints=_pairs(M["patrol_waypoints"]),
                 waypoint_tol=M["waypoint_tol"], spray_reach=M["spray_reach"],
                 face_before_spray=M["face_before_spray"],
                 face_tol=math.radians(M["face_tol_deg"]),
                 face_timeout=M["face_timeout"])
x = y = yaw = t = 0.0
prev, spray_err, min_clear = None, [], 9.9
while t < 600 and L.state != "DONE":
    for w in truths:     # camera: 110 deg lens, 3.5 m
        b = wrap(math.atan2(w[1] - y, w[0] - x) - yaw)
        if math.dist((x, y), w) < 3.5 and abs(b) < math.radians(55):
            L.on_detection(w, t)
    vx, wz, _ = L.step(x, y, yaw, t)
    if L.state == "SPRAY" and prev != "SPRAY":
        spray_err.append(abs(math.degrees(wrap(
            math.atan2(L.target[1] - y, L.target[0] - x) - yaw))))
    prev = L.state
    min_clear = min(min_clear, *(math.dist((x, y), w) for w in truths))
    yaw += wz * 0.1
    x += vx * math.cos(yaw) * 0.1
    y += vx * math.sin(yaw) * 0.1
    t += 0.1
for ln in L.log:
    if any(k in ln for k in ("FACE", "SPRAY", "DONE")):
        print("        " + ln)
check(len(spray_err) == 2, f"sprayed {len(spray_err)} of 2 red weeds")
check(spray_err and max(spray_err) <= M["face_tol_deg"] + 0.5,
      "camera and lidar pointing at the weed when each spray started",
      "heading error " + ", ".join(f"{e:.1f} deg" for e in spray_err))
check(min_clear > 0.343, f"robot centre never nearer than {min_clear:.2f} m to a weed")

# ------------------------------------------------------------- 4. jet
print("\n4. JET")
from hexapod_vision.stem_mission import jet_geometry   # noqa: E402
start, end = (2.40, 0.51, 0.035), (2.40, -0.02, 0.12)
L, (qx, qy, qz, qw) = jet_geometry(start, end)
# rotate +Z by q
vx = 2 * (qx * qz + qw * qy)
vy = 2 * (qy * qz - qw * qx)
vz = 1 - 2 * (qx * qx + qy * qy)
d = [(end[i] - start[i]) / L for i in range(3)]
check(abs(L - math.dist(start, end)) < 1e-9 and
      max(abs(a - b) for a, b in zip((vx, vy, vz), d)) < 1e-9,
      f"jet of {L:.2f} m points from the nozzle at the weed")

print("\n" + "=" * 72)
print(" all checks passed" if FAILED == 0 else f" {FAILED} check(s) FAILED")
print("=" * 72)
sys.exit(1 if FAILED else 0)
