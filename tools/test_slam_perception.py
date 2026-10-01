#!/usr/bin/env python3
"""
test_slam_perception.py : the SLAM wiring and the perception maths, offline.

    python3 tools/test_slam_perception.py

No ROS and no simulator. What it pins down:

  1. TF TREE   farm.launch.py, evaluated for localization:=slam and :=truth,
               gives base_link exactly ONE parent, and the mission's frame
               reaches base_link. Two publishers on one edge, or a mission
               looking up a frame nobody publishes, both fail silently in a
               live run; here they fail loudly.
  2. EXTRINSICS the camera pose the detector reads from TF (the URDF chain)
               gives the same rays as the old pitch/offset parameters.
  3. WEED MAP  fusion, noise rejection, spread, treated marking, YAML.
  4. EVAL      slam_eval's error and map maths on known inputs.
"""

from __future__ import annotations

import math
import os
import random
import re
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src", "hexapod_vision"))
sys.path.insert(0, os.path.join(ROOT, "tools"))
FAILED = 0


def check(ok, label, detail=""):
    global FAILED
    print(f"  {'PASS' if ok else 'FAIL'}  {label}")
    if detail:
        print(f"        {detail}")
    if not ok:
        FAILED += 1


# ============================================================ 1. TF tree
print("=" * 72)
print("1. TF TREE from farm.launch.py")


class Rec:
    """Records constructor arguments; stands in for every launch class."""
    def __init__(self, *a, **k):
        self.a, self.k = a, k


class LC(Rec):
    def perform(self, ctx):
        return ctx[self.a[0]]


def stub_launch():
    names = ["LaunchDescription"]
    m = {
        "launch": types.SimpleNamespace(LaunchDescription=Rec),
        "launch.actions": types.SimpleNamespace(
            DeclareLaunchArgument=Rec, ExecuteProcess=Rec,
            IncludeLaunchDescription=Rec, OpaqueFunction=Rec, TimerAction=Rec),
        "launch.conditions": types.SimpleNamespace(IfCondition=Rec),
        "launch.launch_description_sources": types.SimpleNamespace(
            PythonLaunchDescriptionSource=Rec),
        "launch.substitutions": types.SimpleNamespace(
            LaunchConfiguration=LC, PathJoinSubstitution=Rec),
        "launch_ros": types.SimpleNamespace(),
        "launch_ros.actions": types.SimpleNamespace(Node=Rec),
        "launch_ros.substitutions": types.SimpleNamespace(FindPackageShare=Rec),
    }
    sys.modules.update(m)
    return names


stub_launch()
import importlib.util   # noqa: E402
spec = importlib.util.spec_from_file_location(
    "farm_launch", os.path.join(ROOT, "src", "hexapod_bringup", "launch",
                                "farm.launch.py"))
farm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(farm)


def nodes_of(actions):
    out = []
    for a in actions:
        if a.k.get("actions"):
            out += nodes_of(a.k["actions"])
        elif "package" in a.k:
            out.append(a)
    return out


def params(n):
    p = {}
    for d in n.k.get("parameters", []):
        if isinstance(d, dict):
            p.update(d)
    return p


def edges(nodes):
    e = []
    for n in nodes:
        ex, p = n.k.get("executable"), params(n)
        if ex == "body_driver" and p.get("publish_tf", True):
            e.append(("world", "base_link", "body_driver"))
        if ex == "leg_odometry" and p.get("publish_tf", False):
            e.append((p.get("odom_frame", "odom"), "base_link", "leg_odometry"))
        if ex == "async_slam_toolbox_node":
            e.append(("map", p.get("odom_frame", "world"), "slam_toolbox"))
        if ex == "static_transform_publisher":
            a = n.k["arguments"]
            e.append((a[a.index("--frame-id") + 1],
                      a[a.index("--child-frame-id") + 1], "static"))
    return e


def reaches(e, top, leaf):
    parent = {c: p for p, c, _ in e}
    f, seen = leaf, set()
    while f in parent and f not in seen:
        seen.add(f)
        f = parent[f]
        if f == top:
            return True
    return leaf == top


for mode in ("slam", "truth"):
    ctx = {"localization": mode, "slam": "true", "target": "red"}
    ns = nodes_of(farm._localization(ctx)) + nodes_of(farm._perception(ctx))
    e = edges(ns)
    parents = [p for p, c, _ in e if c == "base_link"]
    children = [c for _, c, _ in e]
    dup = {c for c in children if children.count(c) > 1}
    mission = next(n for n in ns if n.k.get("executable") == "stem_mission")
    mapper = next(n for n in ns if n.k.get("executable") == "weed_mapper")
    frame = params(mission)["world_frame"]
    print(f"   localization:={mode}")
    for p, c, who in e:
        print(f"        {p:>5} -> {c:<10} {who}")
    check(len(parents) == 1, f"base_link has exactly one parent ({parents})")
    check(not dup, "no TF edge has two publishers", str(dup) if dup else "")
    check(reaches(e, frame, "base_link"),
          f"mission frame '{frame}' reaches base_link")
    check(params(mapper)["map_frame"] == frame, "weed map in the same frame")
    check((frame == "map") == (mode == "slam"),
          "mission runs on the SLAM estimate" if mode == "slam"
          else "mission runs on ground truth (reference mode)")

# ============================================================ 2. extrinsics
print("\n2. EXTRINSICS: TF chain vs parameters")
sys.modules.update({
    "rclpy": types.SimpleNamespace(),
    "rclpy.node": types.SimpleNamespace(Node=object),
    "cv_bridge": types.SimpleNamespace(CvBridge=object),
    "geometry_msgs": types.SimpleNamespace(),
    "geometry_msgs.msg": types.SimpleNamespace(PointStamped=object),
    "sensor_msgs": types.SimpleNamespace(),
    "sensor_msgs.msg": types.SimpleNamespace(CameraInfo=object, Image=object),
    "std_msgs": types.SimpleNamespace(),
    "std_msgs.msg": types.SimpleNamespace(Bool=object, Float32=object),
})
from hexapod_vision.stem_detector import (param_extrinsics, ray_to_plane,  # noqa
                                          rot_from_quat)


def q_rpy(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


xacro = open(os.path.join(ROOT, "src", "hexapod_description", "urdf",
                          "hexapod.sensors.xacro")).read()
pitch = math.radians(float(re.search(
    r'name="cam_pitch"\s+value="\$\{([\d.]+)', xacro).group(1)))
cam_x = 0.3127 / 2
q = q_mul(q_rpy(0, pitch, 0), q_rpy(-math.pi / 2, 0, -math.pi / 2))
R_tf, t_tf = rot_from_quat(*q), (cam_x, 0.0, 0.0)
R_p, t_p = param_extrinsics(pitch, cam_x)
worst = max(abs(R_tf[i][j] - R_p[i][j]) for i in range(3) for j in range(3))
check(worst < 1e-12, "rotation from the URDF chain equals the parameter model",
      f"largest element difference {worst:.1e}")
diffs = []
for rx in (-1.0, -0.3, 0.0, 0.4, 1.1):
    for ry in (-0.8, -0.2, 0.1, 0.6):
        for zp in (0.0, 0.29):
            a = ray_to_plane(R_tf, t_tf, rx, ry, 0.132, zp)
            b = ray_to_plane(R_p, t_p, rx, ry, 0.132, zp)
            if (a is None) != (b is None):
                diffs.append(float("inf"))
            elif a is not None:
                diffs.append(math.dist(a, b))
check(max(diffs) < 1e-9, f"{len(diffs)} rays land in the same place either way",
      f"worst {max(diffs):.1e} m")
# a ray straight at a known point
p_true = (1.20, -0.35, 0.29)
cam = (cam_x, 0.0, 0.132)
v = [p_true[i] - cam[i] for i in range(3)]
# base -> optical: R^T v
o = [sum(R_tf[k][i] * v[k] for k in range(3)) for i in range(3)]
hit = ray_to_plane(R_tf, t_tf, o[0] / o[2], o[1] / o[2], 0.132, 0.29)
check(hit is not None and math.dist(hit, p_true[:2]) < 1e-9,
      "a flower head above the camera is ranged exactly (ray climbs to it)")

# ============================================================ 3. weed map
print("\n3. WEED MAP")
from hexapod_vision.weed_mapper import WeedMap, to_yaml, transform_point  # noqa
rnd = random.Random(1)
wm = WeedMap()
truth = [(2.40, -0.02), (3.30, 0.05)]
t = 0.0
for k in range(120):
    t += 0.1
    w = truth[k % 2]
    wm.add((w[0] + rnd.gauss(0, 0.03), w[1] + rnd.gauss(0, 0.03)), t)
    if k % 17 == 0:                         # one-off false detections
        wm.add((rnd.uniform(0, 4), rnd.uniform(-1, 1)), t)
conf = wm.confirmed()
check(len(conf) == 2, f"{len(conf)} weeds confirmed from 120 noisy detections "
      f"plus 8 one-off false ones")
errs = [min(math.dist((w["x"], w["y"]), tr) for tr in truth) for w in conf]
check(max(errs) < 0.02, "fused positions within 2 cm",
      ", ".join(f"{e * 100:.1f} cm" for e in errs))
sp = [WeedMap.spread(w) for w in conf]
check(all(0.02 < s < 0.06 for s in sp),
      "spread reports the detection noise (3 cm per axis)",
      ", ".join(f"{s * 100:.1f} cm" for s in sp))
wm.mark_treated((2.38, 0.0), t)
check([w["treated"] for w in sorted(conf, key=lambda w: w["x"])] == [True, False],
      "spray marks the nearest weed treated, only that one")
y = to_yaml(wm.as_dict("map"))
try:
    import yaml
    d = yaml.safe_load(y)
    check(d["n_weeds"] == 2 and d["n_treated"] == 1 and d["frame"] == "map",
          "YAML export parses and says 2 weeds, 1 treated, frame map")
except ImportError:
    check("n_weeds: 2" in y, "YAML export written (PyYAML absent, text check)")
tr = types.SimpleNamespace(
    rotation=types.SimpleNamespace(x=0, y=0, z=math.sin(0.35), w=math.cos(0.35)),
    translation=types.SimpleNamespace(x=1.0, y=-0.5, z=0.0))
px, py, _ = transform_point(tr, 0.6, 0.2, 0.0)
ex = 1.0 + 0.6 * math.cos(0.7) - 0.2 * math.sin(0.7)
ey = -0.5 + 0.6 * math.sin(0.7) + 0.2 * math.cos(0.7)
check(math.dist((px, py), (ex, ey)) < 1e-12,
      "base_link -> map point transform matches the planar formula")

# ============================================================ 4. eval maths
print("\n4. SLAM EVALUATION MATHS")
import slam_eval as se   # noqa: E402
te = se.TrackError()
for i in range(101):
    x = i * 0.04
    # the estimate starts elsewhere, facing elsewhere, and walks 2 % too far
    te.add((x, 0.5, 0.0), (3.0 + 1.02 * x * math.cos(1.0),
                           7.0 + 1.02 * x * math.sin(1.0), 1.0))
check(abs(te.last[0] - 0.08) < 1e-9,
      "start alignment removes the arbitrary origin, keeps the 2 % drift",
      f"final error {te.last[0] * 100:.1f} cm over 4.00 m")
grid = [0] * (10 * 8)
grid[1 * 10 + 2] = 100
grid[6 * 10 + 8] = 100
ext = se.occupied_extent(grid, 10, 8, 0.5, -1.0, -2.0)
check(ext == (0.25, -1.25, 3.25, 1.25), f"occupied extent from a grid {ext}")
pairs, missed, false = se.match_weeds([(2.41, -0.01), (5.0, 5.0)],
                                      se.red_weeds())
check(len(pairs) == 1 and len(missed) == 1 and len(false) == 1,
      "weed matching: 1 found, 1 missed, 1 false")
fe = se.fence_extent()
check(fe is not None and fe[2] - fe[0] > 8, f"fence read from the world {fe}")

# ============================================================ 5. mission
print("\n5. MISSION ON AN IMPERFECT POSE ESTIMATE")
from hexapod_vision.stem_mission import MissionLogic, _pairs, wrap  # noqa: E402
import farm_params   # noqa: E402
M = farm_params.mission("red")
weeds = [(2.40, -0.02), (3.30, 0.05)]


def run(scale_err, yaw_rate_err, label):
    """
    The robot walks by the TRUE pose; the mission only ever sees the
    ESTIMATED one, integrated with a distance scale error and a turn-rate
    error: leg odometry with no SLAM correction at all, the worst case.
    Detections are measured relative to the true body, then placed on the
    map using the estimate, exactly as the node does.
    """
    L = MissionLogic(max_lin=M["max_linear_speed"], max_ang=M["max_angular_speed"],
                     standoff=M["standoff"], spray_time=M["spray_time"],
                     max_stems=M["max_stems"],
                     safety_distance=M["safety_distance"],
                     waypoints=_pairs(M["patrol_waypoints"]),
                     waypoint_tol=M["waypoint_tol"], spray_reach=M["spray_reach"],
                     face_before_spray=M["face_before_spray"],
                     face_tol=math.radians(M["face_tol_deg"]),
                     face_timeout=M["face_timeout"])
    tx = ty = tyaw = 0.0          # truth
    ex = ey = eyaw = 0.0          # estimate
    t, dt, clear, sprays, prev = 0.0, 0.1, 9.9, [], None
    while t < 900 and L.state != "DONE":
        for w in weeds:
            dxw, dyw = w[0] - tx, w[1] - ty
            b = wrap(math.atan2(dyw, dxw) - tyaw)
            if math.hypot(dxw, dyw) < 3.5 and abs(b) < math.radians(55):
                c, s_ = math.cos(-tyaw), math.sin(-tyaw)
                bx, by = c * dxw - s_ * dyw, s_ * dxw + c * dyw     # body frame
                L.on_detection((ex + bx * math.cos(eyaw) - by * math.sin(eyaw),
                                ey + bx * math.sin(eyaw) + by * math.cos(eyaw)), t)
        vx, wz, _ = L.step(ex, ey, eyaw, t)
        if L.state == "SPRAY" and prev != "SPRAY":
            aim = min(weeds, key=lambda w: math.dist(w, (tx, ty)))
            sprays.append(abs(math.degrees(wrap(
                math.atan2(aim[1] - ty, aim[0] - tx) - tyaw))))
        prev = L.state
        tyaw += wz * dt
        tx += vx * math.cos(tyaw) * dt
        ty += vx * math.sin(tyaw) * dt
        eyaw += wz * (1 + yaw_rate_err) * dt
        ex += vx * (1 + scale_err) * math.cos(eyaw) * dt
        ey += vx * (1 + scale_err) * math.sin(eyaw) * dt
        clear = min(clear, *(math.dist((tx, ty), w) for w in weeds))
        t += dt
    ok = (len(sprays) == 2 and max(sprays) < 12.0 and clear > 0.343)
    check(ok, f"{label}: sprayed {len(sprays)}/2, true aim error "
          f"{', '.join(f'{a:.1f}' for a in sprays)} deg, closest "
          f"{clear:.2f} m (feet need 0.343)")


run(0.0, 0.0, "perfect pose        ")
run(0.03, 0.02, "legs only, +3% +2% ")
run(-0.03, -0.02, "legs only, -3% -2% ")

print("\n" + "=" * 72)
print(" all checks passed" if FAILED == 0 else f" {FAILED} check(s) FAILED")
print("=" * 72)
sys.exit(1 if FAILED else 0)
