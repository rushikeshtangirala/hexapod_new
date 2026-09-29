#!/usr/bin/env python3
"""
mission_monitor.py : a live map of what the robot is doing and why.

    source ~/hexapod_ws/install/setup.bash
    python3 tools/mission_monitor.py --ros-args -p use_sim_time:=true

WHY THIS EXISTS
Watching the Gazebo window tells you the robot moved. It does not tell you
which plant is a weed, which one the robot has locked, how far away it thinks
that weed is, or whether it has already treated it. Everything the mission
knows is in its own coordinates, and none of it is on screen.

So this draws the field from above, straight out of the world file, and puts
the robot on it in real time:

    W  a weed, untreated          o  a crop plant
    *  a weed already sprayed     R  the red decoy, which must be ignored
    @  the robot                  .  the route it is driving

Nothing here is hard coded. The plants come from hexapod_farm.world and the
route from farm.launch.py, so the picture is always the field you are
actually running.
"""

from __future__ import annotations

import argparse
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, "src", "hexapod_gazebo", "worlds", "hexapod_farm.world")
LAUNCH = os.path.join(ROOT, "src", "hexapod_bringup", "launch", "farm.launch.py")

X_MIN, X_MAX = -0.6, 5.0
Y_MIN, Y_MAX = -1.5, 1.5
COLS, ROWS = 76, 23


def load_plants(path):
    root = ET.parse(path).getroot()
    world = root.find("world") if root.find("world") is not None else root
    weeds, decoy, crops = [], [], []
    for model in world.iter("model"):
        mname = model.get("name", "")
        if mname not in ("weeds", "crop_rows"):
            continue
        groups = {}
        for vis in model.iter("visual"):
            pe = vis.find("pose")
            if pe is None:
                continue
            v = [float(a) for a in pe.text.split()]
            groups.setdefault(vis.get("name", "?").rsplit("_", 1)[0], []).append(v[:2])
        for tag, ps in groups.items():
            c = (sum(p[0] for p in ps) / len(ps), sum(p[1] for p in ps) / len(ps))
            if mname == "crop_rows":
                crops.append(c)
            elif tag.startswith("decoy"):
                decoy.append(c)
            else:
                weeds.append((tag, c))
    weeds.sort(key=lambda w: w[1][0])
    return weeds, decoy, crops


def load_route(path):
    try:
        src = open(path).read()
    except OSError:
        return []
    m = re.search(r'"patrol_waypoints"\s*:\s*\[(.*?)\]', src, re.S)
    if not m:
        return []
    body = "\n".join(l.split("#")[0] for l in m.group(1).splitlines())
    n = [float(v) for v in re.findall(r"-?\d+\.\d+", body)]
    return [(n[i], n[i + 1]) for i in range(0, len(n) - 1, 2)]


def cell(x, y):
    c = int((x - X_MIN) / (X_MAX - X_MIN) * (COLS - 1))
    r = int((Y_MAX - y) / (Y_MAX - Y_MIN) * (ROWS - 1))
    if 0 <= c < COLS and 0 <= r < ROWS:
        return r, c
    return None


def render(weeds, decoy, crops, route, robot, state, target, sprayed, elapsed):
    grid = [[" "] * COLS for _ in range(ROWS)]

    for i in range(len(route) - 1):
        (ax, ay), (bx, by) = route[i], route[i + 1]
        steps = max(2, int(math.dist(route[i], route[i + 1]) / 0.05))
        for s in range(steps + 1):
            t = s / steps
            p = cell(ax + t * (bx - ax), ay + t * (by - ay))
            if p and grid[p[0]][p[1]] == " ":
                grid[p[0]][p[1]] = "."

    for c in crops:
        p = cell(*c)
        if p:
            grid[p[0]][p[1]] = "o"
    for d in decoy:
        p = cell(*d)
        if p:
            grid[p[0]][p[1]] = "R"
    for tag, c in weeds:
        p = cell(*c)
        if p:
            done = any(math.dist(c, s) < 0.30 for s in sprayed)
            grid[p[0]][p[1]] = "*" if done else "W"
    if target:
        p = cell(*target)
        if p and grid[p[0]][p[1]] not in ("W", "*"):
            grid[p[0]][p[1]] = "T"
    if robot:
        p = cell(robot[0], robot[1])
        if p:
            grid[p[0]][p[1]] = "@"

    out = []
    out.append("+" + "-" * COLS + "+")
    for r in range(ROWS):
        out.append("|" + "".join(grid[r]) + "|")
    out.append("+" + "-" * COLS + "+")
    out.append(f"  x {X_MIN:+.1f} m (left) to {X_MAX:+.1f} m (right),"
               f"  y {Y_MAX:+.1f} m (top) to {Y_MIN:+.1f} m (bottom)")
    out.append("")
    out.append("  W weed    * sprayed    R decoy (must be ignored)"
               "    o crop    @ robot    . route")
    out.append("")
    st = state or "(waiting for /mission/state)"
    out.append(f"  state      {st}")
    if robot:
        out.append(f"  robot at   ({robot[0]:+.2f}, {robot[1]:+.2f}) m, "
                   f"heading {math.degrees(robot[2]):+6.1f} deg")
    if target:
        d = math.dist(robot[:2], target) if robot else float("nan")
        out.append(f"  target     ({target[0]:+.2f}, {target[1]:+.2f}) m, "
                   f"{d:.2f} m away")
    else:
        out.append("  target     none locked")
    out.append(f"  treated    {len(sprayed)} of {len(weeds)} weeds"
               + ("   " + "  ".join(f"({a:+.2f},{b:+.2f})" for a, b in sprayed)
                  if sprayed else ""))
    out.append(f"  elapsed    {elapsed:.0f} s")
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=WORLD)
    ap.add_argument("--launch", default=LAUNCH)
    args, _ = ap.parse_known_args()

    weeds, decoy, crops = load_plants(args.world)
    route = load_route(args.launch)

    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String
    from geometry_msgs.msg import PointStamped

    class Monitor(Node):
        def __init__(self):
            super().__init__("mission_monitor")
            self.state = None
            self.robot = None
            self.target = None
            self.sprayed = []
            self.spraying = False
            self.t0 = None
            self.create_subscription(String, "/mission/state", self.on_state, 10)
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.create_subscription(PointStamped, "/stem/position", self.on_stem, 10)
            self.create_subscription(Bool, "/spray", self.on_spray, 10)
            self.create_timer(0.5, self.draw)

        def now_s(self):
            return self.get_clock().now().nanoseconds / 1e9

        def on_state(self, m):
            if self.t0 is None:
                self.t0 = self.now_s()
            self.state = m.data

        def on_odom(self, m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            self.robot = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

        def on_stem(self, m):
            # base_link -> world, using the pose we already have
            if not self.robot:
                return
            x, y, yaw = self.robot
            self.target = (x + m.point.x * math.cos(yaw) - m.point.y * math.sin(yaw),
                           y + m.point.x * math.sin(yaw) + m.point.y * math.cos(yaw))

        def on_spray(self, m):
            # a rising edge marks one treatment, at wherever the robot is
            if m.data and not self.spraying and self.target:
                if not any(math.dist(self.target, s) < 0.30 for s in self.sprayed):
                    self.sprayed.append(self.target)
            self.spraying = bool(m.data)

        def draw(self):
            el = (self.now_s() - self.t0) if self.t0 else 0.0
            sys.stdout.write("\033[H\033[J")
            print(render(weeds, decoy, crops, route, self.robot,
                         self.state, self.target, self.sprayed, el))
            sys.stdout.flush()

    rclpy.init()
    n = Monitor()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
