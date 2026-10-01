#!/usr/bin/env python3
"""
slam_eval.py : how good was the robot's own picture of the world?

    python3 tools/slam_eval.py            # while farm.launch.py runs
    (Ctrl-C at the end of the run prints the report and saves it)

Three questions, each answered against Gazebo's ground truth, which the robot
itself never reads under localization:=slam:

  1. WHERE WAS I?   The SLAM pose (TF map -> base_link) and raw leg odometry
                    (/leg_odom) against the true pose (/odom from p3d).
                    Absolute trajectory error (RMS), worst, final, and final
                    as a percentage of distance walked.
  2. WHAT IS HERE?  The occupancy map (/map): the extent of what it marked
                    occupied against the fence the world file actually has.
  3. WHERE ARE THE WEEDS?  /weeds/poses from weed_mapper against the red
                    plants in the world file: found, missed, false, and the
                    position error of each.

All numbers are start-aligned: each trajectory is expressed relative to its
own first sample, because every estimator starts at its own arbitrary origin.
Any difference left after that is real error.
"""

from __future__ import annotations

import math
import os
import time
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, "src", "hexapod_gazebo", "worlds", "hexapod_farm.world")


# ----------------------------------------------------------------------------
# PART 1: pure evaluation, no ROS. Tested in tools/test_slam_perception.py.
# ----------------------------------------------------------------------------
def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def relative(p, p0):
    """Pose p (x, y, yaw) expressed in the frame of start pose p0."""
    dx, dy = p[0] - p0[0], p[1] - p0[1]
    c, s = math.cos(-p0[2]), math.sin(-p0[2])
    return (c * dx - s * dy, s * dx + c * dy, wrap(p[2] - p0[2]))


class TrackError:
    """Accumulates start-aligned error of one estimator against truth."""

    def __init__(self) -> None:
        self.t0 = None
        self.e0 = None
        self.sq = 0.0
        self.n = 0
        self.worst = 0.0
        self.last = None      # (pos_err, yaw_err)

    def add(self, truth, est) -> None:
        if self.t0 is None:
            self.t0, self.e0 = truth, est
        rt, re = relative(truth, self.t0), relative(est, self.e0)
        pe = math.hypot(rt[0] - re[0], rt[1] - re[1])
        ye = abs(wrap(rt[2] - re[2]))
        self.sq += pe * pe
        self.n += 1
        self.worst = max(self.worst, pe)
        self.last = (pe, ye)

    def rms(self) -> float:
        return math.sqrt(self.sq / self.n) if self.n else float("nan")


def occupied_extent(data, width, height, resolution, ox, oy, thresh=65):
    """Bounding box (xmin, ymin, xmax, ymax) of occupied cells, map frame."""
    xs, ys = [], []
    for i, v in enumerate(data):
        if v >= thresh:
            r, c = divmod(i, width)
            xs.append(ox + (c + 0.5) * resolution)
            ys.append(oy + (r + 0.5) * resolution)
    if not xs:
        return None
    return (min(xs), min(ys), max(xs), max(ys))


def fence_extent(world_path: str = WORLD):
    """Bounding box of the fence collisions in the world file."""
    root = ET.parse(world_path).getroot()
    xs, ys = [], []
    for model in root.iter("model"):
        if model.get("name") != "field_boundary":
            continue
        for col in model.iter("collision"):
            pose = col.find("pose")
            if pose is None:
                continue
            v = [float(a) for a in pose.text.split()]
            xs.append(v[0])
            ys.append(v[1])
    if not xs:
        return None
    return (min(xs), min(ys), max(xs), max(ys))


def red_weeds(world_path: str = WORLD):
    """True positions of the red-flowered weeds (decoy* stems)."""
    root = ET.parse(world_path).getroot()
    out = []
    for vis in root.iter("visual"):
        n = vis.get("name", "")
        if n.startswith("decoy") and n.endswith("_stem"):
            v = [float(a) for a in vis.find("pose").text.split()]
            out.append((n[:-5], v[0], v[1]))
    return out


def match_weeds(estimates, truths, gate=0.30):
    """
    Greedy nearest matching. Returns (pairs, missed, false) where pairs is a
    list of (name, true_xy, est_xy, error).
    """
    left = list(estimates)
    pairs, missed = [], []
    for name, tx, ty in truths:
        if not left:
            missed.append(name)
            continue
        e = min(left, key=lambda p: math.dist(p, (tx, ty)))
        d = math.dist(e, (tx, ty))
        if d <= gate:
            pairs.append((name, (tx, ty), e, d))
            left.remove(e)
        else:
            missed.append(name)
    return pairs, missed, left


# ----------------------------------------------------------------------------
# PART 2: the ROS node.
# ----------------------------------------------------------------------------
def main() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.time import Time
    from geometry_msgs.msg import PoseArray
    from nav_msgs.msg import OccupancyGrid, Odometry
    from tf2_ros import Buffer, TransformListener

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y),
                          1 - 2 * (q.y * q.y + q.z * q.z))

    class Eval(Node):
        def __init__(self) -> None:
            super().__init__("slam_eval")
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.truth = None
            self.legs = None
            self.dist = 0.0
            self.last_truth = None
            self.slam_err = TrackError()
            self.leg_err = TrackError()
            self.map_msg = None
            self.weeds = []
            self.create_subscription(Odometry, "/odom", self.on_truth, 10)
            self.create_subscription(Odometry, "/leg_odom", self.on_legs, 10)
            self.create_subscription(PoseArray, "/weeds/poses", self.on_weeds, 5)
            self.create_subscription(
                OccupancyGrid, "/map", self.on_map,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE))
            self.create_timer(0.1, self.sample)
            self.create_timer(5.0, self.progress)
            self.get_logger().info("slam_eval running. Ctrl-C for the report.")

        def on_truth(self, m):
            p = (m.pose.pose.position.x, m.pose.pose.position.y,
                 yaw_of(m.pose.pose.orientation))
            if self.last_truth is not None:
                self.dist += math.dist(p[:2], self.last_truth[:2])
            self.last_truth = self.truth = p

        def on_legs(self, m):
            self.legs = (m.pose.pose.position.x, m.pose.pose.position.y,
                         yaw_of(m.pose.pose.orientation))

        def on_weeds(self, m):
            self.weeds = [(p.position.x, p.position.y) for p in m.poses]

        def on_map(self, m):
            self.map_msg = m

        def sample(self):
            if self.truth is None:
                return
            try:
                t = self.tf.lookup_transform("map", "base_link", Time())
                est = (t.transform.translation.x, t.transform.translation.y,
                       yaw_of(t.transform.rotation))
                self.slam_err.add(self.truth, est)
            except Exception:
                pass
            if self.legs is not None:
                self.leg_err.add(self.truth, self.legs)

        def progress(self):
            if self.slam_err.last is None:
                self.get_logger().warn(
                    "no map -> base_link yet (is SLAM up?)", once=True)
                return
            self.get_logger().info(
                f"walked {self.dist:5.2f} m | SLAM err "
                f"{self.slam_err.last[0] * 100:5.1f} cm | legs err "
                f"{(self.leg_err.last or (float('nan'),))[0] * 100:5.1f} cm | "
                f"weeds mapped {len(self.weeds)}")

        def report(self) -> str:
            L = ["=" * 66, " SLAM + PERCEPTION EVALUATION  (against Gazebo truth)",
                 "=" * 66, f" distance walked            {self.dist:6.2f} m", ""]
            L.append(" 1. LOCALIZATION              RMS     worst   final  "
                     "%dist  heading")
            for name, e in (("SLAM  (map->base_link)", self.slam_err),
                            ("legs  (/leg_odom)     ", self.leg_err)):
                if e.n == 0:
                    L.append(f"    {name}   no data")
                    continue
                pct = 100 * e.last[0] / self.dist if self.dist > 0.05 else float("nan")
                L.append(f"    {name} {e.rms() * 100:5.1f}cm {e.worst * 100:5.1f}cm "
                         f"{e.last[0] * 100:5.1f}cm {pct:5.1f}% "
                         f"{math.degrees(e.last[1]):5.1f} deg")
            L.append("")
            L.append(" 2. MAP")
            fe = fence_extent()
            if self.map_msg is None or fe is None:
                L.append("    no /map received" if fe else "    no fence in world")
            else:
                m = self.map_msg
                ox, oy = m.info.origin.position.x, m.info.origin.position.y
                oe = occupied_extent(m.data, m.info.width, m.info.height,
                                     m.info.resolution, ox, oy)
                if oe is None:
                    L.append("    map has no occupied cells yet")
                else:
                    fw, fh = fe[2] - fe[0], fe[3] - fe[1]
                    ow, oh = oe[2] - oe[0], oe[3] - oe[1]
                    L.append(f"    fence (world file)  {fw:5.2f} x {fh:5.2f} m")
                    L.append(f"    occupied (map)      {ow:5.2f} x {oh:5.2f} m  "
                             f"({100 * (ow - fw) / fw:+.1f}%, "
                             f"{100 * (oh - fh) / fh:+.1f}%)")
                    L.append("    (the map only holds what the lidar saw; a side "
                             "never in range reads short)")
            L.append("")
            L.append(" 3. WEED MAP (red weeds)")
            pairs, missed, false = match_weeds(self.weeds, red_weeds())
            for name, t, e, d in pairs:
                L.append(f"    {name:8s} true ({t[0]:.2f}, {t[1]:.2f})  mapped "
                         f"({e[0]:.2f}, {e[1]:.2f})  error {d * 100:.1f} cm")
            L.append(f"    found {len(pairs)}, missed {len(missed)}"
                     f"{' ' + str(missed) if missed else ''}, "
                     f"false {len(false)}")
            L.append("=" * 66)
            return "\n".join(L)

    rclpy.init()
    node = Eval()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        text = node.report()
        print("\n" + text)
        path = os.path.expanduser(
            time.strftime("~/.ros/slam_eval_%Y%m%d_%H%M%S.txt"))
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            open(path, "w").write(text + "\n")
            print(f"saved to {path}")
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
