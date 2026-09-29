#!/usr/bin/env python3
"""
check_targets.py : is the detector putting the weeds where the weeds are?

    source ~/hexapod_ws/install/setup.bash
    python3 tools/check_targets.py --ros-args -p use_sim_time:=true

Run it while farm.launch.py is running. It listens to what the detector
publishes, converts each detection into world coordinates, and compares it
against the TRUE plant positions read out of hexapod_farm.world.

WHY THIS AND NOT MORE REASONING
Every fault so far has been found by measuring something rather than by
arguing about it, and the arguments have been wrong more often than right.
This measures the one number that decides whether the remaining problem is
perception or control:

    how far is the detector's idea of a weed from the actual weed?

If that error is small, detection is fine and the fault is downstream in the
mission. If it is large, the range estimate is wrong and no amount of mission
logic will put the spray in the right place.

It also names the nearest real plant to each detection, so a detection that
is actually locking onto the decoy or a crop shows up as itself rather than
as a mysterious offset.
"""

from __future__ import annotations

import argparse
import math
import os
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, "src", "hexapod_gazebo", "worlds", "hexapod_farm.world")


def true_plants(path):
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
            if pe is None:
                continue
            v = [float(a) for a in pe.text.split()]
            groups.setdefault(vis.get("name", "?").rsplit("_", 1)[0], []).append(v[:2])
        for tag, ps in groups.items():
            out.append((tag if mname == "weeds" else f"crop {tag}",
                        (sum(p[0] for p in ps) / len(ps),
                         sum(p[1] for p in ps) / len(ps))))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=WORLD)
    args, _ = ap.parse_known_args()
    plants = true_plants(args.world)
    print(f"loaded {len(plants)} true plant positions from the world\n")
    print(f"{'t':>7s} {'robot':>16s} {'detection base_link':>21s} "
          f"{'detection world':>17s} {'nearest plant':>14s} {'error':>8s}")
    print("-" * 92)

    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PointStamped

    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool
    from tf2_ros import Buffer, TransformListener

    class Check(Node):
        def __init__(self):
            super().__init__("check_targets")
            self.robot = None
            self.n = 0
            self.raw = 0            # detections seen, pose or no pose
            self.det_flag = 0       # /stem/detected messages saying True
            self.det_msgs = 0       # /stem/detected messages of any kind
            self.odom_msgs = 0
            self.errs = []
            self.hits = {}
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.create_subscription(PointStamped, "/stem/position", self.on_stem, 10)
            # /stem/detected is published on EVERY frame, true or false, so it
            # separates "the detector is not running" from "the detector is
            # running and finding nothing".
            self.create_subscription(Bool, "/stem/detected", self.on_det, 10)
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)
            self.create_timer(3.0, self.heartbeat)

        def on_det(self, m):
            self.det_msgs += 1
            if m.data:
                self.det_flag += 1

        def pose_from_tf(self):
            """Fall back to TF if /odom is not being published."""
            try:
                from rclpy.time import Time
                tr = self.tf.lookup_transform("world", "base_link", Time())
            except Exception:
                return None
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            return (tr.transform.translation.x, tr.transform.translation.y, yaw)

        def heartbeat(self):
            if self.robot is None:
                self.robot = self.pose_from_tf()
            pose = ("/odom" if self.odom_msgs else
                    ("world->base_link TF" if self.robot else "NONE"))
            print(f"    [status] pose from {pose:22s} "
                  f"| /stem/detected {self.det_msgs:5d} msgs, "
                  f"{self.det_flag:4d} say a weed is visible "
                  f"| /stem/position {self.raw:4d} msgs")

        def on_odom(self, m):
            self.odom_msgs += 1
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            self.robot = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

        def on_stem(self, msg):
            self.raw += 1
            if self.robot is None:
                self.robot = self.pose_from_tf()
            if self.robot is None:
                return                      # counted in self.raw regardless
            self.n += 1
            if self.n % 5:                      # one line per five, it is 15 Hz
                return
            x, y, yaw = self.robot
            bx, by = msg.point.x, msg.point.y
            wx = x + bx * math.cos(yaw) - by * math.sin(yaw)
            wy = y + bx * math.sin(yaw) + by * math.cos(yaw)
            name, p = min(plants, key=lambda kp: math.dist((wx, wy), kp[1]))
            err = math.dist((wx, wy), p)
            self.errs.append(err)
            self.hits[name] = self.hits.get(name, 0) + 1
            t = self.get_clock().now().nanoseconds / 1e9
            print(f"{t % 10000:7.1f} ({x:+5.2f},{y:+5.2f}) "
                  f"    ({bx:+5.2f},{by:+5.2f})  ({wx:+5.2f},{wy:+5.2f}) "
                  f"{name:>14s} {err*100:6.1f}cm")

        def summary(self):
            print("\n" + "=" * 70)
            print(f"  /stem/detected     {self.det_msgs} messages, "
                  f"{self.det_flag} reporting a weed in view")
            print(f"  /stem/position     {self.raw} messages")
            print(f"  /odom              {self.odom_msgs} messages")
            print(f"  robot pose         "
                  f"{'available' if self.robot else 'NEVER AVAILABLE'}")
            if not self.errs:
                print()
                if self.det_msgs == 0:
                    print("  THE DETECTOR IS NOT RUNNING.")
                    print("  Nothing arrived on /stem/detected, which it publishes on")
                    print("  every camera frame. Check that stem_detector started, and")
                    print("  that /camera/image_raw is alive.")
                elif self.det_flag == 0:
                    print("  THE DETECTOR IS RUNNING AND SEEING NOTHING.")
                    print("  Every frame reported 'no weed'. The colour or shape gate")
                    print("  is rejecting the plants. This is the perception problem,")
                    print("  and /stem/debug_image will show which pixels survive.")
                elif self.raw == 0:
                    print("  IT SEES A WEED BUT CANNOT PLACE IT.")
                    print("  /stem/detected says yes, /stem/position says nothing, so")
                    print("  ground_point() is returning None: the bottom of the blob")
                    print("  is not visible, or the ray never reaches the ground.")
                    print("  That is the range estimate, not the colour window.")
                else:
                    print("  DETECTIONS ARRIVED BUT THERE WAS NO ROBOT POSE.")
                    print("  Neither /odom nor the world->base_link transform was")
                    print("  available, so nothing could be converted to world")
                    print("  coordinates. body_driver is probably not running.")
                print("=" * 70)
                return
            e = sorted(self.errs)
            print(f"  detections            {len(self.errs)} sampled of {self.n}")
            print(f"  median position error {e[len(e)//2]*100:6.1f} cm")
            print(f"  worst                 {e[-1]*100:6.1f} cm")
            print("\n  what it locked onto:")
            for name, c in sorted(self.hits.items(), key=lambda kv: -kv[1]):
                flag = ""
                if name.startswith("crop"):
                    flag = "   <-- A CROP. The colour gate is letting crops through."
                elif name.startswith("decoy"):
                    flag = "   <-- THE DECOY. It should never be detected."
                print(f"    {name:>14s}  {c:4d} detections{flag}")
            print("\n  READ IT LIKE THIS")
            print("    median under ~10 cm, only weed_* named -> perception is fine,")
            print("       the fault is in the mission or the marker placement")
            print("    median large            -> the range estimate is wrong")
            print("    decoy or crop named     -> still a colour problem")
            print("=" * 70)

    rclpy.init()
    n = Check()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.summary()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
