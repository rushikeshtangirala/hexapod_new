#!/usr/bin/env python3
"""
compare_odometry.py : leg odometry against Gazebo's ground truth, live.

    python3 tools/compare_odometry.py --ros-args -p use_sim_time:=true

Run it while the robot is walking, with leg_odometry running. It listens to

    /odom        ground truth from the p3d plugin (simulation only)
    /leg_odom    what the legs say

aligns them at the first sample, and prints the error as the run goes on.
Press Ctrl-C and it prints the summary you want in the report:

    distance travelled, final position error, error as a percentage of
    distance, heading error, and the worst error seen.

WHY PERCENTAGE OF DISTANCE IS THE NUMBER THAT MATTERS
Odometry error grows with distance, not with time, so "12 mm after 30 s" says
nothing without the distance. Wheeled robots quote 1 to 3 percent of distance
travelled; anything in that band from a legged robot with no contact sensors
is a result worth showing.

The alignment at the first sample is not a fiddle: both estimators start from
an arbitrary origin, and comparing their SHAPES is the whole point. Any offset
left after aligning is real drift.
"""

from __future__ import annotations

import math


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry

    class Compare(Node):
        def __init__(self) -> None:
            super().__init__("compare_odometry")
            self.truth = None
            self.est = None
            self.t0 = None          # (truth, est) at the first common sample
            self.worst = 0.0
            self.dist = 0.0
            self.last_truth = None
            self.n = 0
            self.create_subscription(Odometry, "/odom", self.on_truth, 10)
            self.create_subscription(Odometry, "/leg_odom", self.on_est, 10)
            self.create_timer(2.0, self.report)
            self.get_logger().info(
                "comparing /leg_odom against /odom. Ctrl-C for the summary.")

        @staticmethod
        def pose(m):
            return (m.pose.pose.position.x, m.pose.pose.position.y,
                    yaw_of(m.pose.pose.orientation))

        def on_truth(self, m) -> None:
            p = self.pose(m)
            if self.last_truth is not None:
                self.dist += math.dist(p[:2], self.last_truth[:2])
            self.last_truth = p
            self.truth = p

        def on_est(self, m) -> None:
            self.est = self.pose(m)

        def error(self):
            if self.truth is None or self.est is None:
                return None
            if self.t0 is None:
                self.t0 = (self.truth, self.est)
            (tx0, ty0, tyaw0), (ex0, ey0, eyaw0) = self.t0
            # express both as displacement from their own start, in the frame
            # each one started in, then compare
            dt = (self.truth[0] - tx0, self.truth[1] - ty0)
            de = (self.est[0] - ex0, self.est[1] - ey0)
            c, s = math.cos(-tyaw0), math.sin(-tyaw0)
            dt = (c * dt[0] - s * dt[1], s * dt[0] + c * dt[1])
            c, s = math.cos(-eyaw0), math.sin(-eyaw0)
            de = (c * de[0] - s * de[1], s * de[0] + c * de[1])
            pos = math.dist(dt, de)
            yaw = abs(math.atan2(math.sin((self.truth[2] - tyaw0) - (self.est[2] - eyaw0)),
                                 math.cos((self.truth[2] - tyaw0) - (self.est[2] - eyaw0))))
            return pos, yaw, dt, de

        def report(self) -> None:
            e = self.error()
            if e is None:
                self.get_logger().warn(
                    "waiting for both /odom and /leg_odom ...", once=True)
                return
            pos, yaw, dt, de = e
            self.worst = max(self.worst, pos)
            self.n += 1
            pct = 100.0 * pos / self.dist if self.dist > 0.02 else float("nan")
            self.get_logger().info(
                f"travelled {self.dist:5.2f} m | truth ({dt[0]:+.3f},{dt[1]:+.3f}) "
                f"legs ({de[0]:+.3f},{de[1]:+.3f}) | error {pos*1000:5.1f} mm "
                f"({pct:4.1f}%) | heading {math.degrees(yaw):+5.2f} deg")

        def summary(self) -> None:
            e = self.error()
            print("\n" + "=" * 62)
            print(" LEG ODOMETRY vs GROUND TRUTH")
            print("=" * 62)
            if e is None:
                print("  no data: was the robot walking, and both nodes running?")
                return
            pos, yaw, dt, de = e
            pct = 100.0 * pos / self.dist if self.dist > 0.02 else float("nan")
            print(f"  distance travelled     {self.dist:7.3f} m")
            print(f"  final position error   {pos*1000:7.1f} mm   ({pct:.1f}% of distance)")
            print(f"  worst error seen       {self.worst*1000:7.1f} mm")
            print(f"  final heading error    {math.degrees(yaw):7.2f} deg")
            print("=" * 62)

    rclpy.init()
    node = Compare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
