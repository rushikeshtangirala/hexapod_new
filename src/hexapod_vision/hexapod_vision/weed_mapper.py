#!/usr/bin/env python3
"""
weed_mapper.py : a georeferenced map of every weed the robot has seen.

    ros2 run hexapod_vision weed_mapper --ros-args -p use_sim_time:=true

=============================================================================
WHAT IT IS FOR
=============================================================================
The detector answers "where is a weed relative to me, in this frame". SLAM
answers "where am I on the map". This node joins the two: every detection is
carried through TF into the MAP frame at the image's own timestamp, and
detections of the same plant are fused into one entry with a position, a
spread and a hit count. The result is the thing a farmer actually wants from
a weeding robot: a list of weeds with map coordinates, and which of them have
been treated.

It is deliberately separate from stem_mission. The mission keeps its own small
memory because its decisions must not depend on another process being up;
this node is the record, the picture in RViz, and the file you hand over at
the end of the run.

=============================================================================
HOW DETECTIONS BECOME WEEDS
=============================================================================
  * A detection within assoc_radius of an existing weed updates it with a
    running mean, so the estimate improves as the robot closes in, and a
    running standard deviation, which is how uncertain that estimate is.
  * Anything else starts a candidate. A candidate that collects confirm_hits
    detections becomes a weed; one that does not within candidate_ttl
    seconds is dropped as noise. Same idea as the mission's confirmation.
  * /spray/target from the mission marks the nearest weed treated.

Topics
  sub  /stem/position   geometry_msgs/PointStamped   base_link, per detection
  sub  /spray/target    geometry_msgs/PointStamped   map, when a spray starts
  pub  /weeds/markers   visualization_msgs/MarkerArray  red = to do, blue = done
  pub  /weeds/poses     geometry_msgs/PoseArray       confirmed weeds, map
  srv  /weeds/save      std_srvs/Trigger              write output_file now
The map is also written on shutdown.
"""

from __future__ import annotations

import math
import time


# ----------------------------------------------------------------------------
# PART 1: pure logic, no ROS.
# ----------------------------------------------------------------------------
class WeedMap:
    def __init__(self, assoc_radius: float = 0.25, confirm_hits: int = 3,
                 candidate_ttl: float = 3.0, max_weight: int = 200):
        self.assoc_radius = assoc_radius
        self.confirm_hits = confirm_hits
        self.candidate_ttl = candidate_ttl
        # Cap on the running mean's weight. Without it, a weed seen a
        # thousand times from far away could barely be moved by close,
        # accurate sightings at the end; with it, recent evidence keeps
        # mattering.
        self.max_weight = max_weight
        self.weeds: list[dict] = []
        self.next_id = 1

    def _nearest(self, p, confirmed_only=False):
        best, bd = None, self.assoc_radius
        for w in self.weeds:
            if confirmed_only and not w["confirmed"]:
                continue
            d = math.dist(p, (w["x"], w["y"]))
            if d < bd:
                best, bd = w, d
        return best

    def add(self, p, now: float) -> dict:
        """Fuse one detection (x, y) in the map frame. Returns its entry."""
        self.weeds = [w for w in self.weeds
                      if w["confirmed"] or now - w["last"] <= self.candidate_ttl]
        w = self._nearest(p)
        if w is None:
            w = {"id": None, "x": p[0], "y": p[1], "n": 1, "m2x": 0.0,
                 "m2y": 0.0, "first": now, "last": now, "confirmed": False,
                 "treated": False, "t_treated": None}
            self.weeds.append(w)
        else:
            # Welford's running mean and variance, weight capped
            n = min(w["n"] + 1, self.max_weight)
            dx, dy = p[0] - w["x"], p[1] - w["y"]
            w["x"] += dx / n
            w["y"] += dy / n
            w["m2x"] += dx * (p[0] - w["x"])
            w["m2y"] += dy * (p[1] - w["y"])
            w["n"] = w["n"] + 1
            w["last"] = now
        if not w["confirmed"] and w["n"] >= self.confirm_hits:
            w["confirmed"] = True
            w["id"] = self.next_id
            self.next_id += 1
        return w

    def mark_treated(self, p, now: float):
        w = self._nearest(p, confirmed_only=True)
        if w is not None and not w["treated"]:
            w["treated"] = True
            w["t_treated"] = now
        return w

    @staticmethod
    def spread(w) -> float:
        """One-sigma horizontal spread of the fused sightings, metres."""
        if w["n"] < 2:
            return 0.0
        return math.sqrt((w["m2x"] + w["m2y"]) / (w["n"] - 1))

    def confirmed(self):
        return [w for w in self.weeds if w["confirmed"]]

    def as_dict(self, frame: str) -> dict:
        ws = sorted(self.confirmed(), key=lambda w: w["id"])
        return {
            "frame": frame,
            "saved_unix_time": time.time(),
            "n_weeds": len(ws),
            "n_treated": sum(1 for w in ws if w["treated"]),
            "weeds": [{
                "id": w["id"],
                "x": round(w["x"], 4),
                "y": round(w["y"], 4),
                "spread_m": round(self.spread(w), 4),
                "sightings": w["n"],
                "first_seen_s": round(w["first"], 2),
                "treated": w["treated"],
                "treated_at_s": (round(w["t_treated"], 2)
                                 if w["t_treated"] is not None else None),
            } for w in ws],
        }


def to_yaml(d: dict) -> str:
    """Tiny YAML writer, so the node does not need PyYAML."""
    out = []
    for k, v in d.items():
        if k != "weeds":
            out.append(f"{k}: {v if v is not None else 'null'}")
    out.append("weeds:")
    for w in d["weeds"]:
        first = True
        for k, v in w.items():
            v = "null" if v is None else ("true" if v is True else
                                           "false" if v is False else v)
            out.append(f"  {'- ' if first else '  '}{k}: {v}")
            first = False
    return "\n".join(out) + "\n"


def transform_point(tr, x: float, y: float, z: float):
    """Apply a geometry_msgs Transform (translation + quaternion) to a point."""
    q, t = tr.rotation, tr.translation
    # v' = q v q*, expanded
    ux, uy, uz, w = q.x, q.y, q.z, q.w
    cx = uy * z - uz * y + w * x
    cy = uz * x - ux * z + w * y
    cz = ux * y - uy * x + w * z
    rx = x + 2.0 * (uy * cz - uz * cy)
    ry = y + 2.0 * (uz * cx - ux * cz)
    rz = z + 2.0 * (ux * cy - uy * cx)
    return rx + t.x, ry + t.y, rz + t.z


# ----------------------------------------------------------------------------
# PART 2: the ROS 2 node.
# ----------------------------------------------------------------------------
def main() -> None:
    import os
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import Pose, PoseArray, PointStamped
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray

    class WeedMapper(Node):
        def __init__(self) -> None:
            super().__init__("weed_mapper")
            d = self.declare_parameter
            self.frame = d("map_frame", "map").value
            self.map = WeedMap(
                assoc_radius=d("assoc_radius", 0.25).value,
                confirm_hits=d("confirm_hits", 3).value,
                candidate_ttl=d("candidate_ttl", 3.0).value,
            )
            self.out = os.path.expanduser(
                d("output_file", "~/.ros/weed_map.yaml").value)
            self.tf = Buffer()
            TransformListener(self.tf, self)
            self.create_subscription(PointStamped, "/stem/position",
                                     self.on_detection, 20)
            self.create_subscription(PointStamped, "/spray/target",
                                     self.on_spray, 10)
            self.pub_m = self.create_publisher(MarkerArray, "/weeds/markers", 5)
            self.pub_p = self.create_publisher(PoseArray, "/weeds/poses", 5)
            self.create_service(Trigger, "/weeds/save", self.on_save)
            self.create_timer(1.0, self.publish)
            self.n_known = 0
            self.get_logger().info(
                f"weed_mapper up: detections -> {self.frame}, "
                f"saving to {self.out}")

        def now_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def lookup(self, target: str, source: str, stamp):
            for t in (Time.from_msg(stamp), Time()):
                try:
                    return self.tf.lookup_transform(target, source, t)
                except Exception:
                    continue
            return None

        def on_detection(self, msg: PointStamped) -> None:
            tr = self.lookup(self.frame, msg.header.frame_id, msg.header.stamp)
            if tr is None:
                return
            x, y, _ = transform_point(tr.transform, msg.point.x,
                                      msg.point.y, msg.point.z)
            self.map.add((x, y), self.now_s())
            n = len(self.map.confirmed())
            if n > self.n_known:
                w = max(self.map.confirmed(), key=lambda w: w["id"])
                self.get_logger().info(
                    f"weed {w['id']} mapped at ({w['x']:.2f}, {w['y']:.2f}) "
                    f"in {self.frame}")
                self.n_known = n

        def on_spray(self, msg: PointStamped) -> None:
            p = (msg.point.x, msg.point.y)
            if msg.header.frame_id and msg.header.frame_id != self.frame:
                tr = self.lookup(self.frame, msg.header.frame_id,
                                 msg.header.stamp)
                if tr is not None:
                    p = transform_point(tr.transform, msg.point.x,
                                        msg.point.y, msg.point.z)[:2]
            w = self.map.mark_treated(p, self.now_s())
            if w is not None:
                self.get_logger().info(f"weed {w['id']} marked TREATED")

        def publish(self) -> None:
            stamp = self.get_clock().now().to_msg()
            arr, poses = MarkerArray(), PoseArray()
            poses.header.stamp, poses.header.frame_id = stamp, self.frame
            for w in self.map.confirmed():
                base = dict(ns="weeds", id=w["id"])
                c = Marker(**base)
                c.header.stamp, c.header.frame_id = stamp, self.frame
                c.type, c.action = Marker.CYLINDER, Marker.ADD
                c.pose.position.x, c.pose.position.y = w["x"], w["y"]
                c.pose.position.z = 0.15
                c.pose.orientation.w = 1.0
                r = max(0.06, 2.0 * WeedMap.spread(w))   # size = uncertainty
                c.scale.x = c.scale.y = 2.0 * r
                c.scale.z = 0.30
                if w["treated"]:
                    c.color.r, c.color.g, c.color.b = 0.2, 0.5, 1.0
                else:
                    c.color.r, c.color.g, c.color.b = 1.0, 0.15, 0.15
                c.color.a = 0.6
                t = Marker(ns="weed_labels", id=w["id"])
                t.header = c.header
                t.type, t.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                t.pose.position.x, t.pose.position.y = w["x"], w["y"]
                t.pose.position.z = 0.42
                t.pose.orientation.w = 1.0
                t.scale.z = 0.08
                t.color.r = t.color.g = t.color.b = t.color.a = 1.0
                t.text = (f"W{w['id']} {'done' if w['treated'] else 'to do'}"
                          f" ({w['n']})")
                arr.markers += [c, t]
                p = Pose()
                p.position.x, p.position.y = w["x"], w["y"]
                p.orientation.w = 1.0
                poses.poses.append(p)
            self.pub_m.publish(arr)
            self.pub_p.publish(poses)

        def save(self) -> str:
            os.makedirs(os.path.dirname(self.out) or ".", exist_ok=True)
            with open(self.out, "w") as f:
                f.write(to_yaml(self.map.as_dict(self.frame)))
            return self.out

        def on_save(self, _req, res):
            try:
                res.message = f"saved {len(self.map.confirmed())} weeds to {self.save()}"
                res.success = True
            except Exception as e:
                res.success, res.message = False, str(e)
            return res

    rclpy.init()
    node = WeedMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            path = node.save()
            print(f"weed_mapper: map written to {path}")
        except Exception as e:
            print(f"weed_mapper: could not save map: {e}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
