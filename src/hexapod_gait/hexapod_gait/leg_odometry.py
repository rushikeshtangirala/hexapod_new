#!/usr/bin/env python3
"""
leg_odometry.py : where the body actually went, measured from the legs.

    ros2 run hexapod_gait leg_odometry --ros-args -p use_sim_time:=true

=============================================================================
WHY THIS NODE EXISTS
=============================================================================
Up to now the body pose came from body_driver, which INTEGRATES THE COMMAND:
it takes the velocity the gait was asked for and moves the body by exactly
that much. That is fine for a kinematic demonstration and useless on
hardware, because it cannot be wrong. A servo that stalls, a foot that slips,
a leg that never reached its target -- the command-integrated pose reports
none of them, and SLAM downstream is being fed a guess dressed as a
measurement.

This node measures instead. It reads /joint_states, which on hardware are the
angles the servos ACTUALLY reached, and works out the body displacement those
angles imply.

=============================================================================
THE GEOMETRY, WHICH IS THE WHOLE NODE
=============================================================================
A foot in contact with the ground does not move in the world. So if a foot's
position in BODY coordinates changed between two samples, the BODY moved,
by exactly the opposite amount.

With one stance foot that gives translation only. With two or more it also
gives rotation, because the set of stance feet is a rigid pattern seen from a
moving frame: fitting the rigid transform between the old and new patterns
recovers both. Writing a_i for the stance feet in the body frame at sample k
and b_i at sample k+1, the world-fixed condition gives

    a_i = R(dtheta) b_i + d

which is a 2D Procrustes problem with a closed form:

    dtheta = atan2( SUM (Bx Ay - By Ax),  SUM (Bx Ax + By Ay) )
    d      = mean(a) - R(dtheta) mean(b)

where A and B are the two sets with their centroids removed. Then the world
pose integrates as

    yaw += dtheta
    pos += R(yaw_before) d

A tripod gait always has three feet down, so the fit is over-determined and
the least-squares solution above averages out per-joint error rather than
trusting any one leg.

=============================================================================
WHICH FEET ARE IN STANCE, WITHOUT A CONTACT SENSOR
=============================================================================
The foot sensors exist in the URDF but are off by default, and on hardware
there are none at all. What is always available is the leg geometry: in a
tripod gait the three stance feet sit at the bottom of their travel and the
three swing feet are lifted by up to step_height (45 mm). So a foot counts as
stance when it is within `stance_band` of the LOWEST foot.

That is a heuristic, and it has a known failure: during the handover at the
stance/swing boundary a foot is neither clearly up nor clearly down. The node
handles it by only using feet that were in stance in BOTH samples, which
drops the ambiguous ones automatically.

=============================================================================
WHAT THIS DOES NOT DO, AND WHY IT IS STILL WORTH HAVING
=============================================================================
It cannot see slip. If a foot slides, this node believes the body moved and
the body did not, exactly as wheel odometry believes a spinning wheel. That
is why the output is odometry and not a pose estimate: it is the input SLAM
corrects, not the answer.

It also does not estimate pitch or roll. The two-dimensional fit assumes the
body stays level, which a hexapod on flat ground roughly does. An IMU is the
right fix and this node's output is the right thing to fuse it with.

Topics
  sub  /joint_states   sensor_msgs/JointState     measured angles
  pub  /leg_odom       nav_msgs/Odometry          pose and twist
  pub  /odom/stance    std_msgs/Int32             stance feet used, for debug
  TF   odom -> base_link, only when publish_tf is true. It is FALSE by
       default so that this node can run alongside body_driver and be
       compared against it without two publishers fighting over one edge.
"""

from __future__ import annotations

import math

try:                                    # the node imports the package,
    from .kinematics import LEGS, forward_kinematics_body
except ImportError:                     # the tests import the file directly
    from hexapod_gait.kinematics import LEGS, forward_kinematics_body


JOINT_ORDER = [f"{leg.name}_{seg}_joint" for leg in LEGS
               for seg in ("coxa", "femur", "tibia")]


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# PART 1: the estimator. No ROS, so it can be tested against the gait
# generator directly, which is what tools/test_leg_odometry.py does.
# ---------------------------------------------------------------------------
class LegOdometry:

    def __init__(self, stance_band: float = 0.002, foot_radius: float = 0.012,
                 min_stance: int = 2, outlier_tol: float = 0.00015,
                 max_extrapolate: float = 0.06):
        self.stance_band = stance_band
        self.foot_radius = foot_radius
        self.min_stance = min_stance
        # How closely two feet must agree to be called planted together.
        # 0.3 mm, chosen by measurement: at 0.08 m/s and 100 Hz a planted
        # foot moves 0.8 mm per sample, and a low swing foot near the phase
        # boundary moves 0.3 to 0.6 mm. Loosening this to 1.5 mm let those
        # into the fit and cost 2 percent of distance; tightening it to
        # 0.1 mm makes the clean case slightly better and the noisy case
        # worse, because real joint noise then splits the planted feet apart.
        self.outlier_tol = outlier_tol
        self.max_extrapolate = max_extrapolate

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.z = 0.0

        self.vx = 0.0          # body-frame linear velocity
        self.vy = 0.0
        self.wz = 0.0

        self._prev: dict[str, tuple[float, float]] | None = None
        self.n_stance = 0
        self.skipped = 0       # updates with too few common stance feet
        self.rejected = 0      # feet dropped as disagreeing with the rest
        self._gap = 0.0        # seconds spent extrapolating across a handover

    # -- feet in the body frame, and which of them are down -----------------
    def feet(self, angles: dict[str, float]) -> dict[str, tuple[float, float, float]]:
        out = {}
        for leg in LEGS:
            try:
                t1 = angles[f"{leg.name}_coxa_joint"]
                t2 = angles[f"{leg.name}_femur_joint"]
                t3 = angles[f"{leg.name}_tibia_joint"]
            except KeyError:
                continue
            out[leg.name] = forward_kinematics_body(leg, t1, t2, t3)
        return out

    def stance_set(self, feet: dict[str, tuple[float, float, float]]
                   ) -> dict[str, tuple[float, float]]:
        if not feet:
            return {}
        lowest = min(p[2] for p in feet.values())
        return {n: (p[0], p[1]) for n, p in feet.items()
                if p[2] <= lowest + self.stance_band}

    # -- one sample of measured joint angles --------------------------------
    def update(self, angles: dict[str, float], dt: float) -> None:
        feet = self.feet(angles)
        if not feet:
            return

        # Body height: the stance feet are on the ground, so the body sits
        # their depth above it, plus the foot sphere's radius.
        lowest = min(p[2] for p in feet.values())
        self.z = -lowest + self.foot_radius

        stance = self.stance_set(feet)
        prev = self._prev
        self._prev = stance
        if prev is None:
            return

        common = [n for n in stance if n in prev]

        # WHICH OF THOSE FEET ARE REALLY CARRYING THE ROBOT
        #
        # Height alone is not enough, and the gait shows exactly why. Just
        # after lift-off a swing foot is only about 4 mm above the stance
        # feet, and at the phase boundary the gait plants all six for an
        # instant. A foot that is airborne but low has barely moved in the
        # body frame, while a planted foot has moved backwards by v*dt. Mix
        # the two in one least-squares fit and the answer is their average:
        # measured against the gait, that under-read the distance travelled
        # by 18 percent, and tightening the height band alone only got it to
        # 9 percent. A bias, not noise, so averaging never removes it.
        #
        # The discriminator is motion, not height. Every foot genuinely
        # planted implies the SAME displacement, and it is the LARGEST
        # displacement in the set, because an airborne foot near the ground is
        # nearly stationary in the body frame. So anchor on the foot that
        # moved most and keep only the feet that agree with it.
        if len(common) >= 2:
            disp = {n: (prev[n][0] - stance[n][0], prev[n][1] - stance[n][1])
                    for n in common}
            anchor = max(common, key=lambda n: math.hypot(*disp[n]))
            ax, ay = disp[anchor]
            # The tolerance scales with how far the anchor moved. A fixed
            # window cannot serve both ends of the speed range: 0.3 mm is
            # tight at 0.08 m/s (0.8 mm per sample) and hopelessly loose at
            # 0.04 m/s (0.4 mm per sample), where it re-admits the swing feet
            # and costs 2 percent again. A third of the anchor's own motion
            # holds at any speed, with a small floor so that a stationary
            # robot does not reject every foot for disagreeing about noise.
            tol = max(self.outlier_tol, 0.33 * math.hypot(ax, ay))
            keep = [n for n in common
                    if math.hypot(disp[n][0] - ax, disp[n][1] - ay) <= tol]
            if len(keep) >= self.min_stance:
                self.rejected += len(common) - len(keep)
                common = keep

        if len(common) < self.min_stance:
            # THE HANDOVER GAP, and why it is filled rather than skipped.
            #
            # Twice per gait cycle the supporting tripod swaps. For one or two
            # samples there is no foot that was planted in BOTH, so there is
            # nothing to measure against. Skipping those samples sounds
            # conservative and is not: the robot really did move during them,
            # so dropping them loses that distance every cycle. Measured on
            # the gait it cost about 2 percent of the distance travelled -- a
            # steady under-read, which is the worst kind of error because it
            # looks like careful behaviour.
            #
            # So the gap is bridged with the last measured velocity, for at
            # most `max_extrapolate` seconds. Beyond that the robot has
            # genuinely lost contact with the ground it was measuring against
            # and inventing motion would be worse than admitting ignorance.
            self.skipped += 1
            self.n_stance = len(common)
            if dt > 1e-9 and self._gap + dt <= self.max_extrapolate:
                self._gap += dt
                cy, sy = math.cos(self.yaw), math.sin(self.yaw)
                dx, dy = self.vx * dt, self.vy * dt
                self.x += cy * dx - sy * dy
                self.y += sy * dx + cy * dy
                self.yaw = wrap(self.yaw + self.wz * dt)
            return
        self._gap = 0.0
        self.n_stance = len(common)

        a = [prev[n] for n in common]          # older sample
        b = [stance[n] for n in common]        # newer sample
        n = len(common)
        acx = sum(p[0] for p in a) / n; acy = sum(p[1] for p in a) / n
        bcx = sum(p[0] for p in b) / n; bcy = sum(p[1] for p in b) / n

        num = sum((b[i][0] - bcx) * (a[i][1] - acy) -
                  (b[i][1] - bcy) * (a[i][0] - acx) for i in range(n))
        den = sum((b[i][0] - bcx) * (a[i][0] - acx) +
                  (b[i][1] - bcy) * (a[i][1] - acy) for i in range(n))
        dtheta = math.atan2(num, den) if (num or den) else 0.0

        c, s = math.cos(dtheta), math.sin(dtheta)
        dx = acx - (c * bcx - s * bcy)
        dy = acy - (s * bcx + c * bcy)

        # Integrate in the world frame, using the heading BEFORE this step:
        # the displacement was measured in the body frame it started in.
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        self.x += cy * dx - sy * dy
        self.y += sy * dx + cy * dy
        self.yaw = wrap(self.yaw + dtheta)

        if dt > 1e-9:
            self.vx, self.vy, self.wz = dx / dt, dy / dt, dtheta / dt


# ---------------------------------------------------------------------------
# PART 2: the ROS node. Plumbing only.
# ---------------------------------------------------------------------------
def main() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Int32
    from tf2_ros import TransformBroadcaster

    class LegOdometryNode(Node):
        def __init__(self) -> None:
            super().__init__("leg_odometry")
            d = self.declare_parameter
            self.odom = LegOdometry(
                stance_band=d("stance_band", 0.015).value,
                foot_radius=d("foot_radius", 0.012).value,
                min_stance=d("min_stance", 2).value,
            )
            # NOT /odom: in simulation the p3d plugin already publishes
            # ground-truth odometry there, and that clash is a gift. Running
            # both and differencing them is how the error figures in
            # tools/compare_odometry.py are produced.
            self.topic = d("odom_topic", "/leg_odom").value
            self.odom_frame = d("odom_frame", "odom").value
            self.base_frame = d("base_frame", "base_link").value
            # OFF by default: body_driver already owns world -> base_link in
            # simulation, and two publishers on one TF edge is a fight nobody
            # wins. Turn it on for hardware, or to let SLAM use this instead.
            self.publish_tf = bool(d("publish_tf", False).value)

            self.pub = self.create_publisher(Odometry, self.topic, 10)
            self.pub_n = self.create_publisher(Int32, "/odom/stance", 10)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(JointState, "/joint_states",
                                     self.on_joints, qos_profile_sensor_data)
            self.last = None
            self.get_logger().info(
                f"leg_odometry up. {self.odom_frame} -> {self.base_frame}, "
                f"TF publishing {'ON' if self.publish_tf else 'off'}")

        def on_joints(self, msg: JointState) -> None:
            now = self.get_clock().now()
            dt = 0.0 if self.last is None else \
                (now - self.last).nanoseconds * 1e-9
            self.last = now
            if dt < 0.0 or dt > 0.5:
                dt = 0.0

            self.odom.update(dict(zip(msg.name, msg.position)), dt)
            o = self.odom

            m = Odometry()
            m.header.stamp = msg.header.stamp
            m.header.frame_id = self.odom_frame
            m.child_frame_id = self.base_frame
            m.pose.pose.position.x = o.x
            m.pose.pose.position.y = o.y
            m.pose.pose.position.z = o.z
            m.pose.pose.orientation.z = math.sin(o.yaw * 0.5)
            m.pose.pose.orientation.w = math.cos(o.yaw * 0.5)
            m.twist.twist.linear.x = o.vx
            m.twist.twist.linear.y = o.vy
            m.twist.twist.angular.z = o.wz
            # Covariance is a statement, not decoration. Leg odometry drifts
            # with slip, so x/y are given 25 mm and yaw 3 deg one-sigma over a
            # second of walking; z, roll and pitch are not estimated at all
            # and are marked as such with a large number rather than zero,
            # which a consumer would read as certainty.
            big = 1e6
            m.pose.covariance[0] = 25e-3 ** 2
            m.pose.covariance[7] = 25e-3 ** 2
            m.pose.covariance[14] = big
            m.pose.covariance[21] = big
            m.pose.covariance[28] = big
            m.pose.covariance[35] = math.radians(3.0) ** 2
            self.pub.publish(m)
            self.pub_n.publish(Int32(data=o.n_stance))

            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp = msg.header.stamp
                t.header.frame_id = self.odom_frame
                t.child_frame_id = self.base_frame
                t.transform.translation.x = o.x
                t.transform.translation.y = o.y
                t.transform.translation.z = o.z
                t.transform.rotation.z = math.sin(o.yaw * 0.5)
                t.transform.rotation.w = math.cos(o.yaw * 0.5)
                self.tf.sendTransform(t)

    rclpy.init()
    node = LegOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
