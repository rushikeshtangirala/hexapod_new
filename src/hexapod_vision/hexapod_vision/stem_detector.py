#!/usr/bin/env python3
"""
stem_detector.py : find plant stems in the forward camera.

=============================================================================
1. WHAT THIS NODE IS FOR
=============================================================================
Checkpoint 9 needs to answer one question sixty times a second: "where is the
nearest stem, relative to the robot?" This node answers it, in metres, in
base_link coordinates. Everything else here is in service of that.

It deliberately knows nothing about walking, gaits or Gazebo. It consumes a
sensor_msgs/Image and publishes a position. Point it at a real camera and it
behaves identically, which is the entire reason perception is its own package.

=============================================================================
2. WHY COLOUR, AND WHAT COLOUR SPACE
=============================================================================
The targets are green, the world is not. That makes colour the cheapest
sufficient discriminator, and cheap matters: this runs beside a physics
simulation on the same machine.

But NOT in RGB. In RGB, "green" is a diagonal region whose position moves with
brightness, so a threshold tuned in sunlight fails in shade and vice versa.
HSV separates what a thing IS from how brightly it is lit:

    H  hue          which colour            largely lighting invariant
    S  saturation   how pure the colour     low for grey, white, black
    V  value        how bright              varies enormously with lighting

So the hue window does the identifying, and the saturation and value floors
exist only to reject pixels where hue is meaningless. Hue of a nearly grey
pixel is numerical noise: a shadow on the ground can report any hue at all.
Rejecting S < 80 removes that entire failure class.

OpenCV packs H into 0..179, not 0..359, because the byte has to hold it. Green
sits near 60 in those units. Getting this wrong by a factor of two is the most
common first bug in any OpenCV colour project.

=============================================================================
3. WHY SHAPE AS WELL
=============================================================================
Colour alone finds the right pixels and the wrong objects. A green patch of
grass, a reflection, a distant green wall all pass a hue test. A stem has a
property none of those reliably have: it is much taller than it is wide.

So the contour filter requires a minimum area (rejects speckle) and a minimum
height to width ratio (rejects blobs and horizontal features). Two independent
criteria that a false positive must satisfy simultaneously is worth far more
than one tightened criterion, because the failure modes are uncorrelated.

=============================================================================
4. HOW RANGE IS RECOVERED FROM A SINGLE CAMERA
=============================================================================
One camera cannot measure depth. It can, however, measure depth to a point
KNOWN TO LIE ON A PLANE, and the base of a stem lies on the ground.

This is inverse perspective mapping and it is worth understanding, because it
is the one piece of real geometry in the project's perception:

  1. A pixel (u, v) corresponds to a ray leaving the camera centre. In the
     optical frame that ray is ((u - cx)/fx, (v - cy)/fy, 1), straight from
     the pinhole model. fx, fy, cx, cy come from /camera/camera_info, so
     changing the camera resolution needs no code change here.

  2. Rotate that ray from the optical frame into base_link. Two rotations: the
     REP 145 to REP 103 axis relabelling, then the camera's mount pitch.

  3. The camera sits at a known height h above the ground. Walk along the ray
     until it reaches the ground plane. That scalar t is fixed by the vertical
     component alone, and substituting it back gives x and y.

The accuracy is limited by h, which is why the assumption is stated loudly
below rather than buried. Everything else is exact.

ALTERNATIVE, AND WHY IT IS NOT USED. Apparent height: a 0.30 m stem covering
N pixels is at range f * 0.30 / N. Simpler, but it needs the whole stem in
frame, and it fails exactly when the robot is close and the stem fills the
image, which is the moment the range matters most.

=============================================================================
5. TOPICS
=============================================================================
Subscribes
    /camera/image_raw     sensor_msgs/Image
    /camera/camera_info   sensor_msgs/CameraInfo    intrinsics, read once

Publishes
    /stem/detected        std_msgs/Bool             every frame
    /stem/bearing         std_msgs/Float32          radians, + is left
    /stem/position        geometry_msgs/PointStamped  base_link, metres
    /stem/debug_image     sensor_msgs/Image         annotated, for rqt

bearing is published whenever anything is seen. position is published only
when the stem's BASE is inside the image, because that is the pixel the ground
plane solution needs. An approach controller can steer on bearing alone and
only needs position for the stop condition, so this split matches how the
information is actually used.
"""

from __future__ import annotations

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32


# ---------------------------------------------------------------------------
# Camera extrinsics as a rotation matrix and a translation, base_link frame.
# Pure maths so the TF path and the parameter path can be tested against each
# other without ROS.
# ---------------------------------------------------------------------------
def rot_from_quat(x: float, y: float, z: float, w: float):
    """3x3 rotation matrix (list of rows) from a unit quaternion."""
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def param_extrinsics(pitch: float, cam_x: float):
    """
    base_link <- camera_optical_link, built from the two numbers this node
    used to carry: the mount pitch and the forward offset. Optical to
    camera_link is the REP 145 -> REP 103 axis swap (z fwd -> x, x right ->
    -y, y down -> -z); camera_link to base_link is a pitch about +Y.
    """
    c, s = math.cos(pitch), math.sin(pitch)
    r_opt = [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
    r_y = [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    R = [[sum(r_y[i][k] * r_opt[k][j] for k in range(3)) for j in range(3)]
         for i in range(3)]
    return R, (cam_x, 0.0, 0.0)


def ray_to_plane(R, t, rx: float, ry: float, cam_h: float, z_plane: float,
                 radius: float = 0.0):
    """
    Intersect the optical ray (rx, ry, 1) with the horizontal plane
    z_plane metres above the ground. The camera is cam_h above the ground.
    Returns (x, y) in base_link or None if the ray never reaches the plane.
    """
    bx = R[0][0] * rx + R[0][1] * ry + R[0][2]
    by = R[1][0] * rx + R[1][1] * ry + R[1][2]
    bz = R[2][0] * rx + R[2][1] * ry + R[2][2]
    if abs(bz) < 1e-6:
        return None
    s = (z_plane - cam_h) / bz
    if s <= 0.0:
        return None
    gx, gy = t[0] + s * bx, t[1] + s * by
    if radius > 0.0:
        dx, dy = gx - t[0], gy - t[1]
        d = math.hypot(dx, dy)
        if d > 1e-6:
            gx += dx / d * radius
            gy += dy / d * radius
    return (gx, gy)


class StemDetector(Node):

    def __init__(self) -> None:
        super().__init__("stem_detector")

        # ------------------------------------------------------------------
        # Colour window. Declared as parameters, not constants, because the
        # right values depend on lighting and are the first thing anyone
        # tunes. Change them live with:
        #   ros2 param set /stem_detector h_min 35
        # ------------------------------------------------------------------
        self.declare_parameter("h_min", 40)
        self.declare_parameter("h_max", 80)
        self.declare_parameter("s_min", 80)
        self.declare_parameter("v_min", 40)

        # Shape gate.
        self.declare_parameter("min_area_px", 40.0)
        self.declare_parameter("min_aspect", 1.5)

        # Kernel of the noise-removing OPEN. 3 is what the yellow weeds were
        # tuned with. 1 switches the opening off, which the red-flower preset
        # needs: at 3 m each flower disc is only 1 to 2 px tall and a 3 px
        # opening deletes the whole target.
        self.declare_parameter("open_px", 3)

        # ------------------------------------------------------------------
        # WHICH PIXEL OF THE BLOB IS RANGED, AND ON WHICH PLANE.
        #
        #   "base"      the bottom-centre of the box, solved on the plane
        #               z = target_base_height. Right for a target coloured
        #               all the way down to the soil (the yellow weeds).
        #
        #   "centroid"  the blob's centre of mass, solved on the plane
        #               z = target_height. Right for a target where ONLY
        #               the flower head carries the colour: the red-flowered
        #               weed has a dark green stem and leaves identical to
        #               the crop, so the lowest red pixel is the underside of
        #               the lowest flower, about 0.27 m up, and treating that
        #               as the soil would put the weed metres beyond itself.
        #
        # The flower head is ABOVE the camera (0.29 m against 0.132 m), so
        # the camera looks UP at it and the ray has to climb to meet the
        # plane. plane_point() handles both directions.
        # ------------------------------------------------------------------
        self.declare_parameter("range_mode", "base")
        self.declare_parameter("target_height", 0.29)

        # ------------------------------------------------------------------
        # GEOMETRY THAT MUST MATCH hexapod.sensors.xacro AND THE STANCE.
        #
        # These two numbers are duplicated from the model, and duplicated
        # numbers drift. That has already cost this project real time, so it
        # is stated plainly rather than hidden:
        #
        #   camera_pitch  must equal cam_pitch in hexapod.sensors.xacro
        #   camera_height must equal the camera's height above the GROUND,
        #                 which is the body's stance height plus cam_z
        #
        # The principled fix is a tf2 lookup of base_link to
        # camera_optical_link, which removes the first duplication entirely.
        # It does not remove the second: TF knows where the camera is on the
        # robot, not how high the robot is standing. That still comes from
        # the stance, or from odometry once the robot walks freely.
        #
        # A wrong camera_height does not break detection or bearing. It
        # scales range linearly, so the robot still steers correctly and
        # simply stops at the wrong distance.
        # ------------------------------------------------------------------
        self.declare_parameter("camera_pitch", 20.0 * math.pi / 180.0)
        # 0.132 m, and the same number in both configurations, which is a
        # useful coincidence rather than a fudge. Anchored, it is
        # fix_base_height. Standing on its own feet, it is the stance depth
        # 0.120 plus the foot sphere radius 0.012. The camera sits at cam_z
        # of zero, so it is at base_link height either way.
        self.declare_parameter("camera_height", 0.132)

        # THE GROUND PLANE IS NOT AT THE PLANT'S FOOT.
        #
        # ground_point() solves for where the ray meets z = 0, on the
        # assumption that the bottom of the blob is where the plant touches
        # the soil. It is not. The lowest green on these weeds is the rosette,
        # a ring of leaf discs sitting 0.020 m up, and at a shallow depression
        # angle a couple of centimetres of height becomes a great deal of
        # range:
        #
        #     true 0.6 m -> estimated 0.58 m   (2 cm out)
        #     true 1.5 m -> estimated 1.64 m   (14 cm)
        #     true 2.0 m -> estimated 2.23 m   (23 cm)
        #     true 3.0 m -> estimated 3.41 m   (41 cm)
        #
        # Always BEYOND the plant, always worse with distance. That is the
        # spray landing in bare soil past the weed.
        #
        # Solving for z = target_base_height instead removes the whole
        # range-dependent term. What is left is a constant offset, because the
        # lowest visible pixel is the near EDGE of the rosette rather than its
        # centre, so target_radius pushes the estimate back along the viewing
        # ray by the plant's own radius.
        self.declare_parameter("target_base_height", 0.020)
        self.declare_parameter("target_radius", 0.070)

        # How many blobs a single frame may report. More than a
        # handful is noise, not plants.
        self.declare_parameter("max_reported", 5)

        # Kernel that reconnects a plant the opening broke apart.
        # See the note beside the morphology in on_image().
        self.declare_parameter("merge_px", 11)
        self.declare_parameter("camera_x", 0.15635)

        self.declare_parameter("publish_debug", True)

        # ------------------------------------------------------------------
        # EXTRINSICS FROM TF, NOT FROM COPIED NUMBERS.
        #
        # camera_pitch and camera_x above are copies of the xacro, and the
        # section above says plainly that copies drift. With this on, the
        # camera's pose on the robot is read once from TF (base_link <-
        # camera_optical_link, published by robot_state_publisher from the
        # URDF itself), so moving or re-pitching the camera in the xacro
        # needs no edit here. The parameters remain as the fallback if TF is
        # not up, and the node warns if they disagree with the URDF.
        #
        # camera_height is NOT replaced: TF knows where the camera is on the
        # robot, not how high the robot is standing.
        # ------------------------------------------------------------------
        self.declare_parameter("use_tf_extrinsics", True)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("camera_frame", "camera_optical_link")
        self.extr = None           # (R, t) from TF once known
        self.tf_buf = None
        if bool(self.p("use_tf_extrinsics")):
            try:
                from tf2_ros import Buffer, TransformListener
                self.tf_buf = Buffer()
                self._tf_listener = TransformListener(self.tf_buf, self)
            except Exception as e:           # tf2 missing: parameters only
                self.get_logger().warn(f"TF unavailable ({e}); using parameters")
        try:
            from visualization_msgs.msg import Marker, MarkerArray
            self._Marker, self._MarkerArray = Marker, MarkerArray
            self.pub_markers = self.create_publisher(
                MarkerArray, "/stem/markers", 5)
        except Exception:
            self.pub_markers = None

        self.bridge = CvBridge()
        self.fx: float | None = None
        self.fy: float | None = None
        self.cx: float | None = None
        self.cy: float | None = None

        self.pub_detected = self.create_publisher(Bool, "/stem/detected", 10)
        self.pub_bearing = self.create_publisher(Float32, "/stem/bearing", 10)
        self.pub_position = self.create_publisher(
            PointStamped, "/stem/position", 10)
        self.pub_debug = self.create_publisher(Image, "/stem/debug_image", 2)
        self.pub_markers = getattr(self, "pub_markers", None)

        # Intrinsics arrive once and never change. Reading them from the topic
        # rather than hard-coding means the camera resolution in the xacro can
        # be halved for performance without touching this file.
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self.on_camera_info, 10)

        # Queue depth 1, deliberately. If detection falls behind the camera we
        # want the NEWEST frame, not a backlog of stale ones. A controller
        # acting on a 500 ms old bearing oscillates.
        self.create_subscription(Image, "/camera/image_raw", self.on_image, 1)

        self.get_logger().info("stem_detector up, waiting for camera_info")

    # ----------------------------------------------------------------------
    def on_camera_info(self, msg: CameraInfo) -> None:
        if self.fx is not None:
            return
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]
        self.get_logger().info(
            f"intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} "
            f"cx={self.cx:.1f} cy={self.cy:.1f} "
            f"({msg.width}x{msg.height})")

    # ----------------------------------------------------------------------
    def p(self, name: str):
        return self.get_parameter(name).value

    # ----------------------------------------------------------------------
    def ground_point(self, u: float, v: float, z_plane: float | None = None,
                     radius: float | None = None
                     ) -> tuple[float, float] | None:
        """
        Where does the ray through pixel (u, v) meet the ground?

        Returns (x, y) in base_link metres, x forward and y left, or None if
        the ray does not point downward and therefore never reaches the
        ground. See section 4 of the module docstring.
        """
        if self.fx is None:
            return None

        # 1. Ray in the optical frame: x right, y down, z forward.
        rx = (u - self.cx) / self.fx
        ry = (v - self.cy) / self.fy

        # 2. Rotate into base_link (TF if available, else the parameters),
        # 3. and march along it to the horizontal plane z_plane above the
        #    soil. The plane can be below the camera (a plant's foot) or
        #    above it (a flower head); ray_to_plane handles both and returns
        #    None for a ray that never reaches it.
        if z_plane is None:
            z_plane = float(self.p("target_base_height"))
        r = float(self.p("target_radius")) if radius is None else radius
        R, t = self.extrinsics()
        return ray_to_plane(R, t, rx, ry, float(self.p("camera_height")),
                            z_plane, r)

    # ----------------------------------------------------------------------
    def extrinsics(self):
        """base_link <- camera_optical_link: from TF once seen, else params."""
        if self.extr is not None:
            return self.extr
        if self.tf_buf is not None:
            try:
                from rclpy.time import Time
                tr = self.tf_buf.lookup_transform(
                    str(self.p("base_frame")), str(self.p("camera_frame")),
                    Time())
                q, v = tr.transform.rotation, tr.transform.translation
                self.extr = (rot_from_quat(q.x, q.y, q.z, q.w), (v.x, v.y, v.z))
                self._compare_with_params()
                return self.extr
            except Exception:
                pass
        return param_extrinsics(float(self.p("camera_pitch")),
                                float(self.p("camera_x")))

    def _compare_with_params(self) -> None:
        R, t = self.extr
        # optical +z (the viewing axis) in base_link; its pitch below level
        pitch = math.atan2(-R[2][2], math.hypot(R[0][2], R[1][2]))
        dp = math.degrees(pitch - float(self.p("camera_pitch")))
        dx = t[0] - float(self.p("camera_x"))
        msg = (f"camera extrinsics from TF: x={t[0]:.3f} y={t[1]:.3f} "
               f"z={t[2]:.3f} m, pitch {math.degrees(pitch):.1f} deg down")
        if abs(dp) > 0.5 or abs(dx) > 0.005:
            self.get_logger().warn(
                msg + f"  -- DIFFERS from parameters by {dp:+.1f} deg, "
                f"{dx * 1000:+.0f} mm. Using TF (the URDF is the truth).")
        else:
            self.get_logger().info(msg + ", agrees with parameters")

    # ----------------------------------------------------------------------
    @staticmethod
    def anchor(contour, box) -> tuple[float, float]:
        """Centre of mass of a blob, falling back to the box centre."""
        m = cv2.moments(contour)
        if m["m00"] > 1e-9:
            return m["m10"] / m["m00"], m["m01"] / m["m00"]
        x, y, w, hh = box
        return x + w / 2.0, y + hh / 2.0

    @staticmethod
    def in_frame(box, h_img: int, centroid_mode: bool) -> bool:
        """
        Is the pixel we are about to range actually inside the image?

        Base mode needs the bottom of the box off the bottom row. Centroid
        mode needs the whole blob inside: a flower head cut by the top edge
        has its centre of mass dragged down, which reads as further away.
        """
        x, y, w, hh = box
        if (y + hh) >= (h_img - 2):
            return False
        return (not centroid_mode) or y > 1

    def solve(self, u: float, v: float, centroid_mode: bool):
        if centroid_mode:
            return self.ground_point(u, v, float(self.p("target_height")), 0.0)
        return self.ground_point(u, v)

    # ----------------------------------------------------------------------
    def publish_markers(self, header, points) -> None:
        """
        This frame's detections as short-lived spheres in base_link, so RViz
        shows WHERE the camera thinks each weed is, on top of the lidar scan
        and the SLAM map. Half a second of lifetime: a detection that stops
        being made disappears instead of lingering as a false memory.
        """
        if self.pub_markers is None or not points:
            return
        m = self._Marker()
        m.header.stamp = header.stamp
        m.header.frame_id = str(self.p("base_frame"))
        m.ns, m.id = "stem_detections", 0
        m.type, m.action = self._Marker.SPHERE_LIST, self._Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = 0.08
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.6, 0.9
        m.pose.orientation.w = 1.0
        m.lifetime.nanosec = 500_000_000
        from geometry_msgs.msg import Point
        m.points = [Point(x=float(g[0]), y=float(g[1]),
                          z=float(self.p("target_height"))
                          if str(self.p("range_mode")) == "centroid" else 0.0)
                    for g in points]
        arr = self._MarkerArray()
        arr.markers = [m]
        self.pub_markers.publish(arr)

    # ----------------------------------------------------------------------
    def on_image(self, msg: Image) -> None:
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h_img, w_img = frame.shape[:2]

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h_lo, h_hi = int(self.p("h_min")), int(self.p("h_max"))
        s_lo, v_lo = int(self.p("s_min")), int(self.p("v_min"))
        if h_lo <= h_hi:
            mask = cv2.inRange(hsv, np.array([h_lo, s_lo, v_lo], np.uint8),
                               np.array([h_hi, 255, 255], np.uint8))
        else:
            # RED WRAPS AROUND. OpenCV hue is a circle 0..179 and red sits on
            # the join, so a red window is two slices: h_min..179 and 0..h_max.
            # Asking for h_min > h_max means exactly that. A single inRange
            # with h_min 172 and h_max 6 would match nothing at all.
            mask = cv2.inRange(hsv, np.array([h_lo, s_lo, v_lo], np.uint8),
                               np.array([179, 255, 255], np.uint8)) | \
                cv2.inRange(hsv, np.array([0, s_lo, v_lo], np.uint8),
                            np.array([h_hi, 255, 255], np.uint8))

        # OPEN then CLOSE, in that order, and the order matters.
        # Open (erode then dilate) deletes anything thinner than the kernel:
        # single-pixel colour noise vanishes. Close (dilate then erode) fills
        # small holes: a stem split in two by a highlight becomes one contour
        # again. Doing them the other way round would first weld the noise
        # into the target and then be unable to separate them.
        o_px = int(self.p("open_px"))
        if o_px > 1:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (o_px, o_px))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

        # PUT THE PLANT BACK TOGETHER.
        #
        # The opening above deletes anything thinner than about three pixels.
        # That is what it is for, and on a narrow lens it is harmless. On a
        # wide one it removes the plant's own stem: 20 mm of stem is 3.7 px at
        # 3 m through a 60 degree lens, but only 1.5 px through a 110 degree
        # one.
        #
        # Lose the stem and the weed stops being one tall object. It becomes a
        # wide rosette near the ground and a couple of small flower discs
        # above it, none of which passes a height/width test, so a plant in
        # plain view is discarded. That is exactly what happened when the lens
        # was widened, and it produced zero detections with nothing in the
        # logs to say why.
        #
        # A second closing with a kernel a few pixels wider than the gaps
        # bridges the fragments back into one contour. The weeds are 0.9 m
        # apart, which is 67 px at 3 m, so there is no danger of welding two
        # plants together.
        m_px = int(self.p("merge_px"))
        if m_px > 1:
            km = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (m_px, m_px))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, km)

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # EVERY qualifying blob, largest first, not just the largest.
        #
        # Publishing only the biggest one looks harmless because the biggest is
        # the nearest, which is the one you want to treat. It stops being
        # harmless the moment that plant has already been treated: the mission
        # discards detections of a weed it has sprayed, but the sprayed weed
        # goes on being the largest blob in the frame and masks the next one
        # behind it. The robot then walks past an untreated weed while staring
        # straight at it.
        #
        # So the frame reports all of them and the mission decides. The largest
        # still drives /stem/detected, /stem/bearing and the debug overlay,
        # because those are about "what is the robot looking at".
        qualifying = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < float(self.p("min_area_px")):
                continue
            x, y, w, hh = cv2.boundingRect(c)
            if w <= 0:
                continue
            if hh / float(w) < float(self.p("min_aspect")):
                continue
            qualifying.append((area, (x, y, w, hh), c))
        qualifying.sort(key=lambda a: -a[0])
        best = qualifying[0][1] if qualifying else None
        best_area = qualifying[0][0] if qualifying else 0.0
        centroid_mode = str(self.p("range_mode")) == "centroid"

        detected = best is not None
        self.pub_detected.publish(Bool(data=detected))

        # ------------------------------------------------------------------
        # DEBUG OVERLAY.
        #
        # The mask is tinted onto the image, not just the winning box. A box
        # alone tells you WHAT was chosen and nothing about WHY: if the
        # threshold is catching something unexpected, the box lands in a
        # strange place and the picture gives you no way to tell whether the
        # colour stage or the shape stage is at fault. Tinting every surviving
        # pixel magenta makes the colour stage visible directly, so one glance
        # separates "the threshold caught the wrong thing" from "the threshold
        # was right and the contour logic picked badly".
        #
        # The red cross marks the exact pixel handed to the ground-plane
        # solver. That single pixel is the entire input to the range estimate,
        # so seeing where it actually lands is the fastest way to understand a
        # wrong distance.
        # ------------------------------------------------------------------
        debug = bool(self.p("publish_debug"))
        annotated = frame
        if debug:
            annotated = frame.copy()
            sel = mask > 0
            if sel.any():
                annotated[sel] = np.clip(
                    0.4 * annotated[sel].astype(np.float32)
                    + np.array([150.0, 0.0, 150.0], dtype=np.float32),
                    0, 255).astype(np.uint8)

        if detected:
            x, y, w, hh = best
            u_centre = x + w / 2.0
            v_base = y + hh          # bottom of the box: where it meets soil
            if centroid_mode:
                u_centre, v_base = self.anchor(qualifying[0][2], best)

            bearing = math.atan2(u_centre - self.cx, self.fx) \
                if self.fx else 0.0
            # atan2 above is measured with +u to the right of the image, and
            # +y in base_link is LEFT, hence the negation. Getting this sign
            # wrong makes the robot steer away from every target it sees.
            self.pub_bearing.publish(Float32(data=float(-bearing)))

            # The base pixel is only meaningful if the stem's foot is inside
            # the frame. Touching the bottom row means the true base is below
            # the image and the ground solution would be badly wrong, so no
            # position is published and the controller keeps steering on
            # bearing alone.
            base_visible = self.in_frame(best, h_img, centroid_mode)
            gp = self.solve(u_centre, v_base, centroid_mode) \
                if base_visible else None

            # one message per qualifying blob, nearest first
            shown = []
            for _, box, cnt in qualifying[:int(self.p("max_reported"))]:
                if not self.in_frame(box, h_img, centroid_mode):
                    continue
                if centroid_mode:
                    ua, va = self.anchor(cnt, box)
                else:
                    ua, va = box[0] + box[2] / 2.0, box[1] + box[3]
                g = self.solve(ua, va, centroid_mode)
                if g is None:
                    continue
                pt = PointStamped()
                pt.header.stamp = msg.header.stamp
                pt.header.frame_id = "base_link"
                pt.point.x, pt.point.y, pt.point.z = g[0], g[1], 0.0
                self.pub_position.publish(pt)
                shown.append(g)
            self.publish_markers(msg.header, shown)

            # Throttled, so it is readable rather than a wall of text at
            # camera rate. These are the raw numbers behind the published
            # position: box in pixels, the base pixel used, and the result.
            # If the position is wrong, the fault is visible in exactly one
            # of these three and the log says which.
            self.get_logger().info(
                f"box x={x} y={y} w={w} h={hh}  "
                f"base_px=({u_centre:.0f},{v_base:.0f})  "
                f"n_contours={len(contours)}  "
                f"-> {('x=%.3f y=%.3f' % gp) if gp else 'no ground solution'}",
                throttle_duration_sec=2.0)

            if debug:
                cv2.rectangle(annotated, (x, y), (x + w, y + hh),
                              (0, 255, 255), 2)
                cv2.drawMarker(annotated, (int(u_centre), int(v_base)),
                               (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
                label = (f"{gp[0]:.2f}m  {math.degrees(-bearing):+.1f}deg"
                         if gp else f"{math.degrees(-bearing):+.1f}deg  "
                                    f"(base out of frame)")
                cv2.putText(annotated, label, (x, max(14, y - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        if debug:
            out = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            out.header = msg.header
            self.pub_debug.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StemDetector()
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
