#!/usr/bin/env python3
"""
tune_detector.py : read the detector's thresholds off the actual camera.

    source ~/hexapod_ws/install/setup.bash
    python3 tools/tune_detector.py --ros-args -p use_sim_time:=true

Run it with the simulation up and a weed somewhere in front of the robot.

WHY
Every colour threshold in this project has so far been derived from the
<diffuse> values in the world file, then adjusted by a model of how Gazebo
lights them. Both were guesses, and both were wrong in opposite directions:
the first let the decoy through because it ignored scene ambient, the second
rejected every real pixel because it overestimated saturation.

The camera is right there and publishes the truth fifteen times a second.
This samples it.

WHAT IT DOES
For each frame it converts to HSV and reports, for the pixels inside the hue
window alone, the distribution of saturation and value. The gate that is
actually doing the rejecting shows up immediately: if 40000 pixels pass hue
and 3 pass hue+S, the saturation floor is the problem, and the percentiles
tell you exactly where to put it.

It then recommends thresholds with a margin, taken from the data rather than
from a model of the renderer.
"""

from __future__ import annotations

import argparse


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=40)
    ap.add_argument("--h-min", type=float, default=24)
    ap.add_argument("--h-max", type=float, default=44)
    ap.add_argument("--s-min", type=float, default=120)
    ap.add_argument("--v-min", type=float, default=150)
    args, _ = ap.parse_known_args()

    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge

    class Tune(Node):
        def __init__(self):
            super().__init__("tune_detector")
            self.bridge = CvBridge()
            self.n = 0
            self.sat, self.val, self.hue = [], [], []
            self.create_subscription(Image, "/camera/image_raw", self.on_img, 1)
            print(f"sampling {args.frames} frames from /camera/image_raw ...\n")
            print(f"{'frame':>5s} {'in hue':>8s} {'+sat':>8s} {'+val':>8s} "
                  f"{'S p10':>6s} {'S p50':>6s} {'V p10':>6s} {'V p50':>6s}")
            print("-" * 62)

        def on_img(self, msg):
            if self.n >= args.frames:
                return
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            H, S, V = hsv[:, :, 0].astype(int), hsv[:, :, 1].astype(int), hsv[:, :, 2].astype(int)

            in_hue = (H >= args.h_min) & (H <= args.h_max)
            n_hue = int(in_hue.sum())
            n_sat = int((in_hue & (S >= args.s_min)).sum())
            n_val = int((in_hue & (S >= args.s_min) & (V >= args.v_min)).sum())

            if n_hue:
                s = S[in_hue]
                v = V[in_hue]
                self.sat.append(s)
                self.val.append(v)
                self.hue.append(H[in_hue])
                sp10, sp50 = np.percentile(s, [10, 50])
                vp10, vp50 = np.percentile(v, [10, 50])
            else:
                sp10 = sp50 = vp10 = vp50 = float("nan")

            self.n += 1
            print(f"{self.n:5d} {n_hue:8d} {n_sat:8d} {n_val:8d} "
                  f"{sp10:6.0f} {sp50:6.0f} {vp10:6.0f} {vp50:6.0f}")
            if self.n >= args.frames:
                self.report()

        def report(self):
            import numpy as np
            print("\n" + "=" * 70)
            print(" MEASURED FROM THE CAMERA, NOT FROM THE WORLD FILE")
            print("=" * 70)
            if not self.sat:
                print("  No pixel anywhere in the image fell inside the hue window")
                print(f"  {args.h_min:.0f}..{args.h_max:.0f}. Either no weed is in view, or the")
                print("  hue window itself is wrong. Point the robot at a weed and")
                print("  try again; if it still reports nothing, widen --h-min/--h-max")
                print("  and re-run to find where the weed pixels actually sit.")
                print("=" * 70)
                rclpy.shutdown()
                return
            s = np.concatenate(self.sat)
            v = np.concatenate(self.val)
            h = np.concatenate(self.hue)
            print(f"  pixels inside the hue window   {len(s)}")
            print()
            print(f"  {'':10s} {'p1':>6s} {'p5':>6s} {'p10':>6s} {'p50':>6s} "
                  f"{'p90':>6s} {'max':>6s}")
            for name, arr in (("hue", h), ("saturation", s), ("value", v)):
                q = np.percentile(arr, [1, 5, 10, 50, 90])
                print(f"  {name:10s} {q[0]:6.0f} {q[1]:6.0f} {q[2]:6.0f} "
                      f"{q[3]:6.0f} {q[4]:6.0f} {arr.max():6.0f}")
            s5 = np.percentile(s, 5)
            v5 = np.percentile(v, 5)
            print()
            print("  RECOMMENDED, with the weed's own 5th percentile as the floor")
            print("  minus a 20 unit margin:")
            print(f"      s_min  {max(0, int(s5) - 20)}      (weed p5 is {s5:.0f})")
            print(f"      v_min  {max(0, int(v5) - 20)}      (weed p5 is {v5:.0f})")
            print()
            print("  These are the pixels the CAMERA produced. Any threshold above")
            print("  the weed's own 5th percentile throws away part of the plant.")
            print("=" * 70)
            rclpy.shutdown()

    rclpy.init()
    n = Tune()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
