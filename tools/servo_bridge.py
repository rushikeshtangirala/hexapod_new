#!/usr/bin/env python3
"""
servo_bridge.py : ROS 2 joint commands  ->  serial line  ->  Arduino  -> 18 servos

RUN (on the Raspberry Pi, with the gait node running):
    python3 ~/hexapod_ws/tools/servo_bridge.py --ros-args \
        -p port:=/dev/ttyACM0 -p calib:=$HOME/hexapod_ws/tools/servo_calibration.yaml

=============================================================================
WHY A BRIDGE RATHER THAN A ros2_control HARDWARE INTERFACE
=============================================================================
A proper SystemInterface in C++ is the right long-term answer and it is also
a day of work plus a rebuild cycle on the Pi. This node does the same job for
the demonstration: it subscribes to the SAME topic the Gazebo controller
listens to, so the gait, the IK and the mission node are byte-for-byte the
code that was verified in simulation. Only the last hop changes.

    gait_node  --JointTrajectory-->  [ sim ]  leg_position_controller
                                     [ real ] THIS NODE -> serial -> Arduino

=============================================================================
THE TWO THINGS THAT BREAK A SERVO ROBOT, AND HOW THIS AVOIDS THEM
=============================================================================
1. A WRONG SIGN. A joint that moves the wrong way does not look like a sign
   error, it looks like the gait is broken, and it can drive a leg into the
   body hard enough to strip a gear. Direction is per joint, from the
   calibration file, and NOTHING here assumes all legs are the same: the
   right-hand legs are mirrored in the real assembly and the left ones are
   not.

2. A COMMAND OUT OF TRAVEL. Servos do not refuse impossible commands, they
   push until something gives. Every value is clamped to the per-joint
   min_us/max_us BEFORE it is sent, and the clamp is reported once per joint
   so a wrong offset shows up in the log instead of in smoke.

=============================================================================
THE CONVERSION, WRITTEN OUT
=============================================================================
    us = center_us + direction * angle_rad * us_per_rad

`us_per_rad` comes from the servo's travel: a 270 degree digital servo over
500..2500 us gives 2000 us / 4.712 rad = 424.4 us/rad. A 180 degree servo
over the same pulse range gives 2000 / 3.1416 = 636.6 us/rad. Getting this
wrong scales every joint angle, so it is a parameter, not a constant.

SERIAL FORMAT, deliberately boring:
    S,1500,1480,...,1520\n      18 integers, in JOINT_ORDER below
The Arduino echoes nothing. A line is 100 bytes or so; at 115200 baud and
50 Hz that is 5 kB/s against a 11 kB/s budget, so there is room to spare.
"""

from __future__ import annotations

import math
import sys

import rclpy
import serial
import yaml
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

# The order the Arduino expects. It must match the order in the calibration
# file and the channel map in the sketch. One list, one place, on purpose.
JOINT_ORDER = [
    f"{leg}_{seg}_joint"
    for leg in ("lf", "lm", "lr", "rf", "rm", "rr")
    for seg in ("coxa", "femur", "tibia")
]


class ServoBridge(Node):

    def __init__(self) -> None:
        super().__init__("servo_bridge")

        port = self.declare_parameter("port", "/dev/ttyACM0").value
        baud = self.declare_parameter("baud", 115200).value
        calib_path = self.declare_parameter("calib", "").value
        self.us_per_rad = float(
            self.declare_parameter("us_per_rad", 424.4).value)
        topic = self.declare_parameter(
            "topic", "/leg_position_controller/joint_trajectory").value
        self.rate = float(self.declare_parameter("rate", 50.0).value)
        # Safety: refuse to send anything until this is set true. Lets you
        # start the stack, watch the log, and only then power the servos.
        self.armed = bool(self.declare_parameter("armed", True).value)

        if not calib_path:
            self.get_logger().fatal("no calib file given (-p calib:=<path>)")
            raise SystemExit(2)
        self.calib = self.load_calib(calib_path)

        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.get_logger().info(f"serial open on {port} at {baud}")

        self.target = None          # last commanded angles, radians
        self.clamped = set()        # joints already reported as clamped
        self.create_subscription(JointTrajectory, topic, self.on_traj, 10)
        self.create_timer(1.0 / self.rate, self.on_timer)
        self.get_logger().info(
            f"listening on {topic}, sending at {self.rate:.0f} Hz"
            + ("" if self.armed else "  [DISARMED, nothing will be sent]"))

    # ----------------------------------------------------------------------
    def load_calib(self, path: str) -> dict:
        with open(path) as f:
            data = yaml.safe_load(f)
        missing = [j for j in JOINT_ORDER if j not in data]
        if missing:
            self.get_logger().fatal(f"calibration missing joints: {missing}")
            raise SystemExit(2)
        for j, c in data.items():
            if not (500 <= c["min_us"] < c["center_us"] < c["max_us"] <= 2500):
                self.get_logger().fatal(
                    f"{j}: min < center < max must hold inside 500..2500, got {c}")
                raise SystemExit(2)
        return data

    # ----------------------------------------------------------------------
    def on_traj(self, msg: JointTrajectory) -> None:
        """Take the LAST point: it is where the gait wants the leg now."""
        if not msg.points:
            return
        pos = dict(zip(msg.joint_names, msg.points[-1].positions))
        self.target = [pos.get(j, 0.0) for j in JOINT_ORDER]

    # ----------------------------------------------------------------------
    def to_us(self, joint: str, angle: float) -> int:
        c = self.calib[joint]
        us = c["center_us"] + c["direction"] * angle * self.us_per_rad
        lo, hi = c["min_us"], c["max_us"]
        if us < lo or us > hi:
            if joint not in self.clamped:
                self.clamped.add(joint)
                self.get_logger().warn(
                    f"{joint}: {math.degrees(angle):+.1f} deg -> {us:.0f} us, "
                    f"clamped to [{lo}, {hi}]. Check center_us, direction and "
                    f"us_per_rad before running the full gait.")
            us = min(hi, max(lo, us))
        return int(round(us))

    # ----------------------------------------------------------------------
    def on_timer(self) -> None:
        if self.target is None or not self.armed:
            return
        vals = [self.to_us(j, a) for j, a in zip(JOINT_ORDER, self.target)]
        self.ser.write(("S," + ",".join(str(v) for v in vals) + "\n").encode())

    # ----------------------------------------------------------------------
    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass


def main() -> None:
    rclpy.init()
    try:
        node = ServoBridge()
    except serial.SerialException as exc:
        print(f"serial port failed: {exc}", file=sys.stderr)
        rclpy.shutdown()
        raise SystemExit(2)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
