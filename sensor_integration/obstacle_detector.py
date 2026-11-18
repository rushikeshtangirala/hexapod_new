import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        p = self.declare_parameter
        self.stop = p('stop_distance', 0.4).value      # metres
        self.warn = p('warn_distance', 0.8).value
        self.ignore = p('ignore_below', 0.15).value    # ignore robot's own body/wires
        self.fa = math.radians(p('front_angle', 30.0).value)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.p_det = self.create_publisher(Bool, '/obstacle/detected', 10)
        self.p_front = self.create_publisher(Float32, '/obstacle/front_distance', 10)
        self.p_status = self.create_publisher(String, '/obstacle/status', 10)
        self.last_log = 0.0
        self.get_logger().info(f'STOP < {self.stop} m, SLOW < {self.warn} m, ignoring < {self.ignore} m')

    def cb(self, s):
        front = left = right = float('inf')
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < max(s.range_min, self.ignore) or r > s.range_max:
                continue
            a = s.angle_min + i * s.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= self.fa:
                front = min(front, r)
            elif self.fa < a <= math.pi / 2:
                left = min(left, r)
            elif -math.pi / 2 <= a < -self.fa:
                right = min(right, r)

        state = 'STOP' if front < self.stop else ('SLOW' if front < self.warn else 'CLEAR')
        turn = 'left' if left > right else 'right'
        msg = f'{state}  front={front:.2f}m  left={left:.2f}m  right={right:.2f}m  better turn: {turn}'

        self.p_det.publish(Bool(data=front < self.stop))
        self.p_front.publish(Float32(data=front if math.isfinite(front) else 99.0))
        self.p_status.publish(String(data=msg))

        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_log > 0.5:
            self.get_logger().info(msg)
            self.last_log = now

rclpy.init()
rclpy.spin(ObstacleDetector())
