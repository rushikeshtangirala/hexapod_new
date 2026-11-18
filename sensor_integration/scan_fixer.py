import math, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

N = 500  # fixed number of points per scan

class ScanFixer(Node):
    def __init__(self):
        super().__init__('scan_fixer')
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', 10)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        inc = 2 * math.pi / N
        ranges = [float('inf')] * N
        inten = [0.0] * N
        for i, r in enumerate(m.ranges):
            if not (m.range_min <= r <= m.range_max):
                continue
            a = m.angle_min + i * m.angle_increment
            b = int(((a + math.pi) % (2 * math.pi)) / inc) % N
            if r < ranges[b]:
                ranges[b] = r
                if i < len(m.intensities):
                    inten[b] = m.intensities[i]
        out = LaserScan()
        out.header = m.header
        out.angle_min = -math.pi
        out.angle_max = math.pi - inc
        out.angle_increment = inc
        out.scan_time = m.scan_time
        out.time_increment = m.scan_time / N if m.scan_time > 0 else 0.0
        out.range_min, out.range_max = m.range_min, m.range_max
        out.ranges, out.intensities = ranges, inten
        self.pub.publish(out)

rclpy.init()
rclpy.spin(ScanFixer())
