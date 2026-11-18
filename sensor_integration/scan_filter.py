import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.min_r = self.declare_parameter('min_range', 0.30).value   # robot body radius
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.get_logger().info(f'Removing points closer than {self.min_r} m')

    def cb(self, m):
        m.ranges = [float('inf') if r < self.min_r else r for r in m.ranges]
        self.pub.publish(m)

rclpy.init()
rclpy.spin(ScanFilter())
