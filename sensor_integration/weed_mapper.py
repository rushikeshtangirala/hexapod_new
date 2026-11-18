import math, csv, os, time, rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener

class WeedMapper(Node):
    def __init__(self):
        super().__init__('weed_mapper')
        self.ahead = self.declare_parameter('camera_ahead', 0.30).value   # m in front of robot
        self.min_sep = self.declare_parameter('min_separation', 0.30).value
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.points = []
        self.csv_path = os.path.expanduser(f'~/plant_log_{time.strftime("%H%M")}.csv')
        with open(self.csv_path, 'w', newline='') as f:
            csv.writer(f).writerow(['time', 'type', 'x_m', 'y_m'])
        self.create_subscription(Bool, '/weed/detected', lambda m: m.data and self.add('weed'), 10)
        self.create_subscription(Int32, '/healthy/count', lambda m: m.data > 0 and self.add('healthy'), 10)
        self.pub = self.create_publisher(MarkerArray, '/plant_markers', 10)
        self.create_timer(1.0, self.publish)
        self.get_logger().info(f'Weed mapper running, logging to {self.csv_path}')

    def pose(self):
        try:
            t = self.buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x = t.transform.translation.x + self.ahead * math.cos(yaw)
        y = t.transform.translation.y + self.ahead * math.sin(yaw)
        return x, y

    def add(self, kind):
        p = self.pose()
        if p is None:
            return
        for k, x, y in self.points:
            if k == kind and math.hypot(p[0] - x, p[1] - y) < self.min_sep:
                return
        self.points.append((kind, p[0], p[1]))
        with open(self.csv_path, 'a', newline='') as f:
            csv.writer(f).writerow([time.strftime('%H:%M:%S'), kind, f'{p[0]:.2f}', f'{p[1]:.2f}'])
        self.get_logger().info(f'{kind.upper()} marked at x={p[0]:.2f} y={p[1]:.2f}')

    def publish(self):
        arr = MarkerArray()
        for i, (kind, x, y) in enumerate(self.points):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = 'plants', i, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.a = 1.0
            m.color.r, m.color.g = (1.0, 0.0) if kind == 'weed' else (0.0, 1.0)
            arr.markers.append(m)
        self.pub.publish(arr)

rclpy.init()
rclpy.spin(WeedMapper())
