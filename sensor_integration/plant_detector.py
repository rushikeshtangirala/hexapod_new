import cv2, json, os, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge

FILE = os.path.expanduser('~/detect_colors.json')
DEFAULTS = {
    'stem': {'h_min': 5,  'h_max': 25, 's_min': 60, 's_max': 255, 'v_min': 20, 'v_max': 200},
    'weed': {'h_min': 35, 'h_max': 85, 's_min': 60, 's_max': 255, 'v_min': 40, 'v_max': 255},
}
K_OPEN = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
K_CLOSE = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))

class PlantDetector(Node):
    def __init__(self):
        super().__init__('plant_detector')
        self.min_area = self.declare_parameter('min_area', 150).value
        self.stem_aspect = self.declare_parameter('stem_aspect', 2.5).value  # long/thin ratio
        self.br = CvBridge()
        self.colors, self.mtime = DEFAULTS, 0
        self.reload()
        self.create_timer(2.0, self.reload)   # picks up new tuner values automatically
        self.create_subscription(Image, '/camera/image_raw', self.cb, 10)
        P = self.create_publisher
        self.p_img = P(Image, '/detections/image_annotated', 10)
        self.p_stem = P(Bool, '/stem/detected', 10)
        self.p_weed = P(Bool, '/weed/detected', 10)
        self.p_stem_n = P(Int32, '/stem/count', 10)
        self.p_weed_n = P(Int32, '/weed/count', 10)
        self.p_stem_pt = P(PointStamped, '/stem/pixel', 10)
        self.p_weed_pt = P(PointStamped, '/weed/pixel', 10)
        self.get_logger().info('Plant detector running (stems + weeds)')

    def reload(self):
        if os.path.exists(FILE) and os.path.getmtime(FILE) != self.mtime:
            self.mtime = os.path.getmtime(FILE)
            self.colors = json.load(open(FILE))
            self.get_logger().info(f'Loaded colours: {self.colors}')

    def mask(self, hsv, c):
        m = cv2.inRange(hsv, (c['h_min'], c['s_min'], c['v_min']), (c['h_max'], c['s_max'], c['v_max']))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, K_OPEN)
        return cv2.morphologyEx(m, cv2.MORPH_CLOSE, K_CLOSE)

    def blobs(self, m):
        out = []
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            aspect = max(w, h) / max(1, min(w, h))
            out.append((area, x, y, w, h, aspect))
        return out

    def publish_pt(self, pub, header, b):
        area, x, y, w, h, _ = b
        pt = PointStamped()
        pt.header = header
        pt.point.x, pt.point.y, pt.point.z = float(x + w / 2), float(y + h / 2), float(area)
        pub.publish(pt)

    def cb(self, msg):
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        stems = [b for b in self.blobs(self.mask(hsv, self.colors['stem'])) if b[5] >= self.stem_aspect]
        weeds = [b for b in self.blobs(self.mask(hsv, self.colors['weed'])) if b[5] < self.stem_aspect]

        for (_, x, y, w, h, _) in weeds:
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.putText(img, 'WEED', (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        for (_, x, y, w, h, _) in stems:
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cv2.putText(img, 'STEM', (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        cv2.putText(img, f'stems: {len(stems)}  weeds: {len(weeds)}', (8, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

        self.p_stem.publish(Bool(data=len(stems) > 0))
        self.p_weed.publish(Bool(data=len(weeds) > 0))
        self.p_stem_n.publish(Int32(data=len(stems)))
        self.p_weed_n.publish(Int32(data=len(weeds)))
        if stems:
            self.publish_pt(self.p_stem_pt, msg.header, max(stems))
        if weeds:
            self.publish_pt(self.p_weed_pt, msg.header, max(weeds))

        out = self.br.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.p_img.publish(out)

rclpy.init()
rclpy.spin(PlantDetector())
