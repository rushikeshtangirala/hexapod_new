import cv2, json, os, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32
from cv_bridge import CvBridge

FILE = os.path.expanduser('~/detect_colors.json')
GREEN_DEFAULT = {'h_min': 35, 'h_max': 85, 's_min': 60, 's_max': 255, 'v_min': 40, 'v_max': 255}
K3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
K15 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25))

class LeafHealth(Node):
    def __init__(self):
        super().__init__('leaf_health')
        self.min_area = self.declare_parameter('min_area', 2000).value
        self.thr = self.declare_parameter('patch_threshold', 0.12).value  # 12% patches = weed
        self.br = CvBridge()
        self.green, self.mtime = GREEN_DEFAULT, 0
        self.reload()
        self.create_timer(2.0, self.reload)
        self.create_subscription(Image, '/camera/image_raw', self.cb, 10)
        P = self.create_publisher
        self.p_img = P(Image, '/detections/image_annotated', 10)
        self.p_weed = P(Bool, '/weed/detected', 10)
        self.p_weed_n = P(Int32, '/weed/count', 10)
        self.p_ok_n = P(Int32, '/healthy/count', 10)
        self.get_logger().info(f'Leaf health running (weed if patches >= {self.thr*100:.0f}%)')

    def reload(self):
        if os.path.exists(FILE) and os.path.getmtime(FILE) != self.mtime:
            self.mtime = os.path.getmtime(FILE)
            self.green = json.load(open(FILE)).get('weed', GREEN_DEFAULT)
            self.get_logger().info(f'Green range: {self.green}')

    def cb(self, msg):
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        g = self.green
        green = cv2.inRange(hsv, (g['h_min'], g['s_min'], g['v_min']), (g['h_max'], g['s_max'], g['v_max']))
        green = cv2.morphologyEx(green, cv2.MORPH_OPEN, K3)
        leaves = cv2.morphologyEx(green, cv2.MORPH_CLOSE, K15)

        overlay = img.copy()
        n_weed = n_ok = 0
        cnts, _ = cv2.findContours(leaves, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            if cv2.contourArea(c) < self.min_area:
                continue
            hull = cv2.convexHull(c)
            leaf = np.zeros(green.shape, np.uint8)
            cv2.drawContours(leaf, [c], -1, 255, -1)
            leaf = cv2.erode(leaf, K3, iterations=2)           # ignore the leaf border
            leaf_px = cv2.countNonZero(leaf)
            if leaf_px == 0:
                continue
            patch = cv2.bitwise_and(leaf, cv2.bitwise_not(green))
            patch = cv2.morphologyEx(patch, cv2.MORPH_OPEN, K3)
            ratio = cv2.countNonZero(patch) / leaf_px

            overlay[patch > 0] = (0, 0, 255)                   # show patches in red
            x, y, w, h = cv2.boundingRect(hull)
            if ratio >= self.thr:
                n_weed += 1
                col, label = (0, 0, 255), f'WEED {ratio*100:.0f}%'
            else:
                n_ok += 1
                col, label = (0, 200, 0), f'HEALTHY {ratio*100:.0f}%'
            cv2.rectangle(img, (x, y), (x + w, y + h), col, 2)
            cv2.putText(img, label, (x, max(15, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)

        img = cv2.addWeighted(overlay, 0.35, img, 0.65, 0)
        cv2.putText(img, f'healthy: {n_ok}  weed: {n_weed}', (8, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

        self.p_weed.publish(Bool(data=n_weed > 0))
        self.p_weed_n.publish(Int32(data=n_weed))
        self.p_ok_n.publish(Int32(data=n_ok))
        out = self.br.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.p_img.publish(out)

rclpy.init()
rclpy.spin(LeafHealth())
