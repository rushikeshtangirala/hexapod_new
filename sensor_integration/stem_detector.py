import cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge

class StemDetector(Node):
    def __init__(self):
        super().__init__('stem_detector')
        p = self.declare_parameter
        self.h_min = p('h_min', 35).value;  self.h_max = p('h_max', 85).value
        self.s_min = p('s_min', 60).value;  self.s_max = p('s_max', 255).value
        self.v_min = p('v_min', 40).value;  self.v_max = p('v_max', 255).value
        self.min_area = p('min_area', 150).value
        self.br = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.cb, 10)
        self.pub_img = self.create_publisher(Image, '/stem/image_annotated', 10)
        self.pub_found = self.create_publisher(Bool, '/stem/detected', 10)
        self.pub_count = self.create_publisher(Int32, '/stem/count', 10)
        self.pub_pt = self.create_publisher(PointStamped, '/stem/pixel', 10)
        self.get_logger().info('Stem detector running')

    def cb(self, msg):
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (self.h_min, self.s_min, self.v_min),
                                (self.h_max, self.s_max, self.v_max))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        stems = [c for c in contours if cv2.contourArea(c) >= self.min_area]

        biggest = None
        for c in stems:
            x, y, w, h = cv2.boundingRect(c)
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 0, 255), 2)
            cv2.putText(img, 'STEM', (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            if biggest is None or cv2.contourArea(c) > cv2.contourArea(biggest):
                biggest = c

        self.pub_found.publish(Bool(data=len(stems) > 0))
        self.pub_count.publish(Int32(data=len(stems)))
        if biggest is not None:
            x, y, w, h = cv2.boundingRect(biggest)
            pt = PointStamped()
            pt.header = msg.header
            pt.point.x = float(x + w / 2)   # pixel column of stem centre
            pt.point.y = float(y + h / 2)   # pixel row
            pt.point.z = float(cv2.contourArea(biggest))  # size (bigger = closer)
            self.pub_pt.publish(pt)

        cv2.putText(img, f'stems: {len(stems)}', (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        out = self.br.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.pub_img.publish(out)

rclpy.init()
rclpy.spin(StemDetector())
