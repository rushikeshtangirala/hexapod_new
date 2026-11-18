import cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class Tuner(Node):
    def __init__(self):
        super().__init__('stem_tuner')
        self.br = CvBridge()
        self.frame = None
        self.create_subscription(Image, '/camera/image_raw', self.cb, 10)
        cv2.namedWindow('tuner')
        for name, val, mx in [('H min',35,179),('H max',85,179),('S min',60,255),
                              ('S max',255,255),('V min',40,255),('V max',255,255)]:
            cv2.createTrackbar(name, 'tuner', val, mx, lambda x: None)

    def cb(self, msg):
        self.frame = self.br.imgmsg_to_cv2(msg, 'bgr8')

    def show(self):
        if self.frame is None:
            return
        g = lambda n: cv2.getTrackbarPos(n, 'tuner')
        hsv = cv2.cvtColor(self.frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (g('H min'), g('S min'), g('V min')),
                                (g('H max'), g('S max'), g('V max')))
        cv2.imshow('camera', self.frame)
        cv2.imshow('tuner', mask)

rclpy.init()
n = Tuner()
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.03)
    n.show()
    if cv2.waitKey(1) == 27:   # Esc to quit
        break
    if cv2.waitKey(1) == ord('p'):
        g = lambda x: cv2.getTrackbarPos(x, 'tuner')
        print(f"h_min={g('H min')} h_max={g('H max')} s_min={g('S min')} s_max={g('S max')} v_min={g('V min')} v_max={g('V max')}")
