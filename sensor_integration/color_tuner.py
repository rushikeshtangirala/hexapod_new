import cv2, json, os, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

FILE = os.path.expanduser('~/detect_colors.json')
DEFAULTS = {
    'stem': {'h_min': 5,  'h_max': 25, 's_min': 60, 's_max': 255, 'v_min': 20, 'v_max': 200},
    'weed': {'h_min': 35, 'h_max': 85, 's_min': 60, 's_max': 255, 'v_min': 40, 'v_max': 255},
}
colors = json.load(open(FILE)) if os.path.exists(FILE) else DEFAULTS

class Tuner(Node):
    def __init__(self):
        super().__init__('color_tuner')
        self.br = CvBridge()
        self.frame = None
        self.create_subscription(Image, '/camera/image_raw', self.cb, 10)

    def cb(self, msg):
        self.frame = self.br.imgmsg_to_cv2(msg, 'bgr8')

def make_sliders(start):
    cv2.namedWindow('tuner')
    for k, mx in [('h_min',179),('h_max',179),('s_min',255),('s_max',255),('v_min',255),('v_max',255)]:
        cv2.createTrackbar(k, 'tuner', start[k], mx, lambda x: None)

def read_sliders():
    return {k: cv2.getTrackbarPos(k, 'tuner') for k in ['h_min','h_max','s_min','s_max','v_min','v_max']}

rclpy.init()
node = Tuner()
make_sliders(colors['weed'])
print("Keys:  1 = save as STEM   2 = save as WEED   Esc = quit")

while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.03)
    if node.frame is not None:
        v = read_sliders()
        hsv = cv2.cvtColor(node.frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (v['h_min'], v['s_min'], v['v_min']), (v['h_max'], v['s_max'], v['v_max']))
        cv2.imshow('camera', node.frame)
        cv2.imshow('tuner', mask)
    k = cv2.waitKey(1) & 0xFF
    if k == ord('1') or k == ord('2'):
        name = 'stem' if k == ord('1') else 'weed'
        colors[name] = read_sliders()
        json.dump(colors, open(FILE, 'w'), indent=2)
        print(f"Saved {name.upper()}: {colors[name]}")
    if k == 27:
        break
cv2.destroyAllWindows()
