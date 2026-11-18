import sys, cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
topic = sys.argv[1] if len(sys.argv) > 1 else '/detections/image_annotated'
rclpy.init(); n = Node('viewer'); br = CvBridge(); img = [None]
n.create_subscription(Image, topic, lambda m: img.__setitem__(0, br.imgmsg_to_cv2(m, 'bgr8')), 10)
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.03)
    if img[0] is not None:
        cv2.imshow(topic, cv2.resize(img[0], None, fx=2, fy=2))
    if cv2.waitKey(1) == 27:
        break
