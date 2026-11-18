import time, urllib.request, numpy as np, cv2, rclpy, threading
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

URL = 'http://127.0.0.1:8181/stream'

class Cam(Node):
    def __init__(self):
        super().__init__('esp32_cam')
        self.pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.br = CvBridge()
        self.frames = 0
        self.bytes = 0
        self.create_timer(2.0, self.report)
        threading.Thread(target=self.loop, daemon=True).start()
        self.get_logger().info(f'Reading {URL}')

    def report(self):
        self.get_logger().info(f'received {self.bytes} bytes, published {self.frames} frames in last 2 s')
        self.frames = 0
        self.bytes = 0

    def loop(self):
        while rclpy.ok():
            try:
                stream = urllib.request.urlopen(URL, timeout=5)
                buf = b''
                while rclpy.ok():
                    chunk = stream.read(4096)
                    if not chunk:
                        raise IOError('stream closed')
                    self.bytes += len(chunk)
                    buf += chunk
                    while True:
                        start = buf.find(b'\xff\xd8')
                        end = buf.find(b'\xff\xd9', start + 2) if start != -1 else -1
                        if start == -1 or end == -1:
                            break
                        jpg = buf[start:end + 2]
                        buf = buf[end + 2:]
                        frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                        if frame is None:
                            continue
                        frame = cv2.rotate(frame, cv2.ROTATE_180)
                        msg = self.br.cv2_to_imgmsg(frame, "bgr8")
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.header.frame_id = 'camera_link'
                        self.pub.publish(msg)
                        self.frames += 1
                    if len(buf) > 500000:
                        buf = b''
            except Exception as e:
                self.get_logger().warn(f'Stream error ({e}), reconnecting...')
                time.sleep(1)

rclpy.init()
rclpy.spin(Cam())
