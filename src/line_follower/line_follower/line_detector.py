"""Node kamera: baca citra kamera, terbitkan /line_error dan citra debug /line_debug."""
import math

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from line_follower.detector_core import find_line


class LineDetector(Node):
    """Posisi garis: -1 (kiri) .. +1 (kanan); NaN bila garis tidak terlihat."""

    def __init__(self):
        super().__init__('line_detector')
        self.declare_parameter('threshold', 80)        # piksel < threshold = garis
        self.declare_parameter('roi_top_ratio', 0.4)   # 0.4 = pakai 60% bagian bawah gambar
        self.declare_parameter('min_area', 150.0)      # minimal piksel garis
        self.declare_parameter('image_topic', '/camera/image_raw')

        self.bridge = CvBridge()
        self.err_pub = self.create_publisher(Float32, '/line_error', 10)
        self.dbg_pub = self.create_publisher(Image, '/line_debug', 10)
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image, 10)

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        height, width = frame.shape[:2]
        roi_top = self.get_parameter('roi_top_ratio').value
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        result = find_line(gray, self.get_parameter('threshold').value, roi_top,
                           self.get_parameter('min_area').value)

        out = Float32()
        out.data = math.nan if result is None else float(result[0])
        self.err_pub.publish(out)

        if self.dbg_pub.get_subscription_count() == 0:
            return
        debug = frame.copy()
        top = int(height * roi_top)
        cv2.rectangle(debug, (0, top), (width - 1, height - 1), (0, 255, 0), 1)
        cv2.line(debug, (width // 2, top), (width // 2, height - 1), (255, 128, 0), 1)
        if result is None:
            cv2.putText(debug, 'LINE LOST', (10, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 255), 2)
        else:
            cv2.circle(debug, (int(result[1]), int(result[2])), 6, (0, 0, 255), -1)
            cv2.putText(debug, 'error %+.2f' % result[0], (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        dbg = self.bridge.cv2_to_imgmsg(debug, 'bgr8')
        dbg.header = msg.header
        self.dbg_pub.publish(dbg)


def main(args=None):
    rclpy.init(args=args)
    node = LineDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
