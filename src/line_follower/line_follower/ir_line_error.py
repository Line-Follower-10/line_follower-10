"""Node IR: /line_sensors/raw -> /line_error (+ gambar bar sensor /ir_view).

Dipakai sama persis untuk simulasi (ir_array_sim) maupun robot sungguhan (line_sensor_serial).
"""
import math

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Float32MultiArray

from line_follower import ir_core


class IrLineError(Node):
    """Posisi garis -1 (kiri) .. +1 (kanan); NaN bila tidak ada sensor di atas garis."""

    def __init__(self):
        super().__init__('ir_line_error')
        self.declare_parameter('white_level', 2500.0)   # nilai ADC di atas lantai putih
        self.declare_parameter('black_level', 800.0)    # nilai ADC di atas garis hitam
        self.declare_parameter('min_signal', 0.25)      # jumlah 'kegelapan' minimal

        self.bridge = CvBridge()
        self.err_pub = self.create_publisher(Float32, '/line_error', 10)
        self.view_pub = self.create_publisher(Image, '/ir_view', 10)
        self.create_subscription(Float32MultiArray, '/line_sensors/raw', self.on_raw, 10)

    def on_raw(self, msg):
        values = list(msg.data)
        if len(values) != len(ir_core.SENSOR_Y):
            self.get_logger().warn('Butuh 5 nilai sensor, diterima %d' % len(values),
                                   throttle_duration_sec=2.0)
            return
        dark = ir_core.darkness(values, self.get_parameter('white_level').value,
                                self.get_parameter('black_level').value)
        error = ir_core.line_error(dark, min_signal=self.get_parameter('min_signal').value)

        out = Float32()
        out.data = math.nan if error is None else float(error)
        self.err_pub.publish(out)

        if self.view_pub.get_subscription_count() > 0:
            view = self.bridge.cv2_to_imgmsg(self.draw(dark, error), 'bgr8')
            view.header.stamp = self.get_clock().now().to_msg()
            self.view_pub.publish(view)

    @staticmethod
    def draw(dark, error):
        """Gambar 5 batang sensor (tinggi = seberapa gelap) + penanda posisi garis."""
        width, height = 400, 240
        img = np.full((height, width, 3), 255, np.uint8)
        slot = width // len(dark)
        for i, (name, d) in enumerate(zip(ir_core.SENSOR_NAMES, dark)):
            x0 = i * slot + 12
            top = int(height - 50 - d * (height - 110))
            color = (0, 0, 255) if d > 0.5 else (160, 160, 160)
            cv2.rectangle(img, (x0, top), (x0 + slot - 24, height - 50), color, -1)
            cv2.putText(img, 'S%d' % (i + 1), (x0 + 8, height - 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 0, 0), 1)
            cv2.putText(img, '%.2f' % d, (x0 + 4, top - 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (0, 0, 0), 1)
        cv2.line(img, (width // 2, 40), (width // 2, height - 50), (255, 128, 0), 1)
        if error is None:
            cv2.putText(img, 'LINE LOST', (10, 26), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (0, 0, 255), 2)
        else:
            cv2.putText(img, 'error %+.2f' % error, (10, 26), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (0, 128, 0), 2)
            cx = int(width / 2 + error * (width / 2 - slot / 2))
            cv2.circle(img, (cx, 44), 8, (0, 0, 255), -1)
        return img


def main(args=None):
    rclpy.init(args=args)
    node = IrLineError()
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
