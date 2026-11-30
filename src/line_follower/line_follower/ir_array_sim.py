"""Simulasi larik 5 sensor IR (TCRT5000 + ADC ESP32) memakai kamera virtual menghadap ke bawah.

Gazebo Classic tidak punya sensor pantulan IR, jadi lantai dipotret dari atas dan tiap sensor
membaca rata-rata piksel di titiknya. Keluaran: /line_sensors/raw (Float32MultiArray, 0..4095)
-- topik yang sama dengan robot sungguhan (line_sensor_serial).
"""
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from line_follower import ir_core


class IrArraySim(Node):

    def __init__(self):
        super().__init__('ir_array_sim')
        self.declare_parameter('image_topic', '/ir_camera/image_raw')
        self.declare_parameter('fov', 1.6)           # harus sama dengan URDF (ir_camera)
        self.declare_parameter('cam_height', 0.06)   # m, tinggi kamera virtual di atas lantai
        self.declare_parameter('patch_radius', 3)    # piksel (patch (2r+1)^2 per sensor)
        self.declare_parameter('white_level', 2500.0)
        self.declare_parameter('black_level', 800.0)

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Float32MultiArray, '/line_sensors/raw', 10)
        self.dbg_pub = self.create_publisher(Image, '/ir_debug', 10)
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image, 10)

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        height, width = gray.shape[:2]
        cols, row, _ = ir_core.sensor_pixels(
            width, height, self.get_parameter('fov').value,
            self.get_parameter('cam_height').value)
        radius = int(self.get_parameter('patch_radius').value)
        adc = ir_core.gray_to_adc(ir_core.sample_sensors(gray, cols, row, radius))

        out = Float32MultiArray()
        out.data = [float(v) for v in adc]
        self.pub.publish(out)

        if self.dbg_pub.get_subscription_count() == 0:
            return
        white = self.get_parameter('white_level').value
        black = self.get_parameter('black_level').value
        dark = ir_core.darkness(adc, white, black)
        scale = 3
        debug = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
        for name, col, d in zip(ir_core.SENSOR_NAMES, cols, dark):
            on_line = d > 0.5
            color = (0, 0, 255) if on_line else (0, 200, 0)
            centre = (int(col * scale), int(row * scale))
            cv2.circle(debug, centre, (radius + 1) * scale, color, 2)
        cv2.putText(debug, 'IR: merah = di atas garis', (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 255, 255), 1)
        dbg = self.bridge.cv2_to_imgmsg(debug, 'bgr8')
        dbg.header = msg.header
        self.dbg_pub.publish(dbg)


def main(args=None):
    rclpy.init(args=args)
    node = IrArraySim()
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
