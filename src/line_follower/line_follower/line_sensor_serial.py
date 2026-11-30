#!/usr/bin/env python3
"""Read five comma-separated ADC values from an ESP32 and publish a ROS 2 topic."""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

try:
    import serial
except ImportError as exc:  # Helpful error on systems without pyserial.
    raise SystemExit('Install pyserial first: sudo apt install python3-serial') from exc


class LineSensorSerial(Node):
    def __init__(self):
        super().__init__('line_sensor_serial')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('topic', '/line_sensors/raw')
        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baud = self.get_parameter('baud_rate').get_parameter_value().integer_value
        topic = self.get_parameter('topic').get_parameter_value().string_value
        self.publisher = self.create_publisher(Float32MultiArray, topic, 10)
        self.serial_port = None
        self.last_connect_attempt = 0.0
        self.timer = self.create_timer(0.02, self.read_serial)
        self.get_logger().info(
            f'Waiting for ESP32 on {self.port} at {self.baud} baud; '
            'expected order: left_outer,left_inner,center,right_inner,right_outer'
        )

    def connect(self):
        now = time.monotonic()
        if now - self.last_connect_attempt < 2.0:
            return
        self.last_connect_attempt = now
        try:
            self.serial_port = serial.Serial(self.port, self.baud, timeout=0.05)
            self.get_logger().info(f'Connected to {self.port}')
        except serial.SerialException as exc:
            self.get_logger().warning(f'Cannot open {self.port}: {exc}')

    def read_serial(self):
        if self.serial_port is None or not self.serial_port.is_open:
            self.connect()
            return
        try:
            raw_line = self.serial_port.readline().decode('ascii', errors='ignore').strip()
            if not raw_line:
                return
            values = [float(value) for value in raw_line.split(',')]
            if len(values) != 5:
                self.get_logger().warning(f'Expected 5 values, got: {raw_line}')
                return
            message = Float32MultiArray()
            message.layout.dim = [MultiArrayDimension(
                label='left_outer,left_inner,center,right_inner,right_outer',
                size=5,
                stride=5,
            )]
            message.data = values
            self.publisher.publish(message)
        except (ValueError, UnicodeError) as exc:
            self.get_logger().warning(f'Invalid serial line: {exc}')
        except serial.SerialException as exc:
            self.get_logger().error(f'Serial connection lost: {exc}')
            try:
                self.serial_port.close()
            except Exception:
                pass
            self.serial_port = None

    def destroy_node(self):
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LineSensorSerial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
