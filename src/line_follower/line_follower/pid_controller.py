"""Node PID: /line_error -> /cmd_vel (logika ada di pid_core.py)."""
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from line_follower.pid_core import PidCore

DEFAULTS = {
    'linear_speed': 0.15,    # m/s  <-- kecepatan maju
    'min_speed': 0.05,       # kecepatan minimum di tikungan
    'slow_gain': 0.5,        # 0 = tanpa perlambatan
    'kp': 1.5,
    'ki': 0.0,
    'kd': 0.3,
    'max_angular': 2.0,      # rad/s
    'search_speed': 0.5,     # rad/s saat garis hilang
    'gap_tolerance': 0.8,    # detik minimal celah yang dilewati lurus
    'gap_distance': 0.30,    # m: panjang celah yang dilewati lurus
}


class PIDController(Node):
    """Kontrol kemudi robot dari error garis; berhenti bila data error terhenti."""

    def __init__(self):
        super().__init__('pid_controller')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.declare_parameter('watchdog_timeout', 0.5)   # detik tanpa /line_error -> berhenti

        self.core = PidCore()
        self.last_msg = self.get_clock().now()
        self.stopped = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Float32, '/line_error', self.on_error, 10)
        self.create_timer(0.1, self.on_watchdog)

    def on_error(self, msg):
        for name in DEFAULTS:
            setattr(self.core, name, self.get_parameter(name).value)
        now = self.get_clock().now()
        self.last_msg = now
        self.stopped = False
        linear, angular = self.core.update(msg.data, now.nanoseconds * 1e-9)
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.pub.publish(cmd)

    def on_watchdog(self):
        age = (self.get_clock().now() - self.last_msg).nanoseconds * 1e-9
        if age > self.get_parameter('watchdog_timeout').value and not self.stopped:
            self.pub.publish(Twist())
            self.core.reset()
            self.stopped = True


def main(args=None):
    rclpy.init(args=args)
    node = PIDController()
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
