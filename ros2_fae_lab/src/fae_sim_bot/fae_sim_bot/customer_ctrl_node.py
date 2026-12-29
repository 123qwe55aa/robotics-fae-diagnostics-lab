import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class CustomerCtrlNode(Node):
    def __init__(self):
        super().__init__('customer_nav_ctrl')
        self.declare_parameter('scan_qos_reliable', False)
        self.declare_parameter('cmd_topic', '/cmd_vel')

        use_reliable = bool(self.get_parameter('scan_qos_reliable').value)
        cmd_topic = str(self.get_parameter('cmd_topic').value)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE if use_reliable else ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)

        self.last_scan_time = None
        self.front_dist = float('inf')
        self.bad_count = 0

        self.create_timer(0.1, self.control_loop)
        self.create_timer(2.0, self.report_loop)
        self.get_logger().info(
            f'customer_nav_ctrl started (scan_qos_reliable={use_reliable}, cmd_topic={cmd_topic})'
        )

    def on_scan(self, msg: LaserScan):
        self.last_scan_time = time.monotonic()
        finite_vals = [r for r in msg.ranges if math.isfinite(r)]
        if not finite_vals:
            self.bad_count += 1
            self.front_dist = float('nan')
            return
        mid = len(msg.ranges) // 2
        front = [r for r in msg.ranges[max(0, mid - 2):mid + 3] if math.isfinite(r)]
        self.front_dist = min(front) if front else float('inf')

    def control_loop(self):
        twist = Twist()
        if self.last_scan_time is None or (time.monotonic() - self.last_scan_time) > 1.0:
            # No fresh scan -> safe stop
            self.cmd_pub.publish(twist)
            return
        if not math.isfinite(self.front_dist):
            self.cmd_pub.publish(twist)
            return
        if self.front_dist > 0.8:
            twist.linear.x = 0.25
        else:
            twist.angular.z = 0.5
        self.cmd_pub.publish(twist)

    def report_loop(self):
        if self.last_scan_time is None:
            self.get_logger().warn('NO /scan received yet! Robot held at 0 m/s.')
        else:
            age = time.monotonic() - self.last_scan_time
            self.get_logger().info(
                f'scan_age={age:.2f}s front_dist={self.front_dist:.2f}m bad_frames={self.bad_count}'
            )


def main():
    rclpy.init()
    node = CustomerCtrlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
