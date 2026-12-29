import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class RoguePubNode(Node):
    """Simulates a forgotten teleop/joystick node fighting for /cmd_vel."""
    def __init__(self):
        super().__init__('forgotten_joystick_teleop')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.toggle = False
        self.create_timer(0.1, self.tick)
        self.get_logger().warn('forgotten_joystick_teleop active on /cmd_vel (10Hz)')

    def tick(self):
        msg = Twist()
        self.toggle = not self.toggle
        msg.linear.x = -0.20 if self.toggle else 0.0
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = RoguePubNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
