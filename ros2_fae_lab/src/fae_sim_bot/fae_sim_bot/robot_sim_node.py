import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, JointState
from std_srvs.srv import Trigger, SetBool
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class RobotSimNode(Node):
    def __init__(self):
        super().__init__('robot_sim_base')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('inject_bad_scan', False)
        self.declare_parameter('scan_hz', 10.0)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.estop = False
        self.last_cmd_time = time.monotonic()
        self.last_step_time = time.monotonic()

        # SensorDataQoS (Best Effort) for /scan - standard for lidar drivers
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.scan_pub = self.create_publisher(LaserScan, '/scan', scan_qos)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)

        self.reset_srv = self.create_service(Trigger, '/reset_odom', self.on_reset)
        self.estop_srv = self.create_service(SetBool, '/toggle_estop', self.on_estop)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self._publish_static_tf()

        self.create_timer(0.05, self.step_sim)  # 20Hz physics & odom
        scan_hz = max(0.5, float(self.get_parameter('scan_hz').value))
        self.create_timer(1.0 / scan_hz, self.publish_scan)
        self.create_timer(2.0, self.log_status)

        self.get_logger().info(
            f'robot_sim_base started (publish_tf={self.get_parameter("publish_tf").value}, '
            f'scan_hz={scan_hz}, inject_bad_scan={self.get_parameter("inject_bad_scan").value})'
        )

    def _publish_static_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'laser_frame'
        t.transform.translation.x = 0.15
        t.transform.translation.z = 0.85
        t.transform.rotation.w = 1.0
        self.static_tf.sendTransform(t)

    def on_cmd(self, msg: Twist):
        self.vx = float(msg.linear.x)
        self.wz = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def on_reset(self, _req, res):
        self.x = self.y = self.yaw = 0.0
        res.success = True
        res.message = 'Odometry reset to (0, 0, 0)'
        self.get_logger().info(res.message)
        return res

    def on_estop(self, req, res):
        self.estop = bool(req.data)
        res.success = True
        res.message = f'E-Stop set to {self.estop}'
        self.get_logger().warn(res.message)
        return res

    def step_sim(self):
        now_m = time.monotonic()
        dt = min(0.1, max(0.0, now_m - self.last_step_time))
        self.last_step_time = now_m

        # 0.5s cmd_vel watchdog
        if self.estop or (now_m - self.last_cmd_time > 0.5):
            eff_vx, eff_wz = 0.0, 0.0
        else:
            eff_vx, eff_wz = self.vx, self.wz

        self.yaw += eff_wz * dt
        self.x += eff_vx * math.cos(self.yaw) * dt
        self.y += eff_vx * math.sin(self.yaw) * dt

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = eff_vx
        odom.twist.twist.angular.z = eff_wz
        self.odom_pub.publish(odom)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['l_hip', 'l_knee', 'l_ankle', 'r_hip', 'r_knee', 'r_ankle']
        phase = now_m * 4.0 if abs(eff_vx) > 0.01 else 0.0
        swing = 0.25 * math.sin(phase) if abs(eff_vx) > 0.01 else 0.0
        js.position = [swing, -abs(swing), 0.1 * swing, -swing, -abs(swing), -0.1 * swing]
        self.joint_pub.publish(js)

        if self.get_parameter('publish_tf').value:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = 'odom'
            tf_msg.child_frame_id = 'base_link'
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

    def publish_scan(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser_frame'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / 36.0
        scan.range_min = 0.1
        scan.range_max = 10.0

        bad = bool(self.get_parameter('inject_bad_scan').value)
        dist_wall = max(0.2, 3.0 - self.x)
        if bad:
            scan.ranges = [float('nan') if i % 3 == 0 else float('inf') for i in range(36)]
        else:
            scan.ranges = [dist_wall if abs(i - 18) <= 2 else 4.5 for i in range(36)]
        self.scan_pub.publish(scan)

    def log_status(self):
        self.get_logger().info(
            f'pose=({self.x:.2f}, {self.y:.2f}, yaw={math.degrees(self.yaw):.1f}deg) '
            f'cmd=({self.vx:.2f}, {self.wz:.2f}) estop={self.estop}'
        )


def main():
    rclpy.init()
    node = RobotSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
