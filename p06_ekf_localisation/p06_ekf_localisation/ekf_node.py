import math
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu

from p06_ekf_localisation.ekf import EKF


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class EkfNode(Node):
    def __init__(self):
        super().__init__('ekf_node')
        self.declare_parameter('gps_std', 0.25)
        self.declare_parameter('yaw_std', 0.05)
        self.declare_parameter('wheel_scale_v', 1.08)
        self.declare_parameter('wheel_scale_w', 0.90)
        self.declare_parameter('auto_drive', True)
        self.ekf = EKF()
        self.wheel_only = [0.0, 0.0, 0.0]
        self.truth = None
        self.last = None
        self.errors = {'wheels': [], 'ekf': []}
        self.paths = {}
        for name in ('truth_path', 'wheel_path', 'ekf_path'):
            path = Path()
            path.header.frame_id = 'odom'
            self.paths[name] = (path, self.create_publisher(Path, name, 10))
        self.gps_pub = self.create_publisher(PointStamped, 'gps_point', 10)
        self.odom_pub = self.create_publisher(Odometry, 'ekf/odom', 10)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_wheels, 20)
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 20)
        self.create_subscription(Imu, 'imu', self.on_imu, 20)
        self.create_timer(1.0, self.fake_gps)
        self.create_timer(0.2, self.report)

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_wheels(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last is None:
            self.last = t
            return
        dt, self.last = t - self.last, t
        if not 0.0 < dt < 0.5:
            return
        v = msg.twist.twist.linear.x * self.get_parameter('wheel_scale_v').value
        w = msg.twist.twist.angular.z * self.get_parameter('wheel_scale_w').value
        v += random.gauss(0, 0.01)
        w += random.gauss(0, 0.01)
        self.ekf.predict(v, w, dt)
        x, y, yaw = self.wheel_only
        self.wheel_only = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt]

    def on_imu(self, msg):
        std = self.get_parameter('yaw_std').value
        self.ekf.update_yaw(yaw_of(msg.orientation) + random.gauss(0, std), std)

    def fake_gps(self):
        if self.truth is None:
            return
        std = self.get_parameter('gps_std').value
        x = self.truth[0] + random.gauss(0, std)
        y = self.truth[1] + random.gauss(0, std)
        self.ekf.update_position(x, y, std)
        p = PointStamped()
        p.header.frame_id = 'odom'
        p.header.stamp = self.get_clock().now().to_msg()
        p.point.x, p.point.y = x, y
        self.gps_pub.publish(p)

    def report(self):
        if self.get_parameter('auto_drive').value:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = 0.18, 0.25
            self.cmd.publish(cmd)
        if self.truth is None:
            return
        est = self.ekf.x
        self.add('truth_path', self.truth)
        self.add('wheel_path', self.wheel_only)
        self.add('ekf_path', est)
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.pose.pose = self.paths['ekf_path'][0].poses[-1].pose
        self.odom_pub.publish(odom)
        self.errors['wheels'].append(math.dist(self.truth[:2], self.wheel_only[:2]))
        self.errors['ekf'].append(math.hypot(self.truth[0] - est[0], self.truth[1] - est[1]))
        rmse = {k: math.sqrt(sum(e * e for e in v) / len(v)) for k, v in self.errors.items()}
        self.get_logger().info(
            f"RMSE wheels only {rmse['wheels']:.2f} m | EKF {rmse['ekf']:.2f} m",
            throttle_duration_sec=3.0)

    def add(self, name, pose):
        path, pub = self.paths[name]
        ps = PoseStamped()
        ps.header.frame_id = 'odom'
        ps.pose.position.x, ps.pose.position.y = float(pose[0]), float(pose[1])
        ps.pose.orientation.z = math.sin(pose[2] / 2)
        ps.pose.orientation.w = math.cos(pose[2] / 2)
        path.poses = (path.poses + [ps])[-3000:]
        pub.publish(path)


def main():
    rclpy.init()
    node = None
    try:
        node = EkfNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
