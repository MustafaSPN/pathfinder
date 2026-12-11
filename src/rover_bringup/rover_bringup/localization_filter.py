import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix

from rover_bringup.heading_core import HeadingFusion

MAX_RANGE = 5000.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LocalizationFilter(Node):
    def __init__(self):
        super().__init__('localization_filter')
        self.fusion = HeadingFusion()
        self.dropped = 0
        self.source = 'none'
        self.heading_pub = self.create_publisher(Imu, '/gps/heading', 10)
        self.position_pub = self.create_publisher(Odometry, '/odometry/gps', 10)
        self.create_subscription(Imu, '/bno055/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_esp', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, '/gps/imu', self.on_antenna, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/gps_raw', self.on_position, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg):
        self.fusion.on_gyro(self.now(), msg.angular_velocity.z)

    def on_wheel(self, msg):
        self.fusion.on_wheel(self.now(), msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def on_antenna(self, msg):
        self.fusion.on_antenna(self.now(), yaw_of(msg.orientation), msg.orientation_covariance[8])

    def on_fix(self, msg):
        if msg.status.status < 0 or not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        self.fusion.on_fix(self.now(), msg.latitude, msg.longitude)
        result = self.fusion.output()
        if result is None:
            return
        if self.fusion.source != self.source:
            self.source = self.fusion.source
            self.get_logger().info(f'heading source: {self.source}')
        yaw, var = result
        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg.header.frame_id
        out.orientation.z = math.sin(yaw / 2.0)
        out.orientation.w = math.cos(yaw / 2.0)
        out.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, var]
        out.angular_velocity_covariance[0] = -1.0
        out.linear_acceleration_covariance[0] = -1.0
        self.heading_pub.publish(out)

    def on_position(self, msg):
        p = msg.pose.pose.position
        if (p.x == 0.0 and p.y == 0.0) or not math.hypot(p.x, p.y) < MAX_RANGE:
            self.dropped += 1
            self.get_logger().warn(f'invalid GPS position dropped ({self.dropped})', throttle_duration_sec=10.0)
            return
        self.position_pub.publish(msg)


def main():
    rclpy.init()
    node = LocalizationFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
