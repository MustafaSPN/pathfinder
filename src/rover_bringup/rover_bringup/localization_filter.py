import json
import math
import statistics

import rclpy
from geometry_msgs.msg import Twist, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_bringup.heading_core import HeadingFusion
from rover_bringup.konum_koruma import KonumKoruma

MAX_RANGE = 5000.0

# OAK-D jiroskopu (2026-12-18): kamera cercevesinde dikey (yukari) eksen x (dururken ivme x = +9.71).
GYRO_VAR = 4.0e-4        # (1.1 derece/s)^2; dururken olculen gurultu 0.36 derece/s
GYRO_TIMEOUT = 0.3       # bu kadar susarsa odometri donusune eski guveni geri verilir
# Odometri donusu direksiyon acisindan hesaplaniyor, sert donuste ~%30 fazla (RTK ile olculdu):
# jiroskop varken EKF'ye dusuk guvenle girer.
WHEEL_YAW_VAR_LOOSE = 1.0
WHEEL_YAW_VAR_DEFAULT = 0.01
BIAS_SAMPLES = 50        # ~2 s duruş
BIAS_MAX = math.radians(1.0)
BIAS_STD_MAX = math.radians(0.7)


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
        self.gyro_bias = 0.0
        self.bias_known = False
        self.still = []
        self.still_since = None
        self.gyro_seen = None
        self.wheel_seen = None
        self.gyro_ok = False
        self.gyro_pub = self.create_publisher(Imu, '/oak/yaw_rate', 10)
        self.wheel_yaw_pub = self.create_publisher(TwistWithCovarianceStamped, '/odom_yaw_rate', 10)
        self.create_subscription(Imu, '/oak/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_esp', self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, '/gps/imu', self.on_antenna, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/fix', self.on_fix, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/gps_raw', self.on_position, 10)
        # GPS sicrama korumasi: kotu iken /cmd_vel_konum sifir basar (twist_mux) -> Nav2 durur, elle surus gecer
        self.koruma = KonumKoruma()
        self.red = self.kotu = False
        self.dur_pub = self.create_publisher(Twist, '/cmd_vel_konum', 10)
        self.durum_pub = self.create_publisher(String, '/konum_durumu', 10)
        self.create_subscription(Odometry, '/odometry/global', self.on_tahmin, 10)
        self.create_timer(0.1, self.on_dur)
        self.create_timer(1.0, self.durum_yayinla)
        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.lever_timer = self.create_timer(1.0, self.anten_oku)

    def anten_oku(self):
        # Konum anteninin yeri URDF'ten (gps_link)
        try:
            v = self.tf_buf.lookup_transform('base_link', 'gps_link', rclpy.time.Time()).transform.translation
        except TransformException:
            return
        self.fusion.track.clear()
        self.fusion.lever = (v.x, v.y)
        self.lever_timer.cancel()
        self.get_logger().info(f'konum anteni: ileri {v.x:.3f} m, sol {v.y:.3f} m')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg):
        t = self.now()
        raw = msg.angular_velocity.x
        if not math.isfinite(raw):
            return
        self.gyro_seen = t
        self.update_bias(t, raw)
        rate = raw - self.gyro_bias
        self.fusion.on_gyro(t, rate)
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.orientation_covariance[0] = -1.0
        out.angular_velocity.z = rate
        out.angular_velocity_covariance = [GYRO_VAR, 0.0, 0.0, 0.0, GYRO_VAR, 0.0, 0.0, 0.0, GYRO_VAR]
        out.linear_acceleration_covariance[0] = -1.0
        self.gyro_pub.publish(out)

    def update_bias(self, t, raw):
        # Yalniz teker odometrisi "duruyor" derken; arac elle cevrilirse sapma/sinir kontrolu eler.
        if self.still_since is None or self.wheel_seen is None or t - self.wheel_seen > 0.5 \
                or t - self.still_since < 1.0:
            self.still.clear()
            return
        self.still.append(raw)
        if len(self.still) < BIAS_SAMPLES:
            return
        mean, std = statistics.fmean(self.still), statistics.pstdev(self.still)
        self.still.clear()
        if abs(mean) > BIAS_MAX or std > BIAS_STD_MAX:
            return
        if not self.bias_known:
            self.bias_known = True
            self.gyro_bias = mean
            self.get_logger().info(f'jiroskop sifirlandi: {math.degrees(mean):+.3f} derece/s')
        else:
            self.gyro_bias += 0.3 * (mean - self.gyro_bias)

    def on_wheel(self, msg):
        t = self.now()
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.fusion.on_wheel(t, v, w)
        self.wheel_seen = t
        if abs(v) > 0.01:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = t
        ok = self.gyro_seen is not None and t - self.gyro_seen < GYRO_TIMEOUT
        if ok != self.gyro_ok:
            self.gyro_ok = ok
            if ok:
                self.get_logger().info('donus kaynagi: OAK jiroskopu (odometri donusu dusuk guvende)')
            else:
                self.get_logger().warn('OAK jiroskopu sustu -> donus odometriden (sert donuste ~%30 fazla)')
        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.twist.twist.angular.z = w
        var = msg.twist.covariance[35]
        out.twist.covariance[35] = WHEEL_YAW_VAR_LOOSE if ok else (var if var > 0.0 else WHEEL_YAW_VAR_DEFAULT)
        self.wheel_yaw_pub.publish(out)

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
        gecer = self.koruma.on_gps(self.now(), p.x, p.y, math.sqrt(max(msg.pose.covariance[0], msg.pose.covariance[7], 0.0)))
        if gecer == self.red:
            self.red = not gecer
            self.get_logger().warn('GPS konumu kullanilmiyor: ' + self.koruma.neden if self.red else 'GPS konumu yeniden kullaniliyor')
        if gecer:
            self.position_pub.publish(msg)

    def on_tahmin(self, msg):
        p = msg.pose.pose.position
        self.koruma.on_tahmin(self.now(), p.x, p.y, msg.twist.twist.linear.x)

    def on_dur(self):
        if self.koruma.kotu != self.kotu:
            self.kotu = self.koruma.kotu
            self.get_logger().warn('konum guvenilmez, arac bekletiliyor: ' + self.koruma.neden if self.kotu else 'konum duzeldi, arac serbest')
            self.durum_yayinla()
        if self.kotu:
            self.dur_pub.publish(Twist())

    def durum_yayinla(self):
        self.durum_pub.publish(String(data=json.dumps({'kotu': self.kotu, 'neden': self.koruma.neden}, ensure_ascii=False)))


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
