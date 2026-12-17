#!/usr/bin/env python3
"""Direksiyon kilidi (MK-mini, 2026-12-17).

MK-mini'nin direksiyon motoru yavas: komut ani degisince (ornegin geri-sol -> ileri-sag) arac,
tekerler yeni aciya gelmeden yurumeye baslar ve bir sure yanlis yone gider. Bu dugum twist_mux ile
ESP arasinda durur ve hizi, tekerlerin GERCEK acisi (mkmini/steering_angle) istenen aciya
yaklasana kadar keser. Direksiyon acisi korunur, yani tekerler beklerken donmeye devam eder.

  /cmd_vel_mux (twist_mux) -> steer_gate -> /cmd_vel_out -> ESP (mkmini_base)

ESP'nin aci hesabi (ros_bridge): steer = atan(L * wz / v'), v' = |v| < 0.1 ise +-0.1 (v'nin isareti).
Hiz kesilince ayni aci icin wz yeniden hesaplanir. Hiz isareti kucuk bir degerle (0.002) korunur:
vites degisimi tekerler donerken yapilir, arac hareket etmez.

Teker acisi gelmezse (ESP yok / eski) kilit devre disi kalir, komut aynen gecer.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float32


class SteerGate(Node):
    def __init__(self):
        super().__init__('steer_gate')
        p = self.declare_parameter
        self.L = p('wheelbase', 0.6).value
        self.limit = p('steer_limit_deg', 27.0).value        # ESP STEER_LIMIT_DEG
        self.min_v = p('steer_min_speed', 0.10).value        # ESP STEER_MIN_SPEED
        self.err_full = p('err_full_deg', 3.0).value         # bu farkin altinda tam hiz
        self.err_stop = p('err_stop_deg', 8.0).value         # bu farkin ustunde hiz kesilir
        self.fb_timeout = p('feedback_timeout_s', 0.5).value
        self.enabled = p('enabled', True).value

        self.meas = None
        self.meas_t = 0.0
        self.gated_since = None
        self.create_subscription(Float32, 'mkmini/steering_angle', self._on_steer, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_mux', self._on_cmd, 10)
        # ESP aboneligi best-effort; reliable yayinci her ikisiyle de eslesir
        self.pub = self.create_publisher(Twist, '/cmd_vel_out', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.get_logger().info(f'direksiyon kilidi: tam hiz < {self.err_full} deg, dur > {self.err_stop} deg')

    def _on_steer(self, msg):
        self.meas = float(msg.data)
        self.meas_t = time.monotonic()

    def _target_deg(self, v, wz):
        vv = v if abs(v) >= self.min_v else (-self.min_v if v < 0 else self.min_v)
        a = math.degrees(math.atan(self.L * wz / vv))
        return max(-self.limit, min(self.limit, a))

    def _on_cmd(self, msg):
        v, wz = msg.linear.x, msg.angular.z
        fresh = self.meas is not None and time.monotonic() - self.meas_t < self.fb_timeout
        if not self.enabled or not fresh or abs(v) < 1e-3:
            self.pub.publish(msg)
            return
        target = self._target_deg(v, wz)
        err = abs(target - self.meas)
        if err <= self.err_full:
            scale = 1.0
        elif err >= self.err_stop:
            scale = 0.0
        else:
            scale = (self.err_stop - err) / (self.err_stop - self.err_full)
        if scale >= 1.0:
            self.pub.publish(msg)
            if self.gated_since is not None:
                self.get_logger().info(f'tekerler yetisti ({time.monotonic() - self.gated_since:.1f} s bekledi)')
                self.gated_since = None
            return
        if self.gated_since is None and scale == 0.0:
            self.gated_since = time.monotonic()
            self.get_logger().info(f'tekerler bekleniyor: hedef {target:+.1f}, gercek {self.meas:+.1f} deg')
        sign = -1.0 if v < 0 else 1.0
        nv = sign * max(abs(v) * scale, 0.002)
        vv = nv if abs(nv) >= self.min_v else sign * self.min_v
        out = Twist()
        out.linear.x = nv
        out.angular.z = math.tan(math.radians(target)) * vv / self.L
        self.pub.publish(out)


def main():
    rclpy.init()
    n = SteerGate()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
