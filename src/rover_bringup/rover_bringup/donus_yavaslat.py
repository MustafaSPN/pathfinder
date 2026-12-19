#!/usr/bin/env python3
"""Yon degisiminden once yavaslama.

Yol takipcisi (RPP) ileri<->geri gecis noktasina tam hizla giriyor, arac 1-2 m tasiyordu (2026-12-19).
Bu dugum RPP'nin izledigi yolu (/received_global_plan, arac cercevesi) dinler, ilk yon degisimine kalan
yola gore hiz sinirini /speed_limit ile verir. Yon degisimi yoksa sinir yoktur.
"""
import math

import rclpy
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def ilk_donus(pts):
    """Yol basindan ilk yon degisimine kadar yol uzunlugu (m); yoksa None."""
    d, a = 0.0, None
    for p, q in zip(pts, pts[1:]):
        v = (q[0] - p[0], q[1] - p[1])
        n = math.hypot(*v)
        if n < 1e-3:
            continue
        if a is not None and a[0] * v[0] + a[1] * v[1] < 0.0:
            return d
        d, a = d + n, v
    return None


def sinir(d, fren, gecikme, en_az):
    """d metrede durabilecek hiz: v*gecikme + v^2/(2*fren) = d."""
    k = fren * gecikme
    return max(en_az, math.sqrt(k * k + 2.0 * fren * d) - k)


class DonusYavaslat(Node):
    def __init__(self):
        super().__init__('donus_yavaslat')
        p = self.declare_parameter
        self.fren = p('fren', 0.8).value            # m/s2; araca verilen azami frenin (1.5) altinda
        self.gecikme = p('gecikme', 0.4).value      # s
        self.en_az = p('en_az_hiz', 0.35).value     # m/s; daha yavasta arac kalkamayabilir
        self.ust = p('ust_hiz', 1.8).value          # bunun ustunde sinir gerekmez
        self.son, self.son_t = None, self.get_clock().now()
        self.pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.create_subscription(Path, 'received_global_plan', self._yol, 1)

    def _yol(self, m):
        d = ilk_donus([(p.pose.position.x, p.pose.position.y) for p in m.poses])
        v = 0.0 if d is None else sinir(d, self.fren, self.gecikme, self.en_az)   # 0 = sinir yok
        if v >= self.ust:
            v = 0.0
        t = self.get_clock().now()
        if self.son is None or abs(v - self.son) >= 0.03 or (t - self.son_t).nanoseconds > 1e9:
            s = SpeedLimit()
            s.header.stamp = t.to_msg()
            s.percentage = False
            s.speed_limit = v
            self.pub.publish(s)
            self.son, self.son_t = v, t


def main():
    rclpy.init()
    n = DonusYavaslat()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
