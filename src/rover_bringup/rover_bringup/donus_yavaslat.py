#!/usr/bin/env python3
"""Yon degisiminden once yavaslama.

Yol takipcisi (RPP) ileri<->geri gecis noktasina tam hizla giriyor, arac 1-2 m tasiyordu (2026-12-19).
Bu dugum RPP'nin izledigi yolu (/received_global_plan, arac cercevesi) dinler, ilk yon degisimine kalan
yola gore hiz sinirini /speed_limit ile verir. Yon degisimi yoksa sinir yoktur.

Geri parcalar kisadir; ayni frenle arac 0.25-0.5 m/s'de kaliyordu. Geride daha gec ve sert fren yapilir.
Ayrica onundeki engelden geri geri uzaklasan arac yavaslatilmaz: carpisma denetcisinin on yavaslama bolgesi
(PolygonSlow) yalniz geri komutta kapatilir, komut geri degilse ya da kesilirse hemen acilir.
FootprintApproach hep aciktir.

Dar yer (2026-12-22): ileri giderken yolun ilerisinde govdenin yanina DAR_PAY'dan yakin engel varsa oraya DAR_HIZ ile
girilir. Kamera yalniz one baktigi icin engel goruntuden cikinca sinir DAR_YOL kadar daha surer.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Path
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

GOVDE_YAN, BURUN = 0.32, 0.77
DAR_PAY, DAR_HIZ, DAR_YOL, DAR_BAK = 0.35, 0.6, 1.2, 4.0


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


def geri_mi(pts):
    """Arac cercevesindeki yolun ilk parcasi geriye mi gidiyor."""
    for q in pts[1:]:
        dx, dy = q[0] - pts[0][0], q[1] - pts[0][1]
        if math.hypot(dx, dy) > 0.05:
            return dx < 0.0
    return False


def sinir(d, fren, gecikme, en_az):
    """d metrede durabilecek hiz: v*gecikme + v^2/(2*fren) = d."""
    k = fren * gecikme
    return max(en_az, math.sqrt(k * k + 2.0 * fren * d) - k)


def dar_yer(pts, engel):
    """Yol boyunca govdeye DAR_PAY'dan yakin ilk engele, burundan kalan yol (m); yoksa None. engel: Nx2, arac cercevesi."""
    if len(pts) < 2 or len(engel) < 3:
        return None
    P = np.asarray(pts, float)
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    k = s <= DAR_BAK
    P, s = P[k], s[k]
    u = np.hypot(engel[:, None, 0] - P[None, :, 0], engel[:, None, 1] - P[None, :, 1])
    i = u.argmin(1)
    # yolun ilk ve son noktasina dusenler yanda degil geride/ileride kalir
    m = (u[np.arange(len(i)), i] < GOVDE_YAN + DAR_PAY) & (i > 0) & (i < len(P) - 1)
    if m.sum() < 3:
        return None
    return max(0.0, float(np.sort(s[i[m]])[2]) - BURUN)


class DonusYavaslat(Node):
    def __init__(self):
        super().__init__('donus_yavaslat')
        p = self.declare_parameter
        self.fren = p('fren', 0.8).value            # m/s2; araca verilen azami frenin (1.5) altinda
        self.gecikme = p('gecikme', 0.4).value      # s
        self.en_az = p('en_az_hiz', 0.35).value     # m/s; daha yavasta arac kalkamayabilir
        self.geri = (p('fren_geri', 1.2).value, p('gecikme_geri', 0.3).value, p('en_az_hiz_geri', 0.5).value)
        self.ust = p('ust_hiz', 1.8).value          # bunun ustunde sinir gerekmez
        self.son, self.son_t = None, self.get_clock().now()
        self.pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.engel, self.engel_t = np.zeros((0, 2)), -1e9
        self.dar_kalan, self.komut_t = 0.0, None                    # dar yer sinirinin surecegi yol (m)
        self.create_subscription(LaserScan, 'oak/scan', self._tarama, qos_profile_sensor_data)
        self.create_subscription(Path, 'received_global_plan', self._yol, 1)
        self.acik, self.istek, self.istek_t = None, None, 0.0       # PolygonSlow'un bilinen durumu
        self.geri_t = -1e9                                          # son geri komutun zamani
        self.par = self.create_client(SetParameters, 'collision_monitor/set_parameters')
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._komut, 1)
        self.create_timer(0.1, self._bolge)

    def _sn(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tarama(self, m):
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        k = np.isfinite(r) & (r > 0.2) & (r < 5.0)
        self.engel, self.engel_t = np.c_[r[k] * np.cos(a[k]), r[k] * np.sin(a[k])], self._sn()

    def _dar(self, pts):
        """Dar yer icin hiz siniri; 0 = sinir yok."""
        d = dar_yer(pts, self.engel) if self._sn() - self.engel_t < 1.0 else None
        if d is not None:
            if d < 0.3:
                self.dar_kalan = DAR_YOL
            return math.sqrt(DAR_HIZ ** 2 + 2.0 * self.fren * d)
        return DAR_HIZ if self.dar_kalan > 0.0 else 0.0

    def _komut(self, m):
        t = self._sn()
        if self.komut_t is not None:
            self.dar_kalan = max(0.0, self.dar_kalan - abs(m.linear.x) * min(t - self.komut_t, 0.2))
        self.komut_t = t
        self.geri_t = self._sn() if m.linear.x < -0.02 else -1e9
        self._bolge()

    def _bolge(self):
        t = self._sn()
        ac = t - self.geri_t > 0.4
        if self.istek is not None:
            if self.istek.done():
                r = self.istek.result()
                self.acik = self.istenen if r is not None and all(x.successful for x in r.results) else None
                self.istek = None
            elif t - self.istek_t > 1.0:                            # cevap gelmedi: durum bilinmiyor, yeniden iste
                self.istek, self.acik = None, None
        if self.istek is None and self.acik != ac and self.par.service_is_ready():
            q = SetParameters.Request()
            q.parameters = [Parameter('PolygonSlow.enabled', value=ac).to_parameter_msg()]
            self.istek, self.istenen, self.istek_t = self.par.call_async(q), ac, t

    def _yol(self, m):
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        d = ilk_donus(pts)
        geri = geri_mi(pts)
        ayar = self.geri if geri else (self.fren, self.gecikme, self.en_az)
        v = 0.0 if d is None else sinir(d, *ayar)   # 0 = sinir yok
        dar = 0.0 if geri else self._dar(pts)
        if dar > 0.0:
            v = min(v, dar) if v > 0.0 else dar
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
