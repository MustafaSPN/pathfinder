#!/usr/bin/env python3
"""Yon degisiminden once yavaslama.

Yol takipcisi (RPP) ileri<->geri gecis noktasina tam hizla giriyor, arac 1-2 m tasiyordu (2026-12-19).
Bu dugum RPP'nin izledigi yolu (/received_global_plan, arac cercevesi) dinler, ilk yon degisimine kalan
yola gore hiz sinirini /speed_limit ile verir. Yon degisimi yoksa sinir yoktur.

Geri parcalar kisadir; ayni frenle arac 0.25-0.5 m/s'de kaliyordu. Geride daha gec ve sert fren yapilir.
Ayrica onundeki engelden geri geri uzaklasan arac yavaslatilmaz: carpisma denetcisinin on yavaslama bolgesi
(PolygonSlow) yalniz geri komutta kapatilir, komut geri degilse ya da kesilirse hemen acilir.
FootprintApproach hep aciktir.

Dar gecitte (2026-12-28, /engel_durumu 'dar'): PolygonSlow kapatilir, cunku gecidin iki yanindaki duvarlari 'onde engel'
sayip hizi bir daha yariya boluyordu (hizi engel_fren zaten 0.4 m/s'ye indirir); yol takibinin bakis mesafesi 2.0 -> 1.3 m
iner, arac cizgiyi yakindan izler. Durum 1.5 s gelmezse ikisi de normale doner.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Path
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String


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
        self.create_subscription(Path, 'received_global_plan', self._yol, 1)
        self.acik, self.istek, self.istek_t = None, None, 0.0       # PolygonSlow'un bilinen durumu
        self.geri_t = -1e9                                          # son geri komutun zamani
        self.par = self.create_client(SetParameters, 'collision_monitor/set_parameters')
        self.create_subscription(Twist, 'cmd_vel_smoothed', self._komut, 1)
        self.siki_t = -1e9
        self.yavas = False                                          # engel_fren zaten yavaslatmis
        self.dar_t = -1e9                                           # son 'dar' bilgisinin zamani
        self.bakis = (p('bakis', 2.0).value, p('bakis_dar', 1.3).value)
        self.bak, self.bak_istek, self.bak_t = None, None, 0.0
        self.kon = self.create_client(SetParameters, 'controller_server/set_parameters')
        self.create_subscription(String, '/engel_durumu', self._engel, 5)
        self.create_timer(0.1, self._bolge)
        self.create_timer(0.1, self._bakis)

    def _sn(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _engel(self, m):
        try:
            j = json.loads(m.data)
            if j.get('dar'):
                self.dar_t = self._sn()
            # bosluk < 0.6 (2026-12-28): dar virajda 2 m ileriye bakinca viraji iceriden kesip 'carpacagim' diye duruyordu
            if j.get('dar') or j.get('yakina') is not None or j.get('bosluk', 9.0) < 0.6:   # tek yanda yakin engelde de cizgi siki izlenir
                self.siki_t = self._sn()                       # PolygonSlow acik kalir: engel onde de olabilir (2026-12-28)
        except ValueError:
            pass

    def _bakis(self):
        t = self._sn()
        v = self.bakis[1] if t - self.siki_t < 1.5 else self.bakis[0]
        if self.bak_istek is not None:
            if self.bak_istek.done():
                r = self.bak_istek.result()
                self.bak = self.bak_yeni if r is not None and all(x.successful for x in r.results) else None
                self.bak_istek = None
            elif t - self.bak_t > 1.0:
                self.bak_istek, self.bak = None, None
        if self.bak_istek is None and self.bak != v and t - self.bak_t > 0.3 and self.kon.service_is_ready():
            q = SetParameters.Request()
            q.parameters = [Parameter('FollowPath.min_lookahead_dist', value=v).to_parameter_msg()]
            self.bak_istek, self.bak_yeni, self.bak_t = self.kon.call_async(q), v, t

    def _komut(self, m):
        # 2026-12-28: engelin yanindan 0.4 ile gecerken PolygonSlow bir daha yariya indiriyordu (0.2 m/s surunme)
        if m.linear.x > 0.55:
            self.yavas = False
        elif 0.05 < m.linear.x <= 0.45:
            self.yavas = True
        self.geri_t = self._sn() if m.linear.x < -0.02 else -1e9
        self._bolge()

    def _bolge(self):
        t = self._sn()
        ac = t - self.geri_t > 0.4 and t - self.dar_t > 1.5 and not self.yavas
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
        ayar = self.geri if geri_mi(pts) else (self.fren, self.gecikme, self.en_az)
        v = 0.0 if d is None else sinir(d, *ayar)   # 0 = sinir yok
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
