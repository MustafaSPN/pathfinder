#!/usr/bin/env python3
"""Engele erken ve yumusak yavaslama (2026-12-26).

Izlenen yolun onunde engel varsa hizi, tampon engele DUR metre kala duracak sekilde azaltir. Hiz yumusaticisindan
(velocity_smoother) ONCE durur: /cmd_vel_nav -> engel_fren -> /cmd_vel_fren -> velocity_smoother. Boylece fren sert olmaz.
Egrilik korunur (w, v ile ayni oranda kuculur). Geri komutlar engele gore kisilmaz.
Yana kayarken ve geri cekilirken (/engel_durumu, rover_bt YanaKay) hiz ayrica sinirlanir.

Arac 2.5 m'de durup agac cozum bulamazsa 'gevse_s' sonra durma mesafesi 0.8 m'ye iner: eski davranis surer, arac
sonsuza kadar uzakta beklemez. Dar gecitte (2026-12-28, /engel_durumu 'dar') hiz oraya varmadan DAR_GECIT'e iner. Tarama 0.5 s'den eskiyse karisilmaz (kamera susmasini oak_scan ayrica durdurur).
"""
import math

import numpy as np

ARKA, ON, YAN = -0.17, 0.77, 0.32       # govde, base_link


def engele_yol(yol, nokta, pay=0.05, en=7.0, en_az=3):
    """yol: arac cercevesinde (x, y) listesi; nokta: (n, 2) tarama. (kalan yol m, donuste mi) ya da None.
    Yalniz ilk yon degisimine kadar bakar; yol geri basliyorsa None. Yon degisim noktasinin 0.4 m otesi de denetlenir
    (arac orada biraz tasiyor); temas orada ise 'donuste' True: 2.5 m kala degil, engele varmadan durulur."""
    if len(nokta) < en_az or len(yol) < 2:
        return None
    P = np.asarray(yol, float)
    P = P[int(np.hypot(P[:15, 0], P[:15, 1]).argmin()):]
    if len(P) < 2:
        return None
    d = np.diff(P, axis=0)
    n = np.hypot(d[:, 0], d[:, 1])
    ok = n > 1e-3
    P = np.vstack([P[:1], P[1:][ok]])
    d, n = d[ok], n[ok]
    if len(d) == 0 or d[0, 0] < 0.0:
        return None
    don = np.flatnonzero((d[1:] * d[:-1]).sum(1) < 0.0)
    donus = don.size > 0
    if donus:
        d, n, P = d[:don[0] + 1], n[:don[0] + 1], P[:don[0] + 2]
    S = np.concatenate([[0.0], np.cumsum(n)])
    # Arac (0, 0) yolun tam ustunde degil: simdiki sapma 3 m icinde sifira iner, supurulen serit denetlenir
    if math.hypot(*P[0]) < 1.0:
        P = P - P[0] * np.clip(1.0 - S / 3.0, 0.0, 1.0)[:, None]
    asil = S[-1]
    if donus:
        u = (P[-1] - P[-2]) / max(np.hypot(*(P[-1] - P[-2])), 1e-6)
        P, S = np.vstack([P, P[-1] + 0.4 * u]), np.append(S, asil + 0.4)
    s = np.arange(0.0, min(S[-1], en) + 1e-6, 0.1)
    if len(s) < 2:
        return None
    x, y = np.interp(s, S, P[:, 0]), np.interp(s, S, P[:, 1])
    h = np.arctan2(np.gradient(y), np.gradient(x))
    dx, dy = nokta[None, :, 0] - x[:, None], nokta[None, :, 1] - y[:, None]
    c, q = np.cos(h)[:, None], np.sin(h)[:, None]
    a, b = dx * c + dy * q, -dx * q + dy * c
    # yanda ve arkada kalan engel ilerlemeyi engellemez: yalniz onun suregeldigi serit
    dolu = ((a > 0.4) & (a < ON + pay) & (np.abs(b) < YAN + pay)).sum(1) >= en_az
    k = np.flatnonzero(dolu)
    return (float(s[k[0]]), bool(donus and s[k[0]] > asil - 0.8)) if k.size else None


def fren_hizi(d, dur, fren=1.0, gecikme=0.3):
    """d metre kala; 'dur' metre once durabilecek hiz: v*gecikme + v^2/(2*fren) = d - dur."""
    k = d - dur
    if k <= 0.0:
        return 0.0
    g = fren * gecikme
    return math.sqrt(g * g + 2.0 * fren * k) - g


class Onay:
    """Tek taramada belirip kaybolan nokta fren yaptirmaz (2026-12-26: bos yolda 7 kez durdu). Bir nokta, onceki iki
    taramadan birinde de 0.35 m yakininda goruldu ise gecerlidir: gercek engelde gecikme ~0.13 s. Yakin temasa
    collision_monitor onaysiz bakmaya devam eder."""

    def __init__(self, yakin=0.35):
        self.yakin, self.son = yakin, []

    def __call__(self, n):
        ok = np.zeros(len(n), bool)
        for e in self.son:
            if len(e) and len(n):
                ok |= (((n[:, None] - e[None]) ** 2).sum(2) < self.yakin ** 2).sum(1) >= 2
        self.son = (self.son + [n])[-2:]
        return n[ok]


class Fren:
    def __init__(self, dur=2.5, dur_yakin=0.8, gevse_s=5.0, en_az=0.2, kay_hiz=1.4, geri_hiz=0.6, dar_hiz=0.7, gecit_hiz=0.4, yan_hiz=0.6):
        self.dur, self.dur_yakin, self.gevse_s, self.en_az = dur, dur_yakin, gevse_s, en_az
        self.kay_hiz, self.geri_hiz = kay_hiz, geri_hiz
        self.dar_hiz, self.gecit_hiz, self.yan_hiz = dar_hiz, gecit_hiz, yan_hiz
        self.bekle_t = None
        self.acik_t = -1e9

    def sinir(self, t, d, v_istek, durum='', mesafe=None, dar=None, gecit=None, yakin=None, onde=None):
        """Bu anda izin verilen hiz (isaretsiz)."""
        if v_istek < 0.0:
            self.bekle_t = None
            return self.geri_hiz if durum == 'geri' else math.inf
        ust = self.kay_hiz if durum in ('yana', 'geri') else math.inf
        if durum == 'bekle' and mesafe is not None:   # agac yolu kapali goruyor ve cozum ariyor: engele varmadan dur
            u = fren_hizi(mesafe, 0.5)              # 0.5 m kala dur: cozum aranirken engele surunme
            ust = min(ust, u if u >= self.en_az else 0.0)
        if dar is not None:                         # yanindan 20 cm'den az payla gececek: oraya varmadan yavasla
            ust = min(ust, math.sqrt(self.dar_hiz ** 2 + 2.0 * max(0.0, dar[0] - 0.3)))
        if gecit is not None:                       # dar gecit, 'gecit' m sonra basliyor (icindeyken 0)
            ust = min(ust, math.sqrt(self.gecit_hiz ** 2 + 1.6 * max(0.0, gecit - 0.5)))
        if onde is not None:                        # yolun 35 cm yakininda engel, 'onde' m sonra: erken ve yumusak yavasla
            ust = min(ust, math.sqrt(0.4 ** 2 + 0.6 * max(0.0, onde - 0.8)))
        if yakin is not None:                       # tek yandaki engelin yanindan (< 28 cm) gececek, 'yakin' m sonra
            ust = min(ust, math.sqrt(self.yan_hiz ** 2 + 1.6 * max(0.0, yakin - 0.5)))
        if d is None:
            if t - self.acik_t > 0.4:           # tek karelik bosluk sayaci sifirlamasin
                self.bekle_t = None
            return ust
        self.acik_t = t
        d, donus = d
        if donus:                               # rotadaki geri donus noktasi engele yakin: oraya kadar yavasca
            return min(ust, max(self.en_az, fren_hizi(d, 0.2)) if d > 0.2 else 0.0)
        dur = self.dur
        if self.bekle_t is not None and t - self.bekle_t > self.gevse_s:
            dur = self.dur_yakin
        v = fren_hizi(d, dur)
        if v < self.en_az:
            if self.bekle_t is None:
                self.bekle_t = t
            v = 0.0
        return min(ust, v)


def main():
    import json
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Path
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from rover_bringup.hareketli import Izleyici, Suren, kesisme

    class EngelFren(Node):
        def __init__(self):
            super().__init__('engel_fren')
            p = self.declare_parameter
            self.f = Fren(p('dur', 2.5).value, p('dur_yakin', 0.8).value, p('gevse_s', 5.0).value)
            self.onay = Onay()
            self.acik = p('acik', True).value
            self.yol, self.nokta, self.nokta_t = [], np.zeros((0, 2)), -1e9
            self.durum, self.mesafe, self.gecit, self.yakin, self.durum_t = '', None, None, None, -1e9
            # Yoldan yandan gecen insan (2026-12-28): engel seride girmeden once yavasla
            self.iz, self.suren, self.poz, self.hiz, self.yaya, self.yaya_t = Izleyici(), Suren(), [], 0.0, None, -1e9
            self.create_subscription(Odometry, '/odometry/local', self._odom, qos_profile_sensor_data)
            self.pub = self.create_publisher(Twist, 'cmd_vel_fren', 1)
            self.create_subscription(Path, 'received_global_plan', self._yol, 1)
            self.create_subscription(LaserScan, '/oak/scan', self._tara, qos_profile_sensor_data)
            self.create_subscription(String, '/engel_durumu', self._durum, 5)
            self.create_subscription(Twist, 'cmd_vel_nav', self._komut, 1)

        def _sn(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _yol(self, m):
            self.yol = [(q.pose.position.x, q.pose.position.y) for q in m.poses]

        def _tara(self, m):
            r = np.asarray(m.ranges, np.float32)
            k = np.flatnonzero(np.isfinite(r) & (r > 0.0))
            a = m.angle_min + k * m.angle_increment
            n = np.stack([r[k] * np.cos(a), r[k] * np.sin(a)], 1)
            self.nokta, self.nokta_t = self.onay(n[r[k] < 6.0]), self._sn()

            try:
                self._hareketli(m)
            except Exception as e:                      # bu ek denetim bozulursa asil fren calismaya devam eder
                self.yaya = None
                self.get_logger().error(f'hareketli engel denetimi: {e}', throttle_duration_sec=10.0)

        def _odom(self, m):
            q, p = m.pose.pose.orientation, m.pose.pose.position
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.poz = [z for z in self.poz if t - z[0] < 0.8] + [(t, p.x, p.y, math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))]
            self.hiz = m.twist.twist.linear.x

        def _hareketli(self, m):
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if not self.poz:
                return
            p = min(self.poz, key=lambda z: abs(z[0] - t))
            if abs(p[0] - t) > 0.15:
                self.yaya = None
                return
            h = self.iz.ekle(t, p[1:], m.angle_min, m.angle_increment, m.ranges)
            _, x0, y0, a = self.poz[-1]
            g = self.poz[-1][0] - t                     # tarama gecikmesi: kisi bu surede de yurudu
            c, s = math.cos(a), math.sin(a)
            h = [((x + vx * g - x0) * c + (y + vy * g - y0) * s, -(x + vx * g - x0) * s + (y + vy * g - y0) * c,
                  vx * c + vy * s, -vx * s + vy * c) for x, y, vx, vy in h]
            d = kesisme(self.yol, h, max(self.hiz, 1.0))
            once = self.yaya
            self.yaya = self.suren(t, d, max(self.hiz, 0.0) * min(max(t - self.yaya_t, 0.0), 0.3))
            self.yaya_t = t
            if self.yaya is not None and once is None:
                self.get_logger().info(f'yola yandan biri giriyor, {self.yaya:.1f} m: yavasliyor')

        def _durum(self, m):
            try:
                j = json.loads(m.data)
                self.durum, self.mesafe, self.durum_t = j.get('durum', ''), j.get('mesafe'), self._sn()
                self.gecit = j.get('bosluga', 0.0) if j.get('dar') else None
                self.yakin = j.get('yakina')
            except ValueError:
                self.durum, self.mesafe, self.gecit, self.yakin = '', None, None, None

        def _komut(self, m):
            t, v = self._sn(), m.linear.x
            if self.acik and t - self.nokta_t < 0.5 and abs(v) > 1e-3:
                d = engele_yol(self.yol, self.nokta) if v > 0.0 else None
                dar = engele_yol(self.yol, self.nokta, 0.20, 4.0) if v > 0.7 and d is None else None
                on = engele_yol(self.yol, self.nokta, 0.35, 4.5, 2) if v > 0.4 else None
                taze = t - self.durum_t < 1.5          # agac durduysa eski durum gecersiz
                u = self.f.sinir(t, d, v, self.durum if taze else '', self.mesafe, dar, self.gecit if taze else None,
                                 self.yakin if taze else None, None if on is None else on[0])
                if v > 0.0 and self.yaya is not None:
                    y = fren_hizi(self.yaya, 0.8)
                    u = min(u, y if y >= 0.2 else 0.0)
                if abs(v) > u:
                    k = u / abs(v)
                    m.linear.x, m.angular.z = v * k, m.angular.z * k
            self.pub.publish(m)

    rclpy.init()
    n = EngelFren()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
