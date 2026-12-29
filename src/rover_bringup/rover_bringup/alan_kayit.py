"""Alan haritasi dugumu (2026-12-28): surerken kameranin gordugu bos yerleri ve engelleri biriktirir.

Paneldeki dugme aciksa (alan_depo.kayit_acik) her surus onay bekleyen bir dosya olur; kapaliysa hicbir sey yazilmaz.
Yalniz GPS guvenilirken biriktirir (gps_kapisi); surusu hicbir zaman durdurmaz, komut yayinlamaz.
Onayli harita varsa surus boyunca duvarlari onunla karsilastirir: uyusmuyorsa (GPS kaymis) /alan/durum 'kayik' der,
geo_map o sure kayitli duvarlari haritadan ceker.
"""
import bisect
import json
import math
import threading
import time
from collections import deque

import rclpy
from geographic_msgs.msg import GeoPoint
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from robot_localization.srv import ToLL
from sensor_msgs.msg import LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import String

from rover_bringup import alan_depo as depo
from rover_bringup.alan_harita import Alan
from rover_bringup.gps_kapisi import GpsKapisi

ARALIK = 0.3            # s, taramalar arasi en az
DURUNCA_BITIR = 45.0    # s, bu kadar durunca surus bitmis sayilir
EN_AZ_TARAMA = 60       # bundan kisa surus saklanmaz
DENETIM = 10.0          # s, onayli haritayla karsilastirma araligi


def yon(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AlanKayit(Node):
    def __init__(self):
        super().__init__('alan_kayit')
        self.poz = deque(maxlen=200)                # (t, x, y, yon) map'te
        self.kapi = GpsKapisi()
        self.kotu = False
        self.gps = None                             # son GPS noktasi map'te: (t, x, y)
        self.kilit = threading.Lock()
        self.alan, self.sifir, self.bas_ad = None, None, None
        self.n, self.son, self.son_t = 0, None, 0.0
        self.hareket_t = 0.0
        self.taban, self.taban_surum = None, None
        self.uyum = 'bilinmiyor'
        self.soruluyor = None                       # toLL istegi suruyor: (t,)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/alan/durum', latched)
        self.toll = self.create_client(ToLL, '/toLL')
        self.create_subscription(Odometry, '/odometry/global', self._poz, 20)
        self.create_subscription(Odometry, '/odometry/gps_raw', self._gps, 10)
        self.create_subscription(NavSatFix, '/fix', self._fix, qos_profile_sensor_data)
        self.create_subscription(String, '/konum_durumu', self._konum, 10)
        self.create_subscription(LaserScan, '/oak/scan', self._tarama, qos_profile_sensor_data)
        self.create_subscription(String, '/alan/komut', self._komut, 10)
        self.create_timer(1.0, self._saniye)
        threading.Thread(target=self._denetle, daemon=True).start()

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _poz(self, m):
        p = m.pose.pose
        t = self._t(m)
        if self.poz and t <= self.poz[-1][0]:
            if t < self.poz[-1][0] - 1.0:
                self.poz.clear()
            else:
                return
        self.poz.append((t, p.position.x, p.position.y, yon(p.orientation)))
        if abs(m.twist.twist.linear.x) > 0.05:
            self.hareket_t = time.monotonic()

    def _gps(self, m):
        self.gps = (self._t(m), m.pose.pose.position.x, m.pose.pose.position.y)

    def _konum(self, m):
        try:
            self.kotu = bool(json.loads(m.data).get('kotu'))
        except ValueError:
            pass

    def _fix(self, m):
        fark, x, y = None, 0.0, 0.0
        if self.gps is not None:
            t, x, y = self.gps
            p = self._ara(t)
            if p is not None:
                fark = math.hypot(x - p[0], y - p[1])
        self.kapi.fix(time.monotonic(), m.status.status == NavSatStatus.STATUS_GBAS_FIX,
                      math.sqrt(max(m.position_covariance[0], 0.0)), m.altitude, x, y, fark, self.kotu)

    def _ara(self, t):
        """t anindaki poz (iki olcum arasi dogrusal); 0.3 s'den uzaksa None."""
        L = self.poz
        if not L:
            return None
        i = bisect.bisect_left(L, (t,))
        if i == 0 or i == len(L):
            q = L[0 if i == 0 else -1]
            return q[1:] if abs(q[0] - t) < 0.3 else None
        a, b = L[i - 1], L[i]
        if b[0] - a[0] > 0.5:
            return None
        f = (t - a[0]) / (b[0] - a[0])
        d = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * d

    def _tarama(self, m):
        if not (depo.kayit_acik() or self.taban is not None):
            return
        s = time.monotonic()
        if s - self.son_t < ARALIK or not self.kapi.iyi(s):
            return
        t = self._t(m)
        p = self._ara(t)
        if p is None or (self.son is not None and math.hypot(p[0] - self.son[0], p[1] - self.son[1]) < 0.05
                         and abs(math.remainder(p[2] - self.son[2], 2 * math.pi)) < 0.03):
            return
        if self.sifir is None:
            self._sifir_sor(p)
            return
        self.son, self.son_t = p, s
        with self.kilit:
            if self.alan is None:
                self.alan, self.n, self.bas_ad = Alan(), 0, time.strftime('%Y%m%d_%H%M%S')
            self.alan.ekle(p[0] - self.sifir[2], p[1] - self.sifir[3], p[2], s, m.angle_min, m.angle_increment, m.ranges)
            self.n += 1

    def _sifir_sor(self, p):
        """Surus izgarasinin sifiri: aracin o anki yeri, enlem/boylam olarak (map her acilista baska yerden baslar)."""
        s = time.monotonic()
        if (self.soruluyor is not None and s - self.soruluyor < 5.0) or not self.toll.service_is_ready():
            return
        self.soruluyor = s
        r = ToLL.Request()
        r.map_point.x, r.map_point.y = p[0], p[1]

        def geldi(f):
            self.soruluyor = None
            try:
                g: GeoPoint = f.result().ll_point
            except Exception as e:
                self.get_logger().warn(f'toLL: {e}')
                return
            if math.isfinite(g.latitude) and abs(g.latitude) > 1e-3:
                self.sifir = (g.latitude, g.longitude, p[0], p[1])
        self.toll.call_async(r).add_done_callback(geldi)

    def _komut(self, m):
        if m.data == 'bitir':
            self._bitir()

    def _bitir(self):
        with self.kilit:
            a, z, n, ad = self.alan, self.sifir, self.n, self.bas_ad
            self.alan, self.sifir, self.n, self.son = None, None, 0, None
        self.uyum = 'bilinmiyor'
        if a is None or n < EN_AZ_TARAMA or not depo.kayit_acik():
            return
        h = depo.Harita(z[0], z[1])
        h.puan, h.gecis, h.gorul = a.puan, a.gecis, a.gorul

        def yaz():
            try:
                h.yaz(depo.yol('bekleyen', ad + '.npz'), tarama=n, duvar=int(h.duvar().sum()),
                      bos_m2=round(float(h.bos().sum()) * 0.01, 1))
                self.get_logger().info(f'surus kaydedildi, onay bekliyor: {ad} ({n} tarama)')
            except Exception as e:
                self.get_logger().error(f'surus yazilamadi: {e}')
            self._yayinla()
        threading.Thread(target=yaz).start()

    def _saniye(self):
        if self.alan is not None and time.monotonic() - self.hareket_t > DURUNCA_BITIR:
            self._bitir()
        self._yayinla()

    def _yayinla(self):
        acik = depo.kayit_acik()
        iyi = self.kapi.iyi(time.monotonic())
        self.pub.publish(String(data=json.dumps({
            'kayit': acik, 'gps_iyi': iyi, 'neden': '' if iyi else (self.kapi.neden or 'GPS oturuyor'),
            'tarama': self.n if acik else 0, 'uyum': self.uyum, 'bekleyen': len(depo.bekleyenler())}, ensure_ascii=False)))

    def _denetle(self):
        """Ayri is parcacigi: onayli harita ile suren surusun duvarlari ayni yerde mi?"""
        while rclpy.ok():
            try:
                v = depo.surum()
                if v != self.taban_surum:
                    self.taban, self.taban_surum = depo.onayli(), v
                    self.uyum = 'bilinmiyor'
                with self.kilit:
                    h = None
                    if self.taban is not None and self.alan is not None and self.n >= EN_AZ_TARAMA:
                        h = depo.Harita(self.sifir[0], self.sifir[1])
                        h.puan, h.gorul = self.alan.puan.copy(), self.alan.gorul
                if h is not None:
                    d = depo.hizalama(self.taban, h)[0]
                    if d != 'yeni':
                        u = 'uyumlu' if d == 'uyumlu' else 'kayik'
                        if u != self.uyum:
                            self.get_logger().info(f'alan haritasi: {u}')
                        self.uyum = u
            except Exception as e:
                self.get_logger().error(f'alan haritasi denetlenemedi: {e}', throttle_duration_sec=30.0)
            time.sleep(DENETIM)


def main(args=None):
    rclpy.init(args=args)
    n = AlanKayit()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n._bitir()
    n.destroy_node()
    rclpy.try_shutdown()
