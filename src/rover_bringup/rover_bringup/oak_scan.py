"""OAK derinliginden engel taramasi (LaserScan) + algi kaybi korumasi.

/oak/stereo/image_raw (16UC1, mm) + camera_info -> base_link'te noktalar ->
zeminden (her karede bulunan zemin duzlemi, 2026-12-17) yukseklik bandindaki noktalar engel -> 0.5 derecelik dilimlerde saglam
yakin mesafe (dusuk yuzdelik) -> /oak/scan (frame base_link).

Gurultu (2026-12-07 olcum: 3-6 m'de titreme ort 11 cm, maks 53 cm):
  - dilimde en yakin tek nokta yerine 'range_percentile' yuzdeligi (tekil gurultu noktasi engel olmaz)
  - minimum nokta sayisi mesafeyle olceklenir (yakinda cok nokta beklenir)
  - 'near_m' otesi: son 3 taramanin medyani; donus odom ile telafi edilir.
    'near_m' icindeki engel gecikmesiz gecer (guvenlik).

Kamera dilimi gorduyse ama engel yoksa menzil = inf (Nav2 orayi temizler);
gormedigi dilimler NaN (bilgi yok, temizlenmez).

Derinlik 'stale_timeout' saniyedir gelmiyorsa /cmd_vel_algi'ya sifir hiz basar.
twist_mux'ta Nav2'nin ustunde, joystick'in altinda: kamera susarsa otonom
surus durur, elle surus calisir.
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class OakScan(Node):
    def __init__(self):
        super().__init__('oak_scan')
        p = self.declare_parameter
        self.base_frame = p('base_frame', 'base_link').value
        self.ground_z = p('ground_z', -0.131).value          # zeminin base_link'teki z'si
        self.obst_min_h = p('obstacle_min_height', 0.12).value  # zeminden bu kadar yuksek = engel
        self.obst_max_h = p('obstacle_max_height', 1.2).value
        # 2026-12-29: parlak gokyuzu, yanindaki diregin mesafesini alip 0.8-1.2 m yukseklikte sahte serit oluyordu.
        # Alt ucu bundan yuksekteki cisim engel yazilmaz; yonu NaN olur (haritadaki eski iz silinmez). 0 = kapali
        self.yuksek_h = float(p('yuksek_h', 0.80).value)
        # Uzaktaki duz yol: bu mesafenin otesinde ust noktasi uzak_alcak_h'yi gecmeyen dilim NaN olur. 0 = kapali
        self.uzak_m = float(p('uzak_m', 3.5).value)
        self.uzak_alcak_h = float(p('uzak_alcak_h', 0.25).value)
        self.range_min = p('range_min', 0.2).value
        self.range_max = p('range_max', 6.0).value
        self.step = int(p('pixel_step', 2).value)
        self.min_hits = int(p('min_hits', 3).value)          # uzakta gereken en az engel noktasi
        self.hits_1m = float(p('hits_at_1m', 12.0).value)    # 1 m'de gereken; ~1/r^2 ile azalir
        self.pct = float(p('range_percentile', 10.0).value)  # dilim mesafesi = bu yuzdelik
        self.near_m = float(p('near_m', 2.0).value)          # bunun icindeki engeller gecikmesiz
        self.odom_frame = p('odom_frame', 'odom').value
        # Govde filtresi: base_link'te bu kutunun icindeki noktalar yok sayilir
        self.body = p('body_box', [-0.45, 0.45, -0.30, 0.30]).value  # xmin xmax ymin ymax
        self.stale_timeout = p('stale_timeout', 1.0).value
        # Gunes parlamasi (2026-12-18): kamera gunese bakinca en kisa olculebilir mesafede (~0.46 m) havada
        # asili sahte leke cikiyor, aracla birlikte gidiyor. Lense ghost_depth'ten yakin olup ghost_floor
        # altina inmeyen kume engel sayilmaz; o yon NaN (bilinmiyor) olur, haritadaki eski engel silinmez.
        # Yere basan gercek cisim bu mesafede ~0.16 m yukseklige kadar gorunur, etkilenmez.
        self.ghost_depth = p('ghost_depth', 0.6).value       # 0 = kapali
        self.ghost_floor = p('ghost_floor', 0.30).value      # zeminden (m)
        # Supheli engeller (2026-12-18, saha kareleri): (a) alti bos ince serit - gunese yakin bakarken gokyuzunde
        # cikan sahte derinlik; (b) gorusun cogunu kaplayan alcak bant - zemin egimi degisirken yolun kendisi.
        # Bunlar silinmez, dogrulanir: son confirm_n taramanin en az confirm_k tanesinde odom'da ayni yerde
        # (confirm_tol) gorulurse engel olur. Gercek cisim yerinde durur (%85-99), sahte yer degistirir (%0-26).
        self.conf_n = int(p('confirm_n', 5).value)           # 0 = kapali
        self.conf_k = int(p('confirm_k', 4).value)
        self.conf_tol = float(p('confirm_tol', 0.25).value)
        self.float_h = float(p('float_height', 0.35).value)  # bunun altinda dayanagi olan her sey kesin engel
        self.float_rows = int(p('float_rows', 12).value)     # bundan kalin cisim (arac tamponu vb.) kesin engel
        self.band_h = float(p('band_height', 0.30).value)
        self.band_bins = int(p('band_bins', 60).value)       # 0.5 derecelik dilim: 60 = 30 derece
        self.sus_hist = []
        # Arac dururken gokyuzundeki sahte leke de yerinde duruyor, confirm_k yetmiyor (2026-12-19). Alti bos serit,
        # float_near otesinde, arac en az float_move kadar baska yerdeyken de ayni noktada gorulduyse engel olur.
        self.float_move = float(p('float_move', 0.3).value)  # 0 = kapali
        self.float_near = float(p('float_near', 1.5).value)
        self.key_hist = []                                   # (x, y, noktalar): her ~0.1 m'de bir tarama
        self.flo = None
        # Uzak noktalara onay (2026-12-19): near_m otesindeki engel, son far_n taramanin far_k tanesinde odom'da ayni
        # yerde gorulmediyse NaN (bilinmiyor) olur. Hedefin yanina tek kez yazilan nokta silinmeyip yolu kapatiyordu.
        self.far_n = int(p('far_confirm_n', 5).value)         # 0 = kapali
        self.far_k = int(p('far_confirm_k', 3).value)
        self.far_tol = float(p('far_confirm_tol', 0.25).value)
        self.far_hist = []
        # Asili engel hafizasi (2026-12-26): duraktaki cam pano yakindan okunmuyor (bosluk ya da yansima), altindan zemin
        # gorundugu icin yonu 'bos' cikip haritadaki pano siliniyor, rota icinden ciziliyordu. Yere basan cisim gidince
        # yerinde zemin gorunur; asili cisimde zemin zaten gorunuyordu, kanit sayilmaz. asili_sn boyunca o yon NaN olur.
        self.asili_sn = float(p('asili_sn', 30.0).value)     # 0 = kapali
        self.asili_h = float(p('asili_h', 0.30).value)       # en alt noktasi zeminden bundan yuksekse asili
        self.asili_k = int(p('asili_k', 5).value)            # en az bu kadar kez (0.3 s arayla) gorulmus olmali
        self.asili = {}                                      # (i, j) 0.2 m odom hucresi -> [sayi, son gorulme]
        # Islenen tarama hizi (Hz). Derinlik 15 fps; 7.5 = her 2. kare (islemci payi, 2026-12-17)
        self.min_period = 0.9 / max(float(p('rate_hz', 20.0).value), 0.1)
        self.nbins = int(p('bins', 720).value)
        self.hist = []  # (yaw, ranges) son taramalar
        # Zemin duzlemi tahmini (2026-12-17): arac egimli dururken / zemin hafif yukselirken zemin engel
        # sayilmasin. Her karede z = a + b*x + c*y duzlemi RANSAC ile bulunur, engel yuksekligi buna gore.
        self.gfit = bool(p('ground_fit', True).value)
        self.g_slope = math.tan(math.radians(float(p('ground_max_slope_deg', 15.0).value)))
        self.g_anchor_x = float(p('ground_anchor_x', 0.3).value)     # dingiller arasi temas noktasi
        self.g_anchor_tol = float(p('ground_anchor_tol', 0.12).value)  # orada zemin ground_z +- bu
        self.g_xmin, self.g_xmax = 0.8, 5.0
        self.plane = np.array([self.ground_z, 0.0, 0.0])               # a, b, c (yumusatilmis)
        self.plane_ok = False
        self.rng = np.random.default_rng(0)

        self.tf_buf = Buffer()
        self.tf_lis = TransformListener(self.tf_buf, self)
        self.K = None
        self.R = None
        self.t = None
        self.last_depth = 0.0
        self.last_proc = 0.0
        self.stats = {}

        self.pub = self.create_publisher(LaserScan, '/oak/scan', 5)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel_algi', 5)
        self.stat_pub = self.create_publisher(String, '/oak/scan_durum', 5)
        self.create_subscription(CameraInfo, '/oak/stereo/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/oak/stereo/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_timer(0.1, self.watchdog)
        self.create_timer(1.0, self.publish_stats)
        self.get_logger().info('oak_scan hazir: /oak/stereo/image_raw -> /oak/scan')

    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def lookup(self, frame):
        try:
            tr = self.tf_buf.lookup_transform(self.base_frame, frame, rclpy.time.Time())
        except Exception as e:  # TF henuz yok
            self.get_logger().warn(f'TF {self.base_frame}<-{frame} yok: {e}', throttle_duration_sec=5.0)
            return False
        self.R = quat_to_mat(tr.transform.rotation)
        v = tr.transform.translation
        self.t = np.array([v.x, v.y, v.z])
        return True

    def on_depth(self, msg):
        self.last_depth = time.monotonic()
        now = self.last_depth
        if now - self.last_proc < self.min_period:  # rate_hz siniri
            return
        self.last_proc = now
        if self.K is None:
            return
        if self.R is None and not self.lookup(msg.header.frame_id):
            return

        h, w = msg.height, msg.width
        d = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, msg.step).view(np.uint16)[:, :w]
        s = self.step
        d = d[::s, ::s].astype(np.float32) * 0.001
        fx, fy, cx, cy = self.K
        v, u = np.mgrid[0:h:s, 0:w:s]
        ok = (d > self.range_min) & (d < self.range_max + 2.0)
        z = d[ok]
        pts = np.stack([(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z], axis=1)
        P = pts @ self.R.T + self.t                      # base_link
        x, y, zz = P[:, 0], P[:, 1], P[:, 2]

        xmin, xmax, ymin, ymax = self.body
        outside = ~((x > xmin) & (x < xmax) & (y > ymin) & (y < ymax))
        x, y, zz, z = x[outside], y[outside], zz[outside], z[outside]
        r = np.hypot(x, y)
        ang = np.arctan2(y, x)
        idx = ((ang + math.pi) / (2 * math.pi) * self.nbins).astype(np.int32) % self.nbins

        seen = np.zeros(self.nbins, bool)
        seen[idx[r <= self.range_max]] = True

        if self.gfit:
            self.fit_ground(x, y, zz)
        a, b, c = self.plane
        hgt = zz - (a + b * x + c * y)
        ob = (hgt >= self.obst_min_h) & (hgt <= self.obst_max_h) & (r >= self.range_min) & (r <= self.range_max)
        ghost = np.zeros(self.nbins, bool)
        close = ob & (z < self.ghost_depth)
        if close.any():
            low = np.full(self.nbins, np.inf)
            np.minimum.at(low, idx[close], hgt[close])
            # komsu dilimlerle (+-3 = 1.5 derece) birlikte bak: cismin kenari tek basina havada gorunmesin
            low = np.min([np.roll(low, k) for k in range(-3, 4)], axis=0)
            ghost[idx[close]] = True
            ghost &= low > self.ghost_floor
            ob &= ~(close & ghost[idx])
        tum, ob = ob, self.sahte_ele(ob, hgt, r, idx)
        ele = self.bin_ranges(tum, idx, r) if ob is not tum else None
        ranges = self.bin_ranges(ob, idx, r)
        if ele is not None:                                  # elenen nokta kalandan yakinsa o yon bilinmiyor
            ghost |= np.isfinite(ele) & (ele < ranges - 0.3)
            self.elenen = int((np.isfinite(ele) & (ele < ranges - 0.3)).sum())
        if self.conf_n > 0:
            sus = self.suspect(ob, hgt, r, idx)
            if sus.any():
                solid = self.bin_ranges(ob & ~sus, idx, r)
                full, ranges = ranges, self.confirm(ranges, solid)
                if self.float_move > 0 and self.flo.any():
                    ranges = self.float_check(ranges, self.bin_ranges(ob & ~self.flo, idx, r), solid, self.pose_now())
            else:
                full = ranges
                self.confirm(ranges, ranges)
            self.key_add(full, self.pose_now())
        ranges[~seen | (ghost & np.isinf(ranges))] = np.nan
        ranges = self.temporal(ranges, msg.header.stamp)
        if self.far_n > 0:
            ranges = self.far_confirm(ranges, self.pose_now())
        if self.asili_sn > 0:
            ranges = self.asili_koru(ranges, tum, hgt, r, idx, self.pose_now(), self.saniye())

        sc = LaserScan()
        sc.header.stamp = msg.header.stamp
        sc.header.frame_id = self.base_frame
        sc.angle_min = -math.pi
        sc.angle_increment = 2 * math.pi / self.nbins
        sc.angle_max = sc.angle_min + sc.angle_increment * (self.nbins - 1)
        sc.range_min = float(self.range_min)
        sc.range_max = float(self.range_max)
        sc.ranges = ranges.tolist()
        self.pub.publish(sc)

        fin = ranges[np.isfinite(ranges)]
        gnd = np.abs(hgt) < 0.05
        self.stats = {
            'en_yakin_m': round(float(fin.min()), 2) if fin.size else None,
            'gorulen_derece': int(seen.sum()),
            'zemin_orani': round(float(gnd.mean()), 3) if gnd.size else 0.0,
            'zemin_medyan_z': round(float(np.median(zz[gnd])), 3) if gnd.any() else None,
            'zemin_egim_deg': round(math.degrees(math.atan(self.plane[1])), 1),
            'zemin_yanal_deg': round(math.degrees(math.atan(self.plane[2])), 1),
            'zemin_bulundu': self.plane_ok,
            'sahte_dilim': int(ghost.sum()),
            'elenen_dilim': getattr(self, 'elenen', 0),
            'supheli_dilim': getattr(self, 'sus_count', 0),
        }

    def sahte_ele(self, ob, hgt, r, idx):
        """Havada kalan yuksek seridi (gokyuzu) ve uzaktaki alcak bandi (yolun kendisi) engel noktalarindan cikarir."""
        out = ob
        if self.yuksek_h > 0:
            out = out & (hgt <= self.yuksek_h)
        if self.uzak_m > 0:
            uz = ob & (r > self.uzak_m)
            if uz.any():
                ust = np.full(self.nbins, -np.inf)
                np.maximum.at(ust, idx[uz], hgt[uz])
                ust = np.max([np.roll(ust, k) for k in (-1, 0, 1)], axis=0)
                out = out & ~(uz & (ust[idx] < self.uzak_alcak_h))
        return out

    def bin_ranges(self, ob, idx, r):
        """Dilim basina saglam yakin mesafe (dusuk yuzdelik, mesafeyle olceklenen en az nokta)."""
        ranges = np.full(self.nbins, np.inf, np.float32)
        if ob.any():
            oi, orr = idx[ob], r[ob]
            o = np.lexsort((orr, oi))                       # dilime, sonra mesafeye gore
            oi, orr = oi[o], orr[o]
            cnt = np.bincount(oi, minlength=self.nbins)
            start = np.concatenate(([0], np.cumsum(cnt)[:-1]))
            has = cnt > 0
            k = start + np.floor((cnt - 1) * self.pct / 100.0).astype(np.int64)
            ranges[has] = orr[k[has]]
            # gurultu esigi: mesafeyle olceklenen en az nokta sayisi
            need = np.clip(np.ceil(self.hits_1m / np.maximum(ranges, 0.3) ** 2), self.min_hits, 40)
            ranges[has & (cnt < need)] = np.inf
        return ranges

    def suspect(self, ob, hgt, r, idx):
        """Dogrulama isteyen noktalar: alti bos ince serit + gorusu kaplayan alcak bant."""
        if not ob.any():
            return ob
        rc = np.minimum((r / 0.25).astype(np.int32), 63)

        def count(m):
            return np.bincount(idx[m] * 64 + rc[m], minlength=self.nbins * 64).reshape(self.nbins, 64)

        def spread(g, nb, nr):                               # komsu dilim / mesafe hucreleri toplami
            g = sum(np.roll(g, k, axis=0) for k in range(-nb, nb + 1))
            q = np.pad(g, ((0, 0), (nr, nr)))
            return sum(q[:, nr + k:nr + k + 64] for k in range(-nr, nr + 1))
        high = ob & (hgt > self.float_h)
        low = ob & ~high
        cols = max(self.K[0] / self.step * 2 * math.pi / self.nbins, 1.0)   # dilim basina piksel sutunu
        sus = high & (spread(count(low), 3, 2)[idx, rc] < 3) & \
            (spread(count(high), 0, 1)[idx, rc] < self.float_rows * cols)
        self.flo = sus.copy()
        # Alcak bant: bu dilimde ayni mesafede band_h ustunde hic nokta yok
        flat = ob & (hgt < self.band_h)
        flat &= spread(count(ob & (hgt >= self.band_h)), 1, 2)[idx, rc] == 0
        if np.count_nonzero(np.bincount(idx[flat], minlength=self.nbins)) >= self.band_bins:
            sus |= flat
        return sus

    def confirm(self, full, solid):
        """Supheli dilimler odom'da yerinde kaliyorsa engel; degilse kesin noktalarin mesafesi kullanilir."""
        q = np.flatnonzero(np.isfinite(full) & (full < solid - 0.3))
        pose = self.pose_now()
        if pose is None:                                     # konum yoksa guvenli taraf: hepsi engel
            return full
        a = -math.pi + (q + 0.5) * 2 * math.pi / self.nbins + pose[2]
        pts = np.stack([pose[0] + full[q] * np.cos(a), pose[1] + full[q] * np.sin(a)], 1)
        out = full.copy()
        if q.size:
            n = np.zeros(q.size, np.int32)
            for h in self.sus_hist:
                if len(h):
                    n += np.hypot(pts[:, None, 0] - h[None, :, 0], pts[:, None, 1] - h[None, :, 1]).min(1) < self.conf_tol
            bad = q[n < self.conf_k]
            out[bad] = solid[bad]
            self.sus_count = int(bad.size)
        else:
            self.sus_count = 0
        # gecmise butun engeller girer: once kesin gorulup sonra supheliye dusen gercek cisim hemen taninsin
        b = np.flatnonzero(np.isfinite(full))
        a = -math.pi + (b + 0.5) * 2 * math.pi / self.nbins + pose[2]
        self.sus_hist.append(np.stack([pose[0] + full[b] * np.cos(a), pose[1] + full[b] * np.sin(a)], 1))
        self.sus_hist = self.sus_hist[-self.conf_n:]
        return out

    def to_odom(self, ranges, b, pose):
        a = -math.pi + (b + 0.5) * 2 * math.pi / self.nbins + pose[2]
        return np.stack([pose[0] + ranges[b] * np.cos(a), pose[1] + ranges[b] * np.sin(a)], 1)

    def key_add(self, full, pose):
        if pose is None or (self.key_hist and math.hypot(pose[0] - self.key_hist[-1][0], pose[1] - self.key_hist[-1][1]) < 0.1):
            return
        self.key_hist = (self.key_hist + [(pose[0], pose[1], self.to_odom(full, np.flatnonzero(np.isfinite(full)), pose))])[-20:]

    def float_check(self, ranges, nofloat, solid, pose):
        """Havada duran serit: baska bir konumdan da ayni yerde gorulmediyse kesin noktalarin mesafesi kullanilir."""
        q = np.flatnonzero(np.isfinite(ranges) & (ranges < nofloat - 0.3) & (ranges > self.float_near))
        if pose is None or not q.size:
            return ranges
        pts = self.to_odom(ranges, q, pose)
        ok = np.zeros(q.size, bool)
        for x, y, h in self.key_hist:
            if len(h) and math.hypot(pose[0] - x, pose[1] - y) >= self.float_move:
                ok |= ((pts[:, None] - h[None]) ** 2).sum(2).min(1) < self.conf_tol ** 2
        out = ranges.copy()
        out[q[~ok]] = solid[q[~ok]]
        self.sus_count = getattr(self, 'sus_count', 0) + int((~ok).sum())
        return out

    def far_confirm(self, ranges, pose):
        """near_m otesinde yeterince tekrar gorulmeyen nokta: ne engel yazilir ne de orasi temizlenir."""
        if pose is None:                                     # konum yoksa guvenli taraf: hepsi engel
            return ranges
        b = np.flatnonzero(np.isfinite(ranges))
        a = -math.pi + b * 2 * math.pi / self.nbins + pose[2]
        pts = np.stack([pose[0] + ranges[b] * np.cos(a), pose[1] + ranges[b] * np.sin(a)], 1)
        self.far_hist = (self.far_hist + [pts])[-self.far_n:]
        far = ranges[b] > self.near_m
        if not far.any():
            return ranges
        n = np.zeros(int(far.sum()), np.int32)
        for h in self.far_hist:
            if len(h):
                n += ((pts[far][:, None] - h[None]) ** 2).sum(2).min(1) < self.far_tol ** 2
        out = ranges.copy()
        out[b[far][n < self.far_k]] = np.nan
        return out

    def saniye(self):
        return time.monotonic()

    def asili_koru(self, ranges, ob, hgt, r, idx, pose, t):
        """Yakin zamanda asili engel gorulen yer simdi bos cikiyorsa: bilinmiyor (NaN), haritadan silinmesin."""
        if pose is None:
            return ranges
        inc = 2 * math.pi / self.nbins
        m = ob & (np.abs(r - ranges[idx]) < 0.3)             # inf/NaN dilimler kendiliginden elenir
        low = np.full(self.nbins, np.inf)
        np.minimum.at(low, idx[m], hgt[m])
        b = np.flatnonzero(np.isfinite(low) & (low > self.asili_h))
        yakin = ranges < 2.5                                 # yakindaki engel hic gizlenmez (engel_fren ayni taramayi kullanir)
        for i, j in set(map(tuple, np.floor(self.to_odom(ranges, b, pose) / 0.2).astype(int).tolist())):
            h = self.asili.get((i, j))
            if h is None:
                self.asili[(i, j)] = [1, t]
            elif t - h[1] >= 0.3 or h[0] >= self.asili_k:
                self.asili[(i, j)] = [h[0] + 1, t]
        self.asili = {k: h for k, h in self.asili.items() if t - h[1] < (self.asili_sn if h[0] >= self.asili_k else 5.0)}
        K = [k for k, h in self.asili.items() if h[0] >= self.asili_k]
        if not K:
            return ranges
        q = (np.array(K) + 0.5) * 0.2 - np.array(pose[:2])
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x, y = c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]
        xmin, xmax, ymin, ymax = self.body
        for k, u, v in zip(K, x, y):
            if xmin < u < xmax and ymin < v < ymax:          # arac orada: engel yok
                del self.asili[k]
                continue
            d = math.hypot(u, v)
            if d > self.range_max:
                continue
            g = math.atan(0.14 / d) / inc                    # hucrenin yari kosegeni kac dilim
            a = (math.atan2(v, u) + math.pi) / inc - 0.5
            n = np.arange(math.floor(a - g), math.ceil(a + g) + 1) % self.nbins
            ranges[n[(ranges[n] > d + 0.3) & ~yakin[n]]] = np.nan    # bos ya da arkasinda (yansima)
        return ranges

    def pose_now(self):
        try:
            tr = self.tf_buf.lookup_transform(self.odom_frame, self.base_frame, rclpy.time.Time()).transform
        except Exception:
            return None
        q = tr.rotation
        return (tr.translation.x, tr.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def fit_ground(self, x, y, z):
        """RANSAC zemin duzlemi; kabul edilmezse varsayilana (duz, ground_z) yavasca doner."""
        nominal = np.array([self.ground_z, 0.0, 0.0])
        cand = (x > self.g_xmin) & (x < self.g_xmax) & (np.abs(y) < 2.5) & \
               (np.abs(z - self.ground_z) < self.g_anchor_tol + self.g_slope * x)
        idx = np.flatnonzero(cand)
        best = None
        if idx.size >= 300:
            if idx.size > 3000:
                idx = self.rng.choice(idx, 3000, replace=False)
            X, Y, Z = x[idx], y[idx], z[idx]
            A = np.stack([np.ones_like(X), X, Y], 1).astype(np.float64)
            tri = self.rng.integers(0, idx.size, size=(48, 3))
            M, v = A[tri], Z[tri].astype(np.float64)
            det = np.abs(np.linalg.det(M))
            ok = det > 1e-3
            if ok.any():
                sol = np.linalg.solve(M[ok], v[ok][..., None])[..., 0]       # (k, 3)
                anchor = sol[:, 0] + sol[:, 1] * self.g_anchor_x
                sane = (np.abs(sol[:, 1]) < self.g_slope) & (np.abs(sol[:, 2]) < self.g_slope) & \
                       (np.abs(anchor - self.ground_z) < self.g_anchor_tol)
                if sane.any():
                    sol = sol[sane]
                    inl = np.abs(A @ sol.T - Z[:, None]) < 0.04             # (n, k)
                    k = int(inl.sum(0).argmax())
                    m = inl[:, k]
                    if m.sum() >= max(200, 0.25 * idx.size):
                        ref, *_ = np.linalg.lstsq(A[m], Z[m].astype(np.float64), rcond=None)
                        if abs(ref[1]) < self.g_slope and abs(ref[2]) < self.g_slope and \
                                abs(ref[0] + ref[1] * self.g_anchor_x - self.ground_z) < self.g_anchor_tol:
                            best = ref
        self.plane_ok = best is not None
        if best is not None:
            self.plane = 0.7 * self.plane + 0.3 * best
        else:
            self.plane = 0.9 * self.plane + 0.1 * nominal

    def yaw_now(self, stamp):
        try:
            tr = self.tf_buf.lookup_transform(self.odom_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        q = tr.transform.rotation
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def temporal(self, cur, stamp):
        """near_m otesinde son 3 taramanin medyani (donus telafili). Yakin engel aninda gecer."""
        yaw = self.yaw_now(stamp)
        self.hist.append((yaw, cur.copy()))
        self.hist = self.hist[-3:]
        if len(self.hist) < 3:
            return cur
        inc = 2 * math.pi / self.nbins
        H = []
        for y, r in self.hist:
            if y is not None and yaw is not None:
                # eski taramayi simdiki base_link acisina kaydir
                sh = int(round(math.atan2(math.sin(y - yaw), math.cos(y - yaw)) / inc))
                r = np.roll(r, sh)
            H.append(np.where(np.isfinite(r), r, np.inf))
        H = np.sort(np.stack(H), axis=0)
        nf = np.isfinite(H).sum(0)
        med = np.where(nf == 3, H[1], 0.5 * (H[0] + H[1]))  # inf'ler sona siralanir
        out = np.where(nf >= 2, med, np.inf).astype(np.float32)
        near = np.isfinite(cur) & (cur < self.near_m)
        out[near] = np.minimum(out[near], cur[near])
        out[np.isnan(cur)] = np.nan
        return out

    def watchdog(self):
        if time.monotonic() - self.last_depth > self.stale_timeout:
            self.stop_pub.publish(Twist())  # sifir: Nav2'yi bastirir
            self.stats['durum'] = 'ALGI_YOK'
        else:
            self.stats['durum'] = 'OK'

    def publish_stats(self):
        import json
        self.stat_pub.publish(String(data=json.dumps(self.stats)))


def main():
    rclpy.init()
    n = OakScan()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
