import array
import json
import math

import cv2
import numpy as np
import rclpy
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robot_localization.srv import FromLL
from std_msgs.msg import String

from rover_bringup import alan_depo, bolgeler
from rover_bringup.alan_harita import BOY, HUCRE
from rover_bringup.site_map import load_site_map


class GeoMap(Node):
    def __init__(self):
        super().__init__('geo_map')
        p = self.declare_parameter
        self.map_dir = p('map_dir', '~/ros2_ws/maps/active').value
        self.size_m = float(p('size_m', 1000.0).value)
        self.resolution = float(p('resolution', 0.5).value)
        self.off_road_cost = int(p('off_road_cost', 70).value)
        self.obstacle_cost = int(p('obstacle_cost', 90).value)
        self.reanchor_m = float(p('reanchor_m', 0.25).value)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', latched)
        self.status_pub = self.create_publisher(String, '/site_map/status', latched)
        # Girilmez bolgeler, map cercevesinde (geri kacis ve web okur): her nokta bir poz, z = bolge sirasi
        self.bolge_pub = self.create_publisher(Path, '/girilmez_bolgeler', latched)
        self.fromll = self.create_client(FromLL, '/fromLL')
        self.bolgeler, self.bolge_surum, self.bolge_map = [], None, []
        self.is_no = 0
        self.anchor = None
        self.pending = None
        self.site = None
        try:
            self.site = load_site_map(self.map_dir)
        except Exception as e:
            self.get_logger().error(f'site map could not be loaded from {self.map_dir}: {e}')
        if self.site is not None:
            self.site_grid = self.site.cost_grid(self.resolution, self.off_road_cost, self.obstacle_cost)
            self.get_logger().info(f'site map {self.site.name}: {self.site.width}x{self.site.height} px, waiting for GPS anchor')
        else:
            self.get_logger().info('no site map, publishing empty map')
        # Alan haritasi (2026-12-28): kullanicinin onayladigi, kameranin gordugu bos yerler ve duvarlar. Varsa eski
        # saha haritasinin yerine gecer; yoksa hicbir sey degismez
        self.alan, self.alan_surum, self.alan_duvar = None, '0', None
        self.kayik, self.muaf, self.arac = False, [], None
        self.alan_oku()
        self.publish_map(None)
        self.timer = self.create_timer(2.0, self.tick)
        self.create_subscription(String, '/alan/durum', self.alan_durum, latched)
        self.create_subscription(Odometry, '/odometry/global', self.on_arac, 1)
        self.create_timer(1.0, self.alan_bak)
        self.bolge_oku()
        self.create_timer(1.0, self.bolge_oku)

    def cells(self):
        return int(round(self.size_m / self.resolution))

    def publish_map(self, offset):
        n = self.cells()
        half = n * self.resolution / 2.0
        if offset is None or self.site is None:
            grid = np.zeros((n, n), np.int8)
        else:
            grid = np.full((n, n), self.off_road_cost, np.int8)
            site, west, south, res = self.site_grid
            col0 = int(round((offset[0] + west + half) / self.resolution))
            row0 = int(round((offset[1] + south + half) / self.resolution))
            h, w = site.shape
            r0, r1 = max(row0, 0), min(row0 + h, n)
            c0, c1 = max(col0, 0), min(col0 + w, n)
            if r0 < r1 and c0 < c1:
                grid[r0:r1, c0:c1] = site[r0 - row0:r1 - row0, c0 - col0:c1 - col0]
        if self.alan is not None and self.anchor:
            grid = self.alan_izgara(n)
        for c in self.bolge_map:
            self.bolge_isle(grid, c, half)
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.resolution
        msg.info.width = n
        msg.info.height = n
        msg.info.origin.position.x = -half
        msg.info.origin.position.y = -half
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', grid.tobytes())
        self.map_pub.publish(msg)
        status = {'name': self.site.name if self.site else None, 'available': self.site is not None,
                  'anchored': offset is not None and self.site is not None,
                  'offset': [round(offset[0], 2), round(offset[1], 2)] if offset else None}
        self.status_pub.publish(String(data=json.dumps(status)))

    def bolge_isle(self, grid, cokgen, half):
        """Cokgeni PAY kadar (0.2 m hucrede 0.2..0.4 m) buyuterek gecilmez (100) yapar."""
        r = max(1, int(bolgeler.PAY / self.resolution))
        hucre = np.floor((np.array(cokgen) + half) / self.resolution).astype(int)
        c0, r0 = hucre.min(axis=0) - r - 1
        c1, r1 = hucre.max(axis=0) + r + 2
        m = np.zeros((r1 - r0, c1 - c0), np.uint8)
        cv2.fillPoly(m, [(hucre - [c0, r0]).astype(np.int32)], 1)
        m = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_RECT, (2 * r + 1, 2 * r + 1)))
        n = grid.shape[0]
        a0, a1, b0, b1 = max(r0, 0), min(r1, n), max(c0, 0), min(c1, n)
        if a0 < a1 and b0 < b1:
            grid[a0:a1, b0:b1][m[a0 - r0:a1 - r0, b0 - c0:b1 - c0] > 0] = 100

    def bolge_oku(self):
        surum = bolgeler.surum()
        if surum == self.bolge_surum:
            return
        try:
            yeni = bolgeler.oku()
        except Exception as e:
            self.get_logger().error(f'girilmez bolgeler okunamadi, eldekiler geciyor: {e}', throttle_duration_sec=30.0)
            return
        self.bolgeler, self.bolge_surum = yeni, surum
        self.get_logger().info(f'girilmez bolge: {len(yeni)}')
        self.pending = None                 # suren cevirme eski listeye ait
        self.anchor = None
        self.tick()

    def noktalar(self):
        """Cevrilecek enlem/boylamlar: harita sifiri (varsa) + butun bolge noktalari."""
        n = [(self.site.lat0, self.site.lon0)] if self.site is not None else []
        a = [(self.alan.lat0, self.alan.lon0)] if self.alan is not None else []
        return n + [(p['lat'], p['lon']) for b in self.bolgeler for p in b['noktalar']] + a

    def alan_oku(self):
        v = alan_depo.surum()
        if v == self.alan_surum:
            return False
        try:
            self.alan = alan_depo.onayli()
        except Exception as e:
            self.get_logger().error(f'alan haritasi okunamadi, eldeki geciyor: {e}', throttle_duration_sec=30.0)
            return False
        self.alan_surum, self.muaf, self.alan_duvar = v, [], None
        if self.alan is not None:
            w = np.argwhere(self.alan.duvar())
            self.alan_duvar = ((w - BOY // 2 + 0.5) * HUCRE)[:, ::-1]        # (x, y), alan sifirina gore
            self.get_logger().info(f'alan haritasi okundu: {len(w)} duvar hucresi')
        return True

    def alan_izgara(self, n):
        dx, dy = self.anchor[-1]
        g = alan_depo.rota_izgarasi(self.alan, self.resolution, n, dx, dy, self.off_road_cost, self.obstacle_cost)
        if self.kayik:                      # GPS kaymis: kayitli duvarlarin yeri yanlis, kamera tek basina yeter
            g[g >= self.obstacle_cost] = 0
        half = n * self.resolution / 2.0
        for x, y in self.muaf:
            c, r = int((x + half) / self.resolution), int((y + half) / self.resolution)
            k = int(round(1.5 / self.resolution))
            b = g[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1]
            b[b >= self.obstacle_cost] = 0
        return g

    def alan_durum(self, m):
        try:
            k = json.loads(m.data).get('uyum') == 'kayik'
        except ValueError:
            return
        if k != self.kayik:
            self.kayik = k
            self.get_logger().info('alan haritasi GPS ile uyusmuyor, kayitli duvarlar cekildi' if k else 'kayitli duvarlar yeniden kullaniliyor')
            if self.alan is not None and self.anchor:
                self.publish_map(self.anchor[0] if self.site is not None else None)

    def on_arac(self, m):
        q = m.pose.pose.orientation
        self.arac = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def alan_bak(self):
        if self.alan_oku():
            self.pending, self.anchor = None, None
            self.tick()
            return
        # Arac kayitli bir duvarin icinde olamaz: konum ya da harita kaymis. O duvar parcasi kaldirilir, yoksa
        # planlayici 'baslangic gecilmez yerde' deyip hic rota cizmez
        if self.alan is None or not self.anchor or self.arac is None or self.kayik or not len(self.alan_duvar):
            return
        x, y, h = self.arac
        if any(math.hypot(x - a, y - b) < 0.5 for a, b in self.muaf):
            return
        d = self.alan_duvar + self.anchor[-1] - [x, y]
        a, b = d[:, 0] * math.cos(h) + d[:, 1] * math.sin(h), -d[:, 0] * math.sin(h) + d[:, 1] * math.cos(h)
        if ((a > -0.42) & (a < 1.02) & (np.abs(b) < 0.57)).any():
            self.muaf = self.muaf[-19:] + [(x, y)]
            self.get_logger().info('arac kayitli duvarin uzerinde gorunuyor, o duvar parcasi kaldirildi')
            self.publish_map(self.anchor[0] if self.site is not None else None)

    def tick(self):
        if self.pending is not None:
            if self.get_clock().now().nanoseconds - self.is_t < 10e9:
                return
            self.get_logger().warn('fromLL yanit vermedi, yeniden deneniyor')
            self.pending = None
        n = self.noktalar()
        if not n:
            if self.anchor is None:         # harita da bolge de yok (ya da hepsi silindi)
                self.anchor, self.bolge_map = [], []
                self.publish_map(None)
                self.bolge_yayinla()
            return
        if not self.fromll.service_is_ready():
            return
        self.is_no += 1
        self.pending = [None] * len(n)
        self.sorulan = n
        self.sor(0)

    def sor(self, i):
        """Noktalar tek tek sorulur: servis kuyrugu 10, topluca sorulunca fazlasi sessizce dusuyor."""
        self.is_t = self.get_clock().now().nanoseconds
        lat, lon = self.sorulan[i]
        req = FromLL.Request()
        req.ll_point = GeoPoint(latitude=lat, longitude=lon, altitude=0.0)
        self.fromll.call_async(req).add_done_callback(lambda f, no=self.is_no: self.on_anchor(f, i, no))

    def on_anchor(self, future, i, no):
        if no != self.is_no or self.pending is None:
            return
        try:
            q = future.result().map_point
        except Exception as e:
            self.get_logger().warn(f'fromLL failed: {e}')
            self.pending = None
            return
        if not (math.isfinite(q.x) and math.isfinite(q.y)):
            self.pending = None
            return
        self.pending[i] = (float(q.x), float(q.y))
        if i + 1 < len(self.pending):
            self.sor(i + 1)
            return
        n, self.pending = self.pending, None
        if self.anchor and len(self.anchor) == len(n) and \
                max(math.dist(a, b) for a, b in zip(self.anchor, n)) < self.reanchor_m:
            return
        self.anchor, self.muaf = n, []
        k = 1 if self.site is not None else 0
        self.bolge_map = []
        for b in self.bolgeler:
            self.bolge_map.append(n[k:k + len(b['noktalar'])])
            k += len(b['noktalar'])
        offset = n[0] if self.site is not None else None
        self.publish_map(offset)
        self.bolge_yayinla()
        if self.timer.timer_period_ns < int(15e9):
            self.timer.cancel()
            self.timer = self.create_timer(15.0, self.tick)
        if offset:
            self.get_logger().info(f'site map anchored at map ({offset[0]:.2f}, {offset[1]:.2f})')
        self.get_logger().info(f'girilmez bolge haritada: {len(self.bolge_map)}')

    def bolge_yayinla(self):
        """Haritadan sonra yayinlanir. frame 'map'; stamp yerine surum: web dosyayla karsilastirir."""
        y = Path()
        y.header.frame_id = 'map'
        t = int(self.bolge_surum or 0)
        y.header.stamp.sec, y.header.stamp.nanosec = t // 10**9, t % 10**9
        for k, c in enumerate(self.bolge_map):
            for px, py in c:
                p = PoseStamped()
                p.header.frame_id = 'map'
                p.pose.position.x, p.pose.position.y, p.pose.position.z = px, py, float(k)
                p.pose.orientation.w = 1.0
                y.poses.append(p)
        self.bolge_pub.publish(y)


def main(args=None):
    rclpy.init(args=args)
    node = GeoMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
