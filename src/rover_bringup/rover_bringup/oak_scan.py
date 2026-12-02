"""OAK derinliginden engel taramasi (LaserScan) + algi kaybi korumasi.

/oak/stereo/image_raw (16UC1, mm) + camera_info -> base_link'te noktalar ->
zeminden yukseklik bandindaki noktalar engel -> 1 derecelik dilimlerde en yakin
mesafe -> /oak/scan (frame base_link).

Kamera dilimi gorduyse ama engel yoksa menzil = inf (Nav2 orayi temizler);
gormedigi dilimler NaN (bilgi yok, temizlenmez).

Derinlik 'stale_timeout' saniyedir gelmiyorsa /cmd_vel_algi'ya sifir hiz basar.
twist_mux'ta Nav2'nin ustunde, joystick/telefonun altinda: kamera susarsa otonom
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
        self.range_min = p('range_min', 0.2).value
        self.range_max = p('range_max', 6.0).value
        self.step = int(p('pixel_step', 2).value)
        self.min_hits = int(p('min_hits', 3).value)          # dilimde bu kadar nokta yoksa gurultu
        # Govde filtresi: base_link'te bu kutunun icindeki noktalar yok sayilir
        self.body = p('body_box', [-0.45, 0.45, -0.30, 0.30]).value  # xmin xmax ymin ymax
        self.stale_timeout = p('stale_timeout', 1.0).value
        self.nbins = 360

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
        if now - self.last_proc < 0.09:  # en fazla ~10 Hz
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
        x, y, zz = x[outside], y[outside], zz[outside]
        r = np.hypot(x, y)
        ang = np.arctan2(y, x)
        idx = ((ang + math.pi) / (2 * math.pi) * self.nbins).astype(np.int32) % self.nbins

        seen = np.zeros(self.nbins, bool)
        seen[idx[r <= self.range_max]] = True

        hgt = zz - self.ground_z
        ob = (hgt >= self.obst_min_h) & (hgt <= self.obst_max_h) & (r >= self.range_min) & (r <= self.range_max)
        ranges = np.full(self.nbins, np.inf, np.float32)
        if ob.any():
            oi, orr = idx[ob], r[ob]
            # gurultu: dilimde min_hits'ten az engel noktasi varsa yok say
            cnt = np.bincount(oi, minlength=self.nbins)
            np.minimum.at(ranges, oi, orr)
            ranges[cnt < self.min_hits] = np.inf
        ranges[~seen] = np.nan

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
        }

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
