"""OAK derinligini RGB kamerasinin cozunurlugune ve cercevesine tasir -> RTAB-Map icin rgb + kayitli derinlik.
Yayin: /reg/rgb (bgr8), /reg/depth (16UC1, mm), /reg/camera_info, hepsi ayni zaman damgasiyla.
max_hz (varsayilan 3): RTAB-Map saniyede 2 kare isledigi icin 15 Hz'in hepsini cevirmeye gerek yok (CPU)."""
import array
import collections
import cv2
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformListener


def qm(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def hizli(a):
    # rclpy'de bytes atamak eleman eleman denetlenir (768 KB icin ~180 ms); array.array dogrudan gecer (~3 ms)
    b = array.array('B')
    b.frombytes(np.ascontiguousarray(a).tobytes())
    return b


class H(Node):
    def __init__(self):
        super().__init__('derinlik_hizala')
        self.tb = Buffer(); self.tl = TransformListener(self.tb, self)
        self.rinfo = self.dinfo = None; self.T = None
        self.rgb = collections.deque(maxlen=10); self.dep = collections.deque(maxlen=10)
        q = qos_profile_sensor_data
        self.create_subscription(CameraInfo, '/oak/rgb/camera_info', lambda m: setattr(self, 'rinfo', m), q)
        self.create_subscription(CameraInfo, '/oak/stereo/camera_info', lambda m: setattr(self, 'dinfo', m), q)
        self.create_subscription(CompressedImage, '/oak/rgb/image_raw/compressed', self.on_rgb, q)
        self.create_subscription(Image, '/oak/stereo/image_raw', self.on_dep, q)
        self.p_rgb = self.create_publisher(Image, '/reg/rgb', 10)
        self.p_dep = self.create_publisher(Image, '/reg/depth', 10)
        self.p_inf = self.create_publisher(CameraInfo, '/reg/camera_info', 10)
        self.n = 0
        self.max_hz = float(self.declare_parameter('max_hz', 3.0).value)
        self.son = 0.0
        self.ayni = None

    @staticmethod
    def st(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_rgb(self, m):
        self.rgb.append(m); self.match()

    def on_dep(self, m):
        self.dep.append(m); self.match()

    def match(self):
        if self.rinfo is None or self.dinfo is None:
            return
        while self.rgb and self.dep:
            r, d = self.rgb[0], self.dep[0]
            dt = self.st(r) - self.st(d)
            if abs(dt) < 0.02:
                self.rgb.popleft(); self.dep.popleft(); self.emit(r, d)
            elif dt < 0:
                self.rgb.popleft()
            else:
                self.dep.popleft()

    def emit(self, r, d):
        if self.max_hz > 0 and self.st(r) - self.son < 1.0 / self.max_hz:
            return
        self.son = self.st(r)
        if self.T is None:
            try:
                tr = self.tb.lookup_transform(self.rinfo.header.frame_id, d.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            self.T = (qm(tr.transform.rotation), np.array([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z]))
            self.get_logger().info(f'{d.header.frame_id} -> {self.rinfo.header.frame_id} t={self.T[1]}')
        R, t = self.T
        Draw = np.frombuffer(d.data, np.uint8).reshape(d.height, d.step).view(np.uint16)[:, :d.width]
        if self.ayni is None:
            kd, kr = self.dinfo.k, self.rinfo.k
            sx, sy = self.rinfo.width / d.width, self.rinfo.height / d.height
            self.ayni = bool(np.allclose(R, np.eye(3), atol=1e-4) and np.allclose(t, 0, atol=1e-4)
                             and abs(kd[0] * sx - kr[0]) < 1.0 and abs(kd[2] * sx - kr[2]) < 2.0
                             and abs(kd[4] * sy - kr[4]) < 1.0 and abs(kd[5] * sy - kr[5]) < 2.0)
            self.get_logger().info(f'derinlik RGB ile ayni cercevede: {self.ayni} (yalniz buyutme)')
        if self.ayni:
            # surucu derinligi zaten RGB'ye hizali veriyor: en yakin komsu buyutme yeterli (ucuz)
            self.publish(r, cv2.resize(Draw, (self.rinfo.width, self.rinfo.height), interpolation=cv2.INTER_NEAREST))
            return
        D = Draw.astype(np.float32) * 0.001
        k = self.dinfo.k; fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        v, u = np.nonzero((D > 0.2) & (D < 8.0)); z = D[v, u]
        P = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], 1) @ R.T + t
        K = self.rinfo.k; W, Hh = self.rinfo.width, self.rinfo.height
        P = P[P[:, 2] > 0.1]
        # RGB'nin yarim cozunurlugunde (derinlikle ayni nokta yogunlugu) tek geciste z-tamponu, sonra 2x buyut
        s = max(1, int(round(W / d.width)))
        w2, h2 = W // s, Hh // s
        iu = ((K[0] * P[:, 0] / P[:, 2] + K[2]) / s).astype(np.int32)
        iv = ((K[4] * P[:, 1] / P[:, 2] + K[5]) / s).astype(np.int32)
        g = (iu >= 0) & (iu < w2) & (iv >= 0) & (iv < h2)
        iu, iv, z = iu[g], iv[g], P[g, 2]
        o = np.argsort(-z)  # uzaktan yakina: ayni piksele son yazilan (en yakin) kalir
        small = np.zeros((h2, w2), np.float32)
        small[iv[o], iu[o]] = z[o]
        out = cv2.resize(small, (W, Hh), interpolation=cv2.INTER_NEAREST)
        self.publish(r, (out * 1000).astype(np.uint16))

    def publish(self, r, dep):
        Hh, W = dep.shape
        dm = Image(); dm.header = r.header; dm.header.frame_id = self.rinfo.header.frame_id
        dm.height, dm.width, dm.encoding, dm.step = Hh, W, '16UC1', W * 2
        dm.data = hizli(dep)
        img = cv2.imdecode(np.frombuffer(r.data, np.uint8), cv2.IMREAD_COLOR)
        im = Image(); im.header = dm.header; im.height, im.width = img.shape[:2]; im.encoding = 'bgr8'
        im.step = im.width * 3; im.data = hizli(img)
        ci = self.rinfo; ci.header = dm.header
        self.p_rgb.publish(im); self.p_dep.publish(dm); self.p_inf.publish(ci)
        self.n += 1
        if self.n % 300 == 0:
            self.get_logger().info(f'{self.n} kare hizalandi')


def main():
    rclpy.init()
    n = H()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
