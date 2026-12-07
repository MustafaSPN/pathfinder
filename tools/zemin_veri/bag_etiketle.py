"""OAK kaydindan zemin modeli egitim verisi: RGB kare + derinlikten otomatik etiket.

Pi'deki ros2_humble konteynerinde calisir (rosbag2_py gerekir):
  python3 bag_etiketle.py <bag_dizini> <cikti_dizini> [--aralik 0.5] [--onek oak]

Etiket (telefon_goz egitim bicimi, RGB ile ayni boyut, PNG):
  1   = gidilebilir zemin  (zemin duzlemine 'zemin_tol' kadar yakin)
  0   = engel / zemin degil (duzlemin 'engel_h' ustunde)
  255 = bilinmiyor (derinlik yok, arada kalan yukseklik, menzil disi) -> egitimde yok sayilir

Zemin duzlemi her karede derinlikten RANSAC ile bulunur; kamera acisi / sehpa / egim
hatalari etiketi bozmaz. Duzlem bulunamayan kare atlanir.
Cikti: kareler/*.jpg, etiketler/*.png, kontrol/*.jpg (etiket bindirmeli), ozet.json
"""
import argparse
import json
import math
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

RGB_T = '/oak/rgb/image_raw/compressed'
DEP_T = '/oak/stereo/image_raw'
RGB_I = '/oak/rgb/camera_info'
DEP_I = '/oak/stereo/camera_info'


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class StatikTF:
    """tf_static agaci: herhangi iki cerceve arasi 4x4 donusum."""

    def __init__(self):
        self.ebeveyn = {}  # cocuk -> (ebeveyn, T ebeveyn<-cocuk)

    def ekle(self, msg):
        for t in msg.transforms:
            T = np.eye(4)
            T[:3, :3] = quat_mat(t.transform.rotation)
            v = t.transform.translation
            T[:3, 3] = [v.x, v.y, v.z]
            self.ebeveyn[t.child_frame_id] = (t.header.frame_id, T)

    def koke(self, f):
        T = np.eye(4)
        while f in self.ebeveyn:
            p, Tp = self.ebeveyn[f]
            T = Tp @ T
            f = p
        return f, T

    def T(self, hedef, kaynak):
        """hedef <- kaynak"""
        k1, A = self.koke(kaynak)
        k2, B = self.koke(hedef)
        if k1 != k2:
            raise KeyError(f'{hedef} ve {kaynak} ayni agacta degil ({k1} / {k2})')
        return np.linalg.inv(B) @ A


def ransac_zemin(P, iter_=150, tol=0.03, rng=np.random.default_rng(0)):
    """P: base_link noktalari (N,3). Yaklasik yatay duzlem: n.p + d = 0, n yukari."""
    if len(P) < 200:
        return None
    best, best_n = None, 0
    for _ in range(iter_):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        nn = np.linalg.norm(n)
        if nn < 1e-6:
            continue
        n = n / nn
        if n[2] < 0:
            n = -n
        if n[2] < math.cos(math.radians(20)):  # 20 dereceden dik duzlem zemin degil
            continue
        d = -n @ s[0]
        k = np.abs(P @ n + d) < tol
        c = int(k.sum())
        if c > best_n:
            best_n, best = c, (n, d, k)
    if best is None or best_n < 150:
        return None
    n, d, k = best
    # icerideki noktalara en kucuk kareler ile incelt
    Q = P[k]
    A = np.c_[Q[:, 0], Q[:, 1], np.ones(len(Q))]
    a, b, c = np.linalg.lstsq(A, Q[:, 2], rcond=None)[0]  # z = a x + b y + c
    n = np.array([-a, -b, 1.0])
    s = np.linalg.norm(n)
    return n / s, -c / s, best_n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('cikti')
    ap.add_argument('--aralik', type=float, default=0.5, help='kareler arasi en az saniye')
    ap.add_argument('--onek', default='oak')
    ap.add_argument('--menzil', type=float, default=5.0, help='bu mesafenin otesi etiketlenmez (m)')
    ap.add_argument('--zemin-tol', type=float, default=0.04, help='zemin: duzleme uzaklik < tol + 0.01*r')
    ap.add_argument('--engel-h', type=float, default=0.10, help='engel: duzlemin bu kadar ustu')
    ap.add_argument('--taban', default='base_link')
    a = ap.parse_args()

    out = Path(a.cikti)
    for d in ('kareler', 'etiketler', 'kontrol'):
        (out / d).mkdir(parents=True, exist_ok=True)
    ad_kok = Path(a.bag.rstrip('/')).parent.name or 'kayit'

    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tipler = {t.name: t.type for t in rd.get_all_topics_and_types()}
    for t in (RGB_T, DEP_T, RGB_I, DEP_I):
        if t not in tipler:
            raise SystemExit(f'kayitta {t} yok (derinlik kaydi acik miydi?)')

    tf = StatikTF()
    rgb_K = dep_K = None
    rgb_f = dep_f = None
    deps = deque(maxlen=12)  # (zaman, derinlik dizisi); RGB kayitta derinlikten once gelebilir
    bekleyen = deque(maxlen=12)
    son_kayit = -1e9
    sayac = {'kare': 0, 'atlanan_duzlem': 0, 'atlanan_eslesme': 0}
    oranlar = []

    while rd.has_next():
        topic, data, t_ns = rd.read_next()
        if topic not in (RGB_T, DEP_T, RGB_I, DEP_I, '/tf_static'):
            continue
        msg = deserialize_message(data, get_message(tipler[topic]))
        if topic == '/tf_static':
            tf.ekle(msg)
        elif topic == RGB_I and rgb_K is None:
            rgb_K, rgb_f = np.array(msg.k).reshape(3, 3), msg.header.frame_id
        elif topic == DEP_I and dep_K is None:
            dep_K, dep_f = np.array(msg.k).reshape(3, 3), msg.header.frame_id
        elif topic == DEP_T:
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            d = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step).view(np.uint16)[:, :msg.width]
            deps.append((ts, d.copy()))
            dep_f = msg.header.frame_id
        elif topic == RGB_T:
            ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if ts - son_kayit >= a.aralik and rgb_K is not None:
                bekleyen.append((ts, msg))
        # bekleyen RGB'leri derinlikle esle
        while bekleyen and deps and dep_K is not None:
            ts, msg = bekleyen[0]
            fark = [abs(ts - dt) for dt, _ in deps]
            i = int(np.argmin(fark))
            if fark[i] > 0.02:
                if deps[-1][0] > ts + 0.2:      # esi artik gelmez
                    bekleyen.popleft()
                    sayac['atlanan_eslesme'] += 1
                    continue
                break                            # derinlik henuz gelmedi
            bekleyen.popleft()
            if ts - son_kayit < a.aralik:
                continue
            son_dep = deps[i]
            try:
                T_bd = tf.T(a.taban, dep_f)          # base <- derinlik
                T_rd = tf.T(msg.header.frame_id, dep_f)  # rgb <- derinlik
            except KeyError as e:
                raise SystemExit(f'TF eksik: {e}')
            bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            H, W = bgr.shape[:2]

            d = son_dep[1].astype(np.float32) * 0.001
            v, u = np.nonzero((d > 0.2) & (d < a.menzil + 1.0))
            z = d[v, u]
            fx, fy, cx, cy = dep_K[0, 0], dep_K[1, 1], dep_K[0, 2], dep_K[1, 2]
            Pd = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z, np.ones_like(z)], 1)
            Pb = (Pd @ T_bd.T)[:, :3]
            r = np.hypot(Pb[:, 0], Pb[:, 1])
            yakin = r < a.menzil
            Pd, Pb, r = Pd[yakin], Pb[yakin], r[yakin]

            # zemin adaylari: tabana yakin yukseklik (genis bant, RANSAC incelter)
            aday = np.abs(Pb[:, 2] - np.median(Pb[:, 2][Pb[:, 2] < np.percentile(Pb[:, 2], 30)])) < 0.25
            sonuc = ransac_zemin(Pb[aday][:: max(1, aday.sum() // 4000)])
            if sonuc is None:
                sayac['atlanan_duzlem'] += 1
                continue
            n, dd, _ = sonuc
            h = Pb @ n + dd                          # duzlemden yukseklik (m)
            et_nokta = np.full(len(h), 255, np.uint8)
            et_nokta[np.abs(h) < a.zemin_tol + 0.01 * r] = 1
            et_nokta[h > a.engel_h] = 0
            et_nokta[h < -0.15] = 255                 # duzlemin cok alti: cukur/yansima, belirsiz

            # RGB'ye izdusum
            Pr = (Pd @ T_rd.T)[:, :3]
            on = Pr[:, 2] > 0.1
            Pr, etn = Pr[on], et_nokta[on]
            pu = (rgb_K[0, 0] * Pr[:, 0] / Pr[:, 2] + rgb_K[0, 2]).astype(np.int32)
            pv = (rgb_K[1, 1] * Pr[:, 1] / Pr[:, 2] + rgb_K[1, 2]).astype(np.int32)
            ic = (pu >= 0) & (pu < W) & (pv >= 0) & (pv < H)
            pu, pv, etn, zr = pu[ic], pv[ic], etn[ic], Pr[ic, 2]
            # yakin nokta uzagi ortsun: uzaktan yakina sirala, son yazan kazanir
            o = np.argsort(-zr)
            pu, pv, etn = pu[o], pv[o], etn[o]
            et = np.full((H, W), 255, np.uint8)
            say = np.zeros((H, W), np.uint8)
            for dy in (0, 1):                         # derinlik RGB'nin yarisi: 2x2 serp
                for dx in (0, 1):
                    uu, vv = np.clip(pu + dx, 0, W - 1), np.clip(pv + dy, 0, H - 1)
                    et[vv, uu] = etn
                    say[vv, uu] = 1
            # kucuk delikleri kapat (sadece etiketli komsulardan), sinirlari 255 yap
            for k in (0, 1):
                m = (et == k).astype(np.uint8)
                m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
                et[(m == 1) & (et == 255)] = k
            sinir = cv2.dilate((et == 0).astype(np.uint8), np.ones((5, 5), np.uint8)) & \
                cv2.dilate((et == 1).astype(np.uint8), np.ones((5, 5), np.uint8))
            et[sinir == 1] = 255

            etiketli = et != 255
            if etiketli.mean() < 0.15:
                sayac['atlanan_duzlem'] += 1
                continue
            ad = f'{a.onek}_{ad_kok}_{sayac["kare"]:06d}'
            cv2.imwrite(str(out / 'kareler' / f'{ad}.jpg'), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
            cv2.imwrite(str(out / 'etiketler' / f'{ad}.png'), et)
            ov = bgr.copy()
            ov[et == 1] = (0.5 * ov[et == 1] + [0, 110, 0]).astype(np.uint8)
            ov[et == 0] = (0.5 * ov[et == 0] + [0, 0, 120]).astype(np.uint8)
            cv2.imwrite(str(out / 'kontrol' / f'{ad}.jpg'), ov)
            oranlar.append([float(etiketli.mean()), float((et == 1).mean()), float((et == 0).mean())])
            sayac['kare'] += 1
            son_kayit = ts

    o = np.array(oranlar) if oranlar else np.zeros((1, 3))
    ozet = {**sayac, 'etiketli_oran': round(float(o[:, 0].mean()), 3),
            'zemin_oran': round(float(o[:, 1].mean()), 3), 'engel_oran': round(float(o[:, 2].mean()), 3)}
    (out / 'ozet.json').write_text(json.dumps(ozet, indent=2))
    print(json.dumps(ozet))


if __name__ == '__main__':
    main()
