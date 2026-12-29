"""Alan haritasinin dosyalari: onayli harita + onay bekleyen surusler (2026-12-28). ROS kullanmaz.

~/ros2_ws/maps/alan/harita.npz        onayli harita (geo_map okur)
~/ros2_ws/maps/alan/onceki.npz        son eklemeden onceki hali (geri al)
~/ros2_ws/maps/alan/bekleyen/*.npz    onay bekleyen surusler
~/ros2_ws/maps/alan/kayit_acik        varsa surusler kaydedilir (paneldeki dugme)
"""
import math
import os
import re

import cv2
import numpy as np

from rover_bringup.alan_harita import BOY, DUVAR_GECIS, DUVAR_PUAN, HUCRE, TAVAN
from rover_bringup.hizala import kayma

KOK = os.environ.get('ALAN_HARITA', '~/ros2_ws/maps/alan')
DUNYA = 6378137.0
BOS_PUAN = -4
EN_AZ_PARCA = 3         # hucre: bundan kucuk tek tuk isaret duvar sayilmaz
UYUM, KAYIK = 0.30, 0.20


def yol(*p):
    return os.path.join(os.path.expanduser(KOK), *p)


def surum():
    try:
        return str(os.stat(yol('harita.npz')).st_mtime_ns)
    except OSError:
        return '0'


def kayit_acik():
    return os.path.exists(yol('kayit_acik'))


def kayit_ayarla(acik):
    os.makedirs(yol(), exist_ok=True)
    if acik:
        open(yol('kayit_acik'), 'w').close()
    elif kayit_acik():
        os.remove(yol('kayit_acik'))


def metre(lat, lon, lat0, lon0):
    k = math.radians(1) * DUNYA
    return (lon - lon0) * k * math.cos(math.radians(lat0)), (lat - lat0) * k


def enlem_boylam(x, y, lat0, lon0):
    k = math.radians(1) * DUNYA
    return lat0 + y / k, lon0 + x / (k * math.cos(math.radians(lat0)))


class Harita:
    """Bos (hic gorulmemis) hucrede puan 0, gorul False."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = float(lat0), float(lon0)
        self.puan = np.zeros((BOY, BOY), np.int8)
        self.gecis = np.zeros((BOY, BOY), np.uint8)
        self.gorul = np.zeros((BOY, BOY), bool)
        self.bilgi = {}

    def duvar(self):
        w = (self.puan >= DUVAR_PUAN) & (self.gecis >= DUVAR_GECIS)
        n, e, s, _ = cv2.connectedComponentsWithStats(w.astype(np.uint8), connectivity=8)
        return w & (s[:, cv2.CC_STAT_AREA] >= EN_AZ_PARCA)[e]

    def supheli(self):
        return (self.puan >= DUVAR_PUAN) & (self.gecis < DUVAR_GECIS)

    def bos(self):
        return self.puan <= BOS_PUAN

    def kutu(self):
        r, c = np.flatnonzero(self.gorul.any(1)), np.flatnonzero(self.gorul.any(0))
        return (r[0], r[-1] + 1, c[0], c[-1] + 1) if len(r) else (0, 1, 0, 1)

    def yaz(self, dosya, **bilgi):
        os.makedirs(os.path.dirname(dosya), exist_ok=True)
        a, b, c, d = self.kutu()
        with open(dosya + '.yeni', 'wb') as f:
            np.savez_compressed(f, sifir=np.array([self.lat0, self.lon0]), kose=np.array([a, c]), puan=self.puan[a:b, c:d],
                                gecis=self.gecis[a:b, c:d], gorul=self.gorul[a:b, c:d],
                                **{'b_' + k: np.array(v) for k, v in bilgi.items()})
            f.flush()
            os.fsync(f.fileno())
        os.replace(dosya + '.yeni', dosya)


def oku(dosya):
    with np.load(dosya, allow_pickle=False) as z:
        h = Harita(*z['sifir'])
        a, c = (int(v) for v in z['kose'])
        b, d = a + z['puan'].shape[0], c + z['puan'].shape[1]
        if a < 0 or c < 0 or b > BOY or d > BOY:
            raise ValueError('alan haritasi boyutu tanınmadı')
        h.puan[a:b, c:d], h.gecis[a:b, c:d], h.gorul[a:b, c:d] = z['puan'], z['gecis'], z['gorul']
        h.bilgi = {k[2:]: z[k].item() for k in z.files if k.startswith('b_')}
    return h


def onayli():
    """Harita yoksa ya da bossa (ilk ekleme geri alindi) None."""
    h = oku(yol('harita.npz')) if os.path.exists(yol('harita.npz')) else None
    return h if h is not None and h.gorul.any() else None


def kaydir(m, i, j):
    """m[r, c] -> yeni[r + i, c + j]; disaridan gelen yer 0."""
    c = np.zeros_like(m)
    n = m.shape[0]
    c[max(i, 0):n + min(i, 0), max(j, 0):n + min(j, 0)] = m[max(-i, 0):n + min(-i, 0), max(-j, 0):n + min(-j, 0)]
    return c


def hizalama(taban, yeni):
    """('yeni'|'uyumlu'|'duzeltildi'|'uyusmuyor', d_satir, d_sutun). Once iki izgaranin sifiri esitlenir."""
    x, y = metre(yeni.lat0, yeni.lon0, taban.lat0, taban.lon0)
    a, b = round(y / HUCRE), round(x / HUCRE)
    w = np.argwhere(yeni.puan >= DUVAR_PUAN) + [a, b]
    k = kayma(taban.puan >= DUVAR_PUAN, taban.gorul, w[((w >= 0) & (w < BOY)).all(1)] if len(w) else w)
    if k is None:
        return 'yeni', a, b
    i, j, once, sonra, _, ikinci = k
    if once >= UYUM and math.hypot(i, j) <= 3:
        return 'uyumlu', a, b
    if sonra >= 0.5 and sonra - ikinci >= 0.05 and math.hypot(i, j) < 22:
        return 'duzeltildi', a + i, b + j
    return ('uyumlu', a, b) if once >= UYUM else ('uyusmuyor', a, b)


def birlestir(taban, yeni, i, j):
    """yeni surusu tabana ekler. Bakilip bos gorulen yerdeki eski engel silinir; bakilmayan yer aynen kalir."""
    P, G, S = kaydir(yeni.puan, i, j), kaydir(yeni.gecis, i, j), kaydir(yeni.gorul, i, j)
    k5 = np.ones((5, 5), np.uint8)
    w = P >= DUVAR_PUAN
    es = np.where(taban.puan >= DUVAR_PUAN, taban.gecis, 0).astype(np.uint8)
    es = cv2.dilate(es, k5)                         # 20 cm yakindaki eski duvar ayni duvardir
    yakin = cv2.dilate(w.astype(np.uint8), k5) > 0
    bos = S & (P <= BOS_PUAN) & ~yakin
    taban.puan[bos], taban.gecis[bos] = P[bos], 0
    # yeni duvarin dibindeki eski, yeniden gorulmemis isaret: duvar kalinlasmasin
    eski = yakin & ~w & S & (taban.puan > 0) & (P <= 0)
    taban.puan[eski], taban.gecis[eski] = 0, 0
    taban.puan[w] = np.minimum(np.maximum(taban.puan[w], P[w]).astype(np.int16) + 3, TAVAN)
    taban.gecis[w] = np.minimum(G[w].astype(np.int16) + es[w], 250)
    bos0 = S & ~taban.gorul & ~w
    taban.puan[bos0] = P[bos0]
    taban.gorul |= S
    return taban


def bekleyenler():
    try:
        return sorted(f[:-4] for f in os.listdir(yol('bekleyen')) if re.fullmatch(r'\d{8}_\d{6}\.npz', f))
    except FileNotFoundError:
        return []


def _bekleyen(ad):
    if not re.fullmatch(r'\d{8}_\d{6}', str(ad)):
        raise ValueError('geçersiz sürüş adı')
    return yol('bekleyen', ad + '.npz')


def sil(ad):
    os.remove(_bekleyen(ad))


def ekle(ad):
    """Bekleyen surusu onayli haritaya ekler; durum doner. 'uyusmuyor' ise hicbir sey degismez."""
    y, h = oku(_bekleyen(ad)), onayli()
    if h is None:
        h, d, i, j = Harita(y.lat0, y.lon0), 'yeni', 0, 0
        h.yaz(yol('onceki.npz'))                    # geri al: haritasiz hale doner
    else:
        d, i, j = hizalama(h, y)
        if d == 'uyusmuyor':
            return d
        os.replace(yol('harita.npz'), yol('onceki.npz'))
    try:
        birlestir(h, y, i, j).yaz(yol('harita.npz'))
    except Exception:
        if not os.path.exists(yol('harita.npz')) and os.path.exists(yol('onceki.npz')):
            os.replace(yol('onceki.npz'), yol('harita.npz'))
        raise
    sil(ad)
    return d


def geri_al():
    if not os.path.exists(yol('onceki.npz')):
        raise ValueError('Geri alınacak bir şey yok')
    os.replace(yol('onceki.npz'), yol('harita.npz'))
    os.utime(yol('harita.npz'))


def temizle(lat, lon, yaricap=0.5):
    """Yanlis duvari siler: dokunulan yerin cevresi bos sayilir."""
    h = onayli()
    if h is None:
        raise ValueError('Alan haritası yok')
    x, y = metre(lat, lon, h.lat0, h.lon0)
    r, c = np.ogrid[:BOY, :BOY]
    m = (((r - BOY // 2 + .5) * HUCRE - y) ** 2 + ((c - BOY // 2 + .5) * HUCRE - x) ** 2 <= yaricap ** 2) & (h.puan > 0)
    n = int(m.sum())
    if n:
        h.puan[m], h.gecis[m] = BOS_PUAN, 0
        os.replace(yol('harita.npz'), yol('onceki.npz'))
        h.yaz(yol('harita.npz'))
    return n


def resim(h):
    """(png, [bati, guney, dogu, kuzey] enlem/boylam). Mavi: bos, kirmizi: duvar, sari: bir kez gorulen engel."""
    a, b, c, d = h.kutu()
    im = np.zeros((b - a, d - c, 4), np.uint8)
    im[h.bos()[a:b, c:d]] = (246, 185, 96, 105)
    im[cv2.dilate(h.supheli()[a:b, c:d].astype(np.uint8), np.ones((2, 2), np.uint8)) > 0] = (11, 158, 245, 230)
    im[cv2.dilate(h.duvar()[a:b, c:d].astype(np.uint8), np.ones((2, 2), np.uint8)) > 0] = (38, 38, 220, 255)
    y = BOY // 2
    g = enlem_boylam((c - y) * HUCRE, (a - y) * HUCRE, h.lat0, h.lon0)
    k = enlem_boylam((d - y) * HUCRE, (b - y) * HUCRE, h.lat0, h.lon0)
    ok, png = cv2.imencode('.png', im[::-1])
    return png.tobytes(), [g[1], g[0], k[1], k[0]]


def rota_izgarasi(h, cozunurluk, n, dx, dy, disi, supheli=90):
    """geo_map icin: h'nin sifiri map'te (dx, dy). n x n, map ortada. disi: gorulmemis yerin maliyeti."""
    g = np.full((n, n), disi, np.int8)
    y, yari = BOY // 2, n * cozunurluk / 2.0

    def hucre(m):
        r, c = np.nonzero(m)
        r = np.floor(((r - y + .5) * HUCRE + dy + yari) / cozunurluk).astype(int)
        c = np.floor(((c - y + .5) * HUCRE + dx + yari) / cozunurluk).astype(int)
        k = (r >= 0) & (r < n) & (c >= 0) & (c < n)
        return r[k], c[k]
    say = np.zeros((n, n), np.uint8)
    np.add.at(say, hucre(h.bos()), 1)
    bos = cv2.morphologyEx((say >= 2).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0
    g[bos] = 0
    g[hucre(h.supheli())] = supheli
    g[hucre(h.duvar())] = 100
    return g
