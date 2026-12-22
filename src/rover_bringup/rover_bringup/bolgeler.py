"""Girilmez bolgeler (2026-12-21): kullanicinin panelde cizdigi cokgenler (enlem/boylam).

geo_map bunlari rota haritasina gecilmez olarak isler, web sunucusu gorevleri bunlara gore denetler.
Bu dosya ROS kullanmaz. Metre isleri kucuk alanda duz varsayimla yapilir.
"""
import json
import math
import os

DOSYA = os.environ.get('GIRILMEZ_BOLGELER', '~/ros2_ws/maps/girilmez_bolgeler.json')
PAY = 0.1               # cokgen haritada bu kadar buyutulur (m); planin 0.10 m payi ile rota govdeyi ~0.2-0.3 m uzak tutar
                        # (0.3'tu; kullanici 2026-12-22: bolge kenarina daha yakin gecebilsin)
EN_COK_BOLGE, EN_COK_NOKTA, EN_BUYUK_M = 40, 200, 390.0
GOVDE = (-0.17, 0.77, 0.32)     # base_link: arka, on, yan (m)
DUNYA = 6378137.0


def yol():
    return os.path.expanduser(DOSYA)


def surum():
    try:
        return str(os.stat(yol()).st_mtime_ns)
    except OSError:
        return '0'


def oku():
    """Dosya yoksa bos liste. Bozuksa hata verir: bolgeler sessizce yok sayilmasin."""
    try:
        with open(yol(), encoding='utf-8') as f:
            return denetle(json.load(f)['bolgeler'])
    except FileNotFoundError:
        return []


def yaz(bolgeler):
    y = yol()
    os.makedirs(os.path.dirname(y), exist_ok=True)
    with open(y + '.yeni', 'w', encoding='utf-8') as f:
        json.dump({'bolgeler': bolgeler}, f, ensure_ascii=False, indent=1)
        f.flush()
        os.fsync(f.fileno())
    os.replace(y + '.yeni', y)


def _kesisir(a, b, c, d):
    def yon(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return yon(a, b, c) * yon(a, b, d) < 0 and yon(c, d, a) * yon(c, d, b) < 0


def metre(noktalar, sifir):
    k = math.radians(1) * DUNYA
    return [((n['lon'] - sifir['lon']) * k * math.cos(math.radians(sifir['lat'])), (n['lat'] - sifir['lat']) * k)
            for n in noktalar]


def denetle(liste):
    """Gecerli, sade bir kopya dondurur; sorun varsa ValueError (metni kullaniciya gosterilir)."""
    if not isinstance(liste, list) or len(liste) > EN_COK_BOLGE:
        raise ValueError(f'En çok {EN_COK_BOLGE} bölge olabilir')
    cik = []
    for i, b in enumerate(liste, 1):
        ad = str(b.get('ad') or '').strip()[:40] or f'Bölge {i}'
        n = []
        for p in b.get('noktalar') or []:
            q = {'lat': float(p['lat']), 'lon': float(p['lon'])}
            if not (math.isfinite(q['lat']) and math.isfinite(q['lon']) and abs(q['lat']) < 85 and abs(q['lon']) <= 180):
                raise ValueError(f'"{ad}": geçersiz konum')
            if not n or math.dist(*metre([n[-1], q], q)) > 0.05:
                n.append(q)
        if len(n) > 1 and math.dist(*metre([n[-1], n[0]], n[0])) <= 0.05:
            n.pop()
        if not 3 <= len(n) <= EN_COK_NOKTA:
            raise ValueError(f'"{ad}": en az 3 nokta gerekli' if len(n) < 3 else f'"{ad}": en çok {EN_COK_NOKTA} nokta olabilir')
        m, k = metre(n, n[0]), len(n)
        if max(max(p[j] for p in m) - min(p[j] for p in m) for j in (0, 1)) > EN_BUYUK_M:
            raise ValueError(f'"{ad}": bölge çok büyük')
        if any(_kesisir(m[a], m[(a + 1) % k], m[c], m[(c + 1) % k]) for a in range(k) for c in range(a + 1, k)):
            raise ValueError(f'"{ad}": kenarlar birbirini kesiyor')
        if abs(sum(m[a][0] * m[(a + 1) % k][1] - m[(a + 1) % k][0] * m[a][1] for a in range(k))) / 2 < 0.2:
            raise ValueError(f'"{ad}": bölge çok küçük')
        cik.append({'ad': ad, 'noktalar': n})
    return cik


def icinde(x, y, c):
    ic = False
    for (x1, y1), (x2, y2) in zip(c, c[1:] + c[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            ic = not ic
    return ic


def _nokta_kenar(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    f = 0.0 if l2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(a[0] + f * dx - p[0], a[1] + f * dy - p[1])


def uzaklik(p, q, c):
    """p-q dogru parcasinin cokgene uzakligi (m); degiyor ya da icindeyse 0."""
    if icinde(*p, c) or icinde(*q, c):
        return 0.0
    en = float('inf')
    for a, b in zip(c, c[1:] + c[:1]):
        if _kesisir(p, q, a, b):
            return 0.0
        en = min(en, _nokta_kenar(p, a, b), _nokta_kenar(q, a, b), _nokta_kenar(a, p, q), _nokta_kenar(b, p, q))
    return en


def govde_uzakligi(x, y, yon, c):
    s, k = math.sin(yon), math.cos(yon)
    ar, on, ya = GOVDE
    ko = [(x + k * u - s * v, y + s * u + k * v) for u, v in ((on, ya), (on, -ya), (ar, -ya), (ar, ya))]
    if any(icinde(*p, ko) for p in c):
        return 0.0
    return min(uzaklik(p, q, c) for p, q in zip(ko, ko[1:] + ko[:1]))
