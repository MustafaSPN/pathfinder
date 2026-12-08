"""Birlesik RTAB-Map haritasinin derinlik goruntulerinden oda haritasi.
Once zeminden kameranin gercek egimini (pitch/roll) olcer, sonra her dugumu en iyilenmis pozla haritaya koyar.
Siyah: engel. Kirmizi: bir kayitta engel, baska kayitta bos (yeri degismis). Beyaz: bos zemin. Gri: gorulmedi.
Kullanim: python3 harita_derinlik.py tum.db tum_poses.txt img/tum_depth cikti.png"""
import sys, os, math, sqlite3, numpy as np, cv2

db, poz, ddir, out = sys.argv[1:5]
FX, FY, CX, CY = 487.947, 487.633, 317.032, 203.446
CAM = np.array([0.32, -0.10, 0.449])
DEC, RMAX, RES = 4, 4.0, 0.05

T = np.loadtxt(poz, comments='#'); pz = {int(r[8]): r for r in T}
harita = dict(sqlite3.connect(db).execute('SELECT id, map_id FROM Node').fetchall())
v, u = np.mgrid[0:400:DEC, 0:640:DEC]


def noktalar(i):
    d = cv2.imread(os.path.join(ddir, f'{i}.png'), cv2.IMREAD_UNCHANGED)
    if d is None:
        return None
    z = d[::DEC, ::DEC].astype(np.float32) / 1000.0
    ok = (z > 0.3) & (z < RMAX)
    X = (u[ok] - CX) * z[ok] / FX; Y = (v[ok] - CY) * z[ok] / FY
    return np.stack([z[ok], -X, -Y], 1) + CAM  # base_link (egim duzeltmesiz)


# 1) egim olcumu: alcak noktalara duzlem z = a + b*x + c*y
ids = [i for i in sorted(pz) if i in harita]
ornek = np.vstack([p for p in (noktalar(i) for i in ids[::6]) if p is not None])
s = ornek[(ornek[:, 2] < 0.3) & (ornek[:, 0] < 3.5)]
for esik in (0.15, 0.06, 0.03):
    A = np.c_[np.ones(len(s)), s[:, 0], s[:, 1]]
    a, b, c = np.linalg.lstsq(A, s[:, 2], rcond=None)[0]
    s = s[np.abs(A @ (a, b, c) - s[:, 2]) < esik]
pitch, roll = math.atan(b), math.atan(c)
print(f'zemin duzlemi: yukseklik {a:+.3f} m, egim(pitch) {math.degrees(pitch):+.2f} deg, '
      f'yanal(roll) {math.degrees(roll):+.2f} deg, {len(s)} nokta')


def duzelt(p):
    return np.c_[p[:, 0], p[:, 1], p[:, 2] - (a + b * p[:, 0] + c * p[:, 1])]  # zemine gore yukseklik


# 2) haritaya koy
oturumlar = sorted(set(harita.values()))
eng = {k: [] for k in oturumlar}; bos = {k: [] for k in oturumlar}; yol = {k: [] for k in oturumlar}
for i in ids:
    p = noktalar(i)
    _, x, y, _, qx, qy, qz, qw, _ = pz[i]
    th = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    k = harita[i]; yol[k].append((x, y))
    if p is None:
        continue
    p = duzelt(p)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    xy = p[:, :2] @ R.T + (x, y)
    h = p[:, 2]
    eng[k].append(xy[(h > 0.10) & (h < 1.2)])
    bos[k].append(xy[np.abs(h) < 0.05])
eng = {k: np.vstack(q) for k, q in eng.items()}; bos = {k: np.vstack(q) for k, q in bos.items()}
yol = {k: np.array(q) for k, q in yol.items()}
tum = np.vstack(list(eng.values()) + list(bos.values()))
lo = np.percentile(tum, 0.3, 0) - 0.4; hi = np.percentile(tum, 99.7, 0) + 0.4
W, H = ((hi - lo) / RES).astype(int) + 1


def izgara(q):
    ij = ((q - lo) / RES).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] < W) & (ij[:, 1] >= 0) & (ij[:, 1] < H)
    g = np.zeros((H, W), np.int32); np.add.at(g, (H - 1 - ij[ok, 1], ij[ok, 0]), 1)
    return g


E = {k: izgara(eng[k]) for k in oturumlar}; B = {k: izgara(bos[k]) for k in oturumlar}
for k in oturumlar:  # robotun gectigi yer kesin bos
    t = izgara(yol[k]); t = cv2.dilate((t > 0).astype(np.uint8), np.ones((7, 7), np.uint8))
    B[k] += t.astype(np.int32) * 50
dolu = {k: (E[k] >= 4) & (E[k] > B[k]) for k in oturumlar}
acik = {k: (B[k] >= 6) & (B[k] > 4 * E[k]) for k in oturumlar}
herhangi_dolu = np.any([dolu[k] for k in oturumlar], 0)
herhangi_bos = np.any([B[k] >= 3 for k in oturumlar], 0)
celiski = np.zeros((H, W), bool)
for k in oturumlar:
    for t in oturumlar:
        if k != t:
            celiski |= dolu[k] & acik[t]
celiski = cv2.morphologyEx(celiski.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8)).astype(bool)
img = np.full((H, W, 3), 200, np.uint8)
img[herhangi_bos] = (255, 255, 255)
img[herhangi_dolu] = (30, 30, 30)
img[celiski] = (40, 40, 225)
KB = 4
img = cv2.resize(img, (W * KB, H * KB), interpolation=cv2.INTER_NEAREST)
renk = [(200, 110, 20), (40, 160, 40), (170, 50, 170), (0, 150, 230)]
for n, k in enumerate(oturumlar):
    ij = (yol[k] - lo) / RES; pts = np.stack([ij[:, 0] * KB, (H - 1 - ij[:, 1]) * KB + KB // 2], 1)
    cv2.polylines(img, [pts.astype(np.int32).reshape(-1, 1, 2)], False, renk[n % 4], 2, cv2.LINE_AA)
    cv2.circle(img, tuple(pts[0].astype(int)), 7, renk[n % 4], -1)
y0 = H * KB - 25
cv2.line(img, (25, y0), (25 + int(KB / RES), y0), (0, 0, 0), 4)
cv2.putText(img, '1 m', (25, y0 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2, cv2.LINE_AA)
cv2.imwrite(out, img)
# Nav2 icin pgm/yaml (siyah engel, beyaz bos, gri bilinmeyen; degisenler bos sayilir)
pgm = np.full((H, W), 205, np.uint8); pgm[herhangi_bos] = 254; pgm[herhangi_dolu & ~celiski] = 0
cv2.imwrite(out.replace('.png', '.pgm'), pgm)
open(out.replace('.png', '.yaml'), 'w').write(
    f'image: {os.path.basename(out.replace(".png", ".pgm"))}\nresolution: {RES}\n'
    f'origin: [{lo[0]:.3f}, {lo[1]:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print('alan m', (hi - lo).round(1), 'engel m2', round(herhangi_dolu.sum() * RES * RES, 1),
      'degismis m2', round(celiski.sum() * RES * RES, 2), 'bos m2', round(herhangi_bos.sum() * RES * RES, 1))
