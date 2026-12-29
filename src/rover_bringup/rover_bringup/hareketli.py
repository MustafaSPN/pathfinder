"""Yoldan gecen insan / arac (2026-12-28). ROS kullanmaz.

Kamera taramasindaki kucuk kumeler odom cercevesinde izlenir. Bir kume ANCAK simdi durdugu yer az once acikca bos
gorulmusse ve hizi arka arkaya taramalarda tutarliysa 'hareketli' sayilir; bakis acisi degisince kayan duvar kenari elenir.
Hareketlinin onumuzdeki SURE saniyede izlenen yolu kesecegi yer bulunur; arac oraya varmadan yavaslar.
"""
import math

import numpy as np

SURE, ADIM = 2.5, 0.1
HIZ_AZ, HIZ_COK = 0.4, 2.5


def kumele(p, bosluk=0.35, en_az=3):
    """p: aciya gore sirali (n, 2). Ardisik noktalar arasi bosluga gore boler."""
    if len(p) < en_az:
        return []
    k = np.flatnonzero(np.hypot(*np.diff(p, axis=0).T) > bosluk) + 1
    return [c for c in np.split(p, k) if len(c) >= en_az]


class Izleyici:
    def __init__(self):
        self.gec = []           # (t, poz, aci0, adim, r, kumeler[(merkez, en)])

    def _bos_muydu(self, m, t):
        """m noktasi 0.4-1.2 s once ARKASI gorulecek sekilde bos muydu (en az 2 taramada)."""
        n = 0
        for g in self.gec:
            if not 0.35 <= t - g[0] <= 1.25:
                continue
            x, y, h = g[1]
            dx, dy = m[0] - x, m[1] - y
            d = math.hypot(dx, dy)
            i = int(round((math.remainder(math.atan2(dy, dx) - h, 2 * math.pi) - g[2]) / g[3]))
            r = g[4][max(0, i - 2):i + 3]
            if len(r) == 5 and not np.isnan(r).any() and d < 5.5 and (r > d + 0.45).all():
                n += 1
        return n >= 2

    def ekle(self, t, poz, aci0, adim, r):
        """poz: tarama anindaki (x, y, h), odom. Hareketliler: [(x, y, vx, vy)] odom."""
        r = np.asarray(r, np.float32)
        i = np.flatnonzero(np.isfinite(r) & (r > 0.0) & (r < 5.0))
        a = poz[2] + aci0 + i * adim
        p = np.stack([poz[0] + r[i] * np.cos(a), poz[1] + r[i] * np.sin(a)], 1)
        K = [(c.mean(0), float(np.hypot(*(c.max(0) - c.min(0))))) for c in kumele(p)]
        K = [k for k in K if k[1] < 1.1]
        cik = []
        for m, en in K:
            iz, son, st = [(t, m)], m, t
            for g in reversed(self.gec):                    # geriye dogru en yakin kume
                if t - g[0] > 0.95:
                    break
                ad = [(float(np.hypot(*(q - son))), q) for q, e in g[5] if abs(e - en) < 0.5]
                if ad:
                    d, q = min(ad, key=lambda z: z[0])
                    if d < 0.12 + HIZ_COK * (st - g[0]):
                        iz.append((g[0], q))
                        son, st = q, g[0]
            if len(iz) < 5 or iz[0][0] - iz[-1][0] < 0.5:
                continue
            T = np.array([z[0] for z in iz]) - t
            Q = np.array([z[1] for z in iz])
            A = np.stack([T, np.ones_like(T)], 1)
            k, *_ = np.linalg.lstsq(A, Q, rcond=None)
            hata = float(np.sqrt(((A @ k - Q) ** 2).sum(1).mean()))
            v = float(np.hypot(*k[0]))
            yol = float(np.hypot(*(Q[0] - Q[-1])))
            if HIZ_AZ <= v <= HIZ_COK and hata < 0.10 and yol > 0.3 and self._bos_muydu(m, t):
                cik.append((float(m[0]), float(m[1]), float(k[0, 0]), float(k[0, 1])))
        self.gec = [g for g in self.gec if t - g[0] < 1.3] + [(t, poz, aci0, adim, r, K)]
        return cik


def kesisme(yol, hareketli, hiz, yari=0.32 + 0.45, on=0.77):
    """yol: arac cercevesinde izlenen yol; hareketli: arac cercevesinde (x, y, vx, vy) (yere gore hiz).
    Hareketlinin yol seridine girecegi, aracin da o sirada varabilecegi yer: govde onunden oraya yol (m) ya da None."""
    P = np.asarray(yol, float)
    if len(P) < 2 or not hareketli:
        return None
    P = P[int(np.hypot(P[:15, 0], P[:15, 1]).argmin()):]
    if len(P) < 2:
        return None
    d = np.diff(P, axis=0)
    if d[0, 0] < 0.0:
        return None
    don = np.flatnonzero((d[1:] * d[:-1]).sum(1) < 0.0)
    if don.size:
        P = P[:don[0] + 2]
    S = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    en = None
    T = np.arange(0.0, SURE + 1e-6, ADIM)
    for x, y, vx, vy in hareketli:
        if abs(vy) < 0.35 or abs(vy) < abs(vx) or y * vy > 0.1:   # yandan yola giren; yanimizda suruklenen duvar kenari degil
            continue
        qx, qy = x + vx * T, y + vy * T
        u = np.hypot(P[:, None, 0] - qx, P[:, None, 1] - qy)
        k = u.argmin(0)
        ic = (u.min(0) < yari) & (S[k] > on)               # hareketli serit icinde ve onumuzde
        # arac o ana kadar oraya varabiliyor mu (0.8 s pay); varamiyorsa insan coktan gecmis olur
        ic &= S[k] - on < hiz * (T + 0.8) + 0.3
        if ic.any():
            m = float(S[k][ic].min()) - on
            en = m if en is None else min(en, m)
    return en


class Suren:
    """Kesisme ancak ust uste EN_AZ taramada gorulurse gecerli; son gorulmeden sonra KAL saniye daha surer."""
    EN_AZ, KAL = 3, 0.6

    def __init__(self):
        self.n, self.son, self.yer = 0, -1e9, None

    def __call__(self, t, d, gidilen=0.0):
        """d: bu taramadaki kesisme (m, None olabilir); gidilen: onceki cagridan beri yol. Gecerli mesafe ya da None."""
        if self.yer is not None:
            self.yer = max(0.0, self.yer - gidilen)
        if d is None:
            self.n = max(0, self.n - 1)
        else:
            self.n = min(self.EN_AZ + 1, self.n + 1)
            if self.n >= self.EN_AZ:
                self.son, self.yer = t, d
        if t - self.son > self.KAL:
            self.yer = None
        return self.yer
