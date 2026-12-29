"""Alan haritasi (2026-12-28): kameranin surus boyunca gordugu bos yerleri ve sabit engelleri biriktirir.

Bu dosya ROS kullanmaz. Izgara map cercevesiyle ayni yonde (UTM kuzeyi), kosesi sabit bir enlem/boylama bagli.
  puan : engel kaniti. Engel gorulunce artar, ARKASI gorulunce (yani orasi gercekten bosken) azalir;
         bakilmayan ya da onu kapali hucreye dokunulmaz.
  gecis: engelin kac AYRI geciste goruldugu (araya GECIS_S girmeli)
"""
import math

import numpy as np

HUCRE = 0.1             # m
BOY = 3000              # hucre: 300 x 300 m
ARTI, EKSI, TAVAN, TABAN = 3, 2, 40, -10
ENGEL_M, BOS_M, KOR_M = 4.5, 5.5, 0.8     # stereo hatasi uzakta buyur; 0.8 m'den yakin temizlenmez (kor bolge)
GECIS_S = 20.0
DUVAR_PUAN, DUVAR_GECIS = 12, 2
_ADIM = np.arange(KOR_M, BOS_M, HUCRE * 0.8, dtype=np.float32)


class Alan:
    def __init__(self, boy=BOY):
        self.boy, self.yari = boy, boy // 2
        self.puan = np.zeros((boy, boy), np.int8)
        self.gecis = np.zeros((boy, boy), np.uint8)
        self.son = np.zeros((boy, boy), np.uint32)     # son engel gorulme zamani (s, 0 = hic)
        self.gorul = np.zeros((boy, boy), bool)

    def hucre(self, x, y):
        return (np.floor(np.asarray(y) / HUCRE).astype(np.int32) + self.yari,
                np.floor(np.asarray(x) / HUCRE).astype(np.int32) + self.yari)

    def ekle(self, x, y, yon, t, a0, da, r):
        """(x, y, yon): aracin izgara icindeki pozu; r: tarama (inf = bos goruldu, NaN = gorulmedi)."""
        r = np.asarray(r, np.float32)
        k = np.flatnonzero(~np.isnan(r) & (r > 0))
        if not len(k):
            return
        r = r[k]
        a = a0 + k * da + yon
        c, s = np.cos(a), np.sin(a)
        n = self.boy
        v = r <= ENGEL_M
        i, j = self.hucre(x + r[v] * c[v], y + r[v] * s[v])
        ic = (i > 1) & (i < n - 2) & (j > 1) & (j < n - 2)
        e = np.unique(i[ic] * n + j[ic])
        # bos: isin uzerinde engele 25 cm kalana kadar
        u = np.minimum(r, BOS_M) - 0.25
        m = _ADIM[None, :] < u[:, None]
        X, Y = x + _ADIM[None, :] * c[:, None], y + _ADIM[None, :] * s[:, None]
        i, j = self.hucre(X[m], Y[m])
        ic = (i >= 0) & (i < n) & (j >= 0) & (j < n)
        b = np.unique(i[ic] * n + j[ic])
        if len(e):      # bu taramada engel gorulen hucrenin komsulari silinmez (hucre siniri titremesi)
            kom = (e[:, None] + np.array([d * n + q for d in (-1, 0, 1) for q in (-1, 0, 1)])).ravel()
            b = b[~np.isin(b, kom)]
        P, G, S = self.puan.reshape(-1), self.gecis.reshape(-1), self.son.reshape(-1)
        P[b] = np.maximum(P[b].astype(np.int16) - EKSI, TABAN)
        G[b[P[b] <= 0]] = 0             # bosaldi: gecis sayimi bastan
        P[e] = np.minimum(np.maximum(P[e], 0).astype(np.int16) + ARTI, TAVAN)
        t = max(1, int(t))
        yeni = (S[e] == 0) | (t - S[e].astype(np.int64) > GECIS_S) | (G[e] == 0)
        G[e[yeni]] = np.minimum(G[e[yeni]].astype(np.int16) + 1, 250)
        S[e] = t
        self.gorul.reshape(-1)[b] = True
        self.gorul.reshape(-1)[e] = True

    def duvar(self):
        return (self.puan >= DUVAR_PUAN) & (self.gecis >= DUVAR_GECIS)

    def supheli(self):
        return (self.puan >= DUVAR_PUAN) & (self.gecis < DUVAR_GECIS)
