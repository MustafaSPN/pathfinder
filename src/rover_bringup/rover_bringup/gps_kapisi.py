"""Alan haritasi yalniz konum guvenilirken yazilir (surusu ETKILEMEZ). ROS kullanmaz."""
import math
from collections import deque

SURE = 4.0              # s, bu kadar kesintisiz iyi olmali
SIGMA = 0.10            # m (RTK Fixed)
FARK = 0.35             # m, GPS ile aracin haritadaki konumu
YUK_TABAN, YUK_EGIM = 0.25, 0.25   # yanlis Fixed yukseklikten belli olur: izin = taban + egim * yatay yol


class GpsKapisi:
    def __init__(self):
        self.bas, self.gec, self.son, self.neden = None, deque(), -1e9, 'GPS bekleniyor'

    def fix(self, t, sabit, sigma, yuk, dogu, kuzey, fark, kotu=False):
        """dogu/kuzey: GPS'in metre konumu; fark: GPS - arac konumu (m), bilinmiyorsa None."""
        n = ''
        if kotu:
            n = 'konum güvenilmez'
        elif not sabit or sigma > SIGMA:
            n = 'RTK Fixed değil'
        elif fark is None or fark > FARK:
            n = 'konum oturmadı'
        elif self.gec:
            while len(self.gec) > 1 and t - self.gec[0][0] > SURE:
                self.gec.popleft()
            _, z, e, k = self.gec[0]
            if abs(yuk - z) > YUK_TABAN + YUK_EGIM * math.hypot(dogu - e, kuzey - k):
                n = 'GPS yüksekliği sıçradı'
        if t - self.son > 1.0:
            self.bas = None
        self.son, self.neden = t, n
        if n:
            self.bas = None
            self.gec.clear()
        else:
            self.gec.append((t, yuk, dogu, kuzey))
            if self.bas is None:
                self.bas = t

    def iyi(self, t):
        return self.bas is not None and t - self.son < 1.0 and self.son - self.bas >= SURE
