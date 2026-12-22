"""GPS sicrama korumasi (2026-12-21): duran arac GPS hatasi 9 m'ye cikinca haritada ~5 m kaydi, kendini girilmez
bolgede sandi. Hatasi buyuk ya da teker+jiroskop tahminiyle uyusmayan GPS noktasi kuresel EKF'ye verilmez; EKF bu
arada tekerlerle surer. Uyusmazlik surerse 'kotu' olur (arac bekletilir)."""
import math

SIGMA_MAX = 2.0          # m, bundan belirsiz nokta hic kullanilmaz
SAPMA_TABAN = 1.0        # m, tahminle fark siniri = taban + min(sigma, 0.5) + GPS'siz yolun YOL_PAYI'si (teker kaymasi ~%3)
YOL_PAYI = 0.05
KOTU_SURE, KOTU_YOL = 15.0, 15.0   # bu kadar GPS'siz kalinca arac durur
# Suruste uyusmayan GPS'e bu kadar kesintisiz RTK Fixed ile donulur: Float "hata 0.2 m" derken 50 s boyunca 12 m,
# kisa bir Fixed (4 s) 6.8 m yanilmisti (2026-12-21 kayitlari)
SABIT_SIGMA, SABIT_SURE = 0.10, 5.0
# Fixed sart degil (2026-12-22): arac bekletilirken Float da bu kadar sure kendi icinde tutarliysa kabul edilir.
# Arac o sirada durdugu icin harita hareket halinde kaymaz; Float'in kendisi yanlissa bunu yakalayamaz.
FLOAT_SIGMA, FLOAT_SURE = 1.0, 10.0
SUSMA = 1.0              # s, GPS bu kadar susarsa sayac baslar: KOTU_SURE / KOTU_YOL dolunca arac durur (2026-12-22)
TAHMIN_ESKI = 0.5        # s, tahmin yoksa denetim yapilamaz


class KonumKoruma:
    def __init__(self):
        self.oturuyor = True         # acilis ya da yeniden yerlesme: EKF GPS'e yaklasana kadar hepsi gecer
        self.uyum_t = None
        self.tahmin = None           # (t, x, y)
        self.yol = 0.0
        self.ret_t = None            # ilk reddin zamani
        self.iyi = None              # (baslangic, x, y, tahmin x, tahmin y): reddedilen ama kendi icinde tutarli GPS
        self.kotu = False
        self.neden = ''
        self.gps_t = None            # son GPS konumu (gecerli ya da degil)

    def on_tahmin(self, t, x, y, v):
        if self.gps_t is None:
            self.gps_t = t           # hic GPS gelmediyse sayac ilk tahminden baslar
        if t - self.gps_t > SUSMA:
            if self.ret_t is None:
                self.ret_t = self.gps_t
            self.iyi, self.neden = None, 'GPS verisi gelmiyor'
        if self.tahmin is not None and self.ret_t is not None:
            self.yol += abs(v) * min(max(t - self.tahmin[0], 0.0), 0.5)
        self.tahmin = (t, x, y)
        self._kotu_mu(t)

    def _kotu_mu(self, t):
        if self.ret_t is not None and (t - self.ret_t > KOTU_SURE or self.yol > KOTU_YOL):
            self.kotu = True

    def _kabul(self):
        self.ret_t, self.yol, self.iyi, self.kotu, self.neden = None, 0.0, None, False, ''
        return True

    def on_gps(self, t, x, y, sigma):
        """True: nokta EKF'ye verilsin."""
        self.gps_t = t
        if self.tahmin is None or t - self.tahmin[0] > TAHMIN_ESKI:
            return True
        _, ex, ey = self.tahmin
        fark = math.hypot(x - ex, y - ey)
        if self.oturuyor:
            # acilista GPS hatasi buyukken baslangic kesinlesmez, yoksa normal duzelme sicrama sayilir
            self.ret_t, self.yol = None, 0.0
            self.kotu = sigma > SIGMA_MAX
            self.neden = f'hata {sigma:.1f} m' if self.kotu else ''
            if fark < SAPMA_TABAN and sigma <= FLOAT_SIGMA:
                self.uyum_t = self.uyum_t or t
                self.oturuyor = t - self.uyum_t < 1.0
            else:
                self.uyum_t = None
            return True
        if sigma <= SIGMA_MAX and fark <= SAPMA_TABAN + min(sigma, 0.5) + YOL_PAYI * self.yol:
            return self._kabul()
        if self.ret_t is None:
            self.ret_t = t
        self.neden = f'hata {sigma:.1f} m' if sigma > SIGMA_MAX else f'{fark:.1f} m sıçradı'
        sabit = sigma <= SABIT_SIGMA
        if sabit or (self.kotu and sigma <= FLOAT_SIGMA):
            # GPS noktalari arasindaki hareket tahminin hareketiyle ayni mi (kendi icinde tutarli mi)?
            if self.iyi is None or (self.iyi[5] and not sabit) or math.hypot((x - self.iyi[1]) - (ex - self.iyi[3]), (y - self.iyi[2]) - (ey - self.iyi[4])) > 0.6:
                self.iyi = (t, x, y, ex, ey, sabit)
            elif t - self.iyi[0] >= (SABIT_SURE if self.iyi[5] else FLOAT_SURE):
                self.oturuyor, self.uyum_t = True, None
                return self._kabul()
        else:
            self.iyi = None
        self._kotu_mu(t)
        return False
