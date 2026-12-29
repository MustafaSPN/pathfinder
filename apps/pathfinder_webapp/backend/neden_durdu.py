"""Arac gorevde neden duruyor (2026-12-28). ROS kullanmaz; yalniz okunan son mesajlardan tek cumle uretir.

Izleyici.ver(ad, deger, t): son mesaj.  Izleyici.bak(t): 1 s'den uzun duruyorsa (kod, cumle), yoksa None.
Komut zinciri: cmd_vel_nav -> cmd_vel_fren -> cmd_vel_smoothed -> cmd_vel -> cmd_vel_mux -> cmd_vel_out.
Zincirin neresinde sifira dustugu, neyin durdurdugunu soyler.
"""


class Izleyici:
    def __init__(self):
        self.s, self.hareket_t, self.calisan = {}, None, set()

    def ver(self, ad, deger, t):
        if ad == 'agac':                                 # (dugum, onceki, simdiki) listesi
            for d, _, y in deger:
                (self.calisan.add if y == 'RUNNING' else self.calisan.discard)(d)
            return
        self.s[ad] = (t, deger)
        if ad == 'hiz' and (abs(deger) > 0.05 or self.hareket_t is None):
            self.hareket_t = t

    def _al(self, ad, t, yas):
        v = self.s.get(ad)
        return v[1] if v is not None and t - v[0] <= yas else None

    def bak(self, t):
        if self.hareket_t is None or t - self.hareket_t < 1.0:
            return None
        g = self._al
        st = g('durum', t, 3.0) or {}
        dur = st.get('stop') or {}
        if dur.get('bumper_f') or dur.get('bumper_r'):
            return 'tampon', 'Tampon bir şeye değdi'
        if dur.get('hw_estop') or dur.get('sw_estop') or g('estop', t, 5.0):
            return 'estop', 'Acil stop basılı'
        if st.get('mode', 0) != 0:
            return 'kumanda', 'Kumanda devrede'
        tarama = self.s.get('tarama')
        if tarama is None or t - tarama[0] > 1.0:
            return 'kamera', 'Kameradan veri gelmiyor'
        k = g('konum', t, 3.0) or {}
        if k.get('kotu'):
            return 'gps', 'GPS konumu güvenilmez, düzelmesi bekleniyor'
        var = lambda ad: abs(g(ad, t, 0.6) or 0.0) > 0.03
        e = g('engel', t, 2.0) or {}
        m = e.get('mesafe')
        yer = f", {m:.1f} m ileride".replace('.', ',', 1) if isinstance(m, (int, float)) else ''
        if var('cikis'):
            return ('komut', 'Komut araca gitmiyor') if (st.get('cmd') or {}).get('timeout') else ('kalkis', 'Kalkıyor')
        if var('mux'):
            return 'direksiyon', 'Tekerlerin dönmesi bekleniyor'
        if var('yumusak') and not var('komut'):
            return 'yakin', 'Engel çok yakın, son güvenlik denetimi durdurdu'
        if e.get('durum') == 'bekle':
            return 'araniyor', f'Yol kapalı{yer}. Geçiş aranıyor'
        if var('takip') and not var('fren'):
            return 'engel', f'Önde engel var{yer}'
        c = self.calisan
        if not c:
            return None                                  # gorev yok
        if c & {'GeriKac', 'SinirdanCik'}:
            return 'kurtarma', 'Engelden uzaklaşmak için geri çekiliyor'
        if any('ComputePath' in d or 'Plan' in d or d == 'GeriGitmeden' for d in c):
            return 'rota', 'Yeni rota çiziliyor'
        if 'Wait' in c:
            return 'bekleme', 'Rota bulunamadı, kısa bekleyip yeniden deneyecek'
        if g('takip', t, 0.6) is not None or 'FollowPath' in c:
            return 'takip', 'Rota takibi durdu, yeniden deneniyor'
        return 'bilinmiyor', 'Durma nedeni belirlenemedi'
