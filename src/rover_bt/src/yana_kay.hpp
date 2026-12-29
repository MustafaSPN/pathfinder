// Engeli ana rotayi bozmadan gecme (2026-12-26). Ana rota gorev basinda cizilir ve korunur. Yol kapaninca sirayla:
//   1) ana rota yana kaydirilir (en cok 'en_yana' m), engelden sonra geri donulur; geri gitme yok
//   2) gecis yoksa 'bekle' s beklenir (insan cekilsin)
//   3) az once gecilen izden en cok 'en_geri' m geri cekilip yana kayilir (bir kez)
//   4) olmazsa COZUM_YOK: agac butun rotayi yeniden cizdirir
// 2026-12-28: yalniz "sigiyor mu" degil "ne kadar bosluk kaliyor": yer varsa 'istenen' kadar uzak durur, dar aralikta
// ortalar. Yol acik ama engele cok yakin geciyorsa da (tetik) kenara kayar. Engel onayi sayiyla degil sureyle.
// ROS kullanmaz; carpisma denetimi disaridan verilir. Ayni dosya kayitlarla da denenir.
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace yana_kay
{
struct Poz {double x, y, h;};
using Yol = std::vector<Poz>;
/// Govdenin en yakin engele uzakligi (m), degiyorsa 0. Poz ana rotanin cercevesinde.
using Bosluk = std::function<double (const Poz &)>;
/// Girilmez bolgeye fazla yakin mi. Yalniz ana rotadan ayrilan noktalara sorulur; ana rotayi planlayici denetledi.
using Yasak = std::function<bool (const Poz &)>;

struct Ayar
{
  double bak = 6.0;          // yolun bu kadar onu denetlenir, m
  double dar = 0.08;         // yol bu payla kapaliysa kapali
  double en_az = 0.15;       // yeni yolda en az bosluk
  double istenen = 0.40;     // yer varsa birakilan bosluk
  double agirlik = 4.0;      // eksik her metre bosluk, yana kaymanin kac metresine deger
  double ara_agirlik = 5.0;  // yerel aramada eksik boslugun agirligi
  double ara_pay = 0.20;     // yerel aramada once bu bosluk istenir
  double tetik = 0.22;       // acik yol engele bundan yakin geciyorsa kenara kay
  double kazanc = 0.08;      // boyle bir kayma en az bu kadar bosluk kazandirmali
  double onay = 0.4;         // uzaktaki engel bu kadar s gorulmeli
  double dar_gir = 0.28, dar_cik = 0.35, yakin = 0.28;   // dar gecit: izlenen yolun onunde bosluk
  double en_yana = 2.0;
  double r_min = 1.9;        // arac tam kilitte ~1.6 m, planlayici 2.0 m
  double bekle = 1.5;
  double en_geri = 2.0;
  double geri_ara = 15.0;    // iki geri cekilme arasi, s
  double taraf_kilit = 6.0;  // secilen taraf bu kadar s tercih edilir
};

enum class Durum {DEVAM, KAYDI, BEKLIYOR, GERI_CEKILDI, COZUM_YOK};

inline double fark(double a) {return std::atan2(std::sin(a), std::cos(a));}

/// Yalniz ileri giderek a'dan b'ye en kisa yol (Dubins, yaricap R), engelsiz varsayimla, m
inline double ileri_yol(const Poz & a, const Poz & b, double R)
{
  const auto m = [](double q) {const double T = 6.283185307179586; q = std::fmod(q, T); return q < 0.0 ? q + T : q;};
  const double dx = (b.x - a.x) / R, dy = (b.y - a.y) / R, D = std::hypot(dx, dy), th = std::atan2(dy, dx);
  const double A = m(a.h - th), B = m(b.h - th), sa = std::sin(A), ca = std::cos(A), sb = std::sin(B), cb = std::cos(B);
  const double c = std::cos(A - B);
  double en = 1e9, p2 = 2 + D * D - 2 * c + 2 * D * (sa - sb);
  if (p2 >= 0) {const double t = std::atan2(cb - ca, D + sa - sb); en = std::min(en, m(t - A) + std::sqrt(p2) + m(B - t));}
  p2 = 2 + D * D - 2 * c + 2 * D * (sb - sa);
  if (p2 >= 0) {const double t = std::atan2(ca - cb, D - sa + sb); en = std::min(en, m(A - t) + std::sqrt(p2) + m(t - B));}
  p2 = -2 + D * D + 2 * c + 2 * D * (sa + sb);
  if (p2 >= 0) {
    const double p = std::sqrt(p2), t = std::atan2(-ca - cb, D + sa + sb) - std::atan2(-2.0, p);
    en = std::min(en, m(t - A) + p + m(t - B));
  }
  p2 = -2 + D * D + 2 * c - 2 * D * (sa + sb);
  if (p2 >= 0) {
    const double p = std::sqrt(p2), t = std::atan2(ca + cb, D - sa - sb) - std::atan2(2.0, p);
    en = std::min(en, m(A - t) + p + m(B - t));
  }
  return en * R;
}

class Kaydirici
{
public:
  explicit Kaydirici(const Ayar & a = Ayar()) : a_(a) {}

  void ana(const Yol & y)
  {
    ana_ = sikla(y); yol_ = ana_;
    k_ = ka_ = kuyruk_yol_ = kuyruk_ana_ = 0; ret_t_ = yakin_t_ = -1.0; bekle_t_ = -1.0; kayik_ = false; t_ = -1.0;
  }
  const Yol & yol() const {return yol_;}
  /// Ana rotadan ayrilmis, henuz donmemis mi
  bool kayik() const {return kayik_ && k_ < kuyruk_yol_;}
  bool geride() const {return yol_.size() > 1 && geride(yol_, k_);}
  double engele() const {return engele_;}
  double yana() const {return son_yana_;}
  /// Izlenen yolun onundeki 3 m'de en az bosluk (m) ve oraya kalan yol
  double bosluk() const {return bosluk_;}
  double bosluga() const {return bosluga_;}
  bool dar() const {return dar_;}
  /// Tek yandaki engelin dibinden (< yakin) gececegi yere kalan yol, yoksa -1
  double yakina() const {return yakina_;}
  int arama() const {return arama_;}

  /// z: yeni yol buraya giremez; zs: izlenen yol buraya giriyorsa (konum duzelince cizgi kaydi) yol gecersiz
  Durum adim(double t, const Poz & p, double v, const Bosluk & c, const Yasak & z, const Yasak & zs)
  {
    izle(p);
    if (yol_.size() < 2) {return Durum::DEVAM;}
    const double dt = t_ < 0.0 ? 0.5 : std::min(1.0, t - t_);
    t_ = t;
    ilerle(yol_, k_, p, v, dt);
    if (k_ >= kuyruk_yol_) {ka_ = kuyruk_ana_ + (k_ - kuyruk_yol_);}
    engele_ = temas(p, c, zs);
    olc(p, c, z);
    Yol y;
    if (engele_ < 0.0) {
      ara_dar_ = false;
      ret_t_ = -1.0; bekle_t_ = -1.0;
      // Yol acik ama engelin dibinden geciyor: arac cizgiden 20-40 cm sapabildigi icin bosluk ara
      if (bosluk_ >= a_.tetik || geride(yol_, k_)) {yakin_t_ = -1.0; return Durum::DEVAM;}
      if (yakin_t_ < 0.0) {yakin_t_ = t;}
      if (t - yakin_t_ < a_.onay || t - orta_t_ < 1.0) {return Durum::DEVAM;}
      orta_t_ = t;
      if (!dene(t, p, c, z, y, bosluk_ + a_.kazanc)) {return Durum::DEVAM;}
      kur(y);
      olc(p, c, z);
      return Durum::KAYDI;
    }
    yakin_t_ = -1.0;
    // Uzakta bir an gorunen iz icin yol degistirme
    if (ret_t_ < 0.0) {ret_t_ = t;}
    if (t - ret_t_ < a_.onay && engele_ > 2.0) {return Durum::DEVAM;}
    if (geride(yol_, k_)) {return Durum::COZUM_YOK;}
    if (dene(t, p, c, z, y, a_.en_az)) {
      kur(y);
      olc(p, c, z);
      return Durum::KAYDI;
    }
    // Tek kaymayla olmuyorsa (S cizen aralik): yerel haritada aracin donebildigi yaylarla ara
    if (t - ara_t_ >= 0.6) {
      ara_t_ = t;
      ara_dar_ = !ara_dar_;                                  // once 20 cm payla, 0.6 s sonra en_az ile
      if (ara_yol(p, c, z, y, ara_dar_ ? a_.ara_pay : a_.en_az)) {
        kur(y);
        olc(p, c, z);
        return Durum::KAYDI;
      }
    }
    // Bekleme saati yaklasirken baslar: arac dururken gecen sure kisalir
    if (bekle_t_ < 0.0) {bekle_t_ = t;}
    if (t - bekle_t_ < a_.bekle) {return Durum::BEKLIYOR;}
    if (std::fabs(v) > 0.1) {bekle_t_ = -1.0; return Durum::COZUM_YOK;}   // hala yaklasiyor: durmadan yeni rota
    if (t - geri_t_ > a_.geri_ara && geri_dene(t, p, c, z, y)) {
      geri_t_ = t;
      kur(y);
      olc(p, c, z);
      return Durum::GERI_CEKILDI;
    }
    bekle_t_ = -1.0;
    return Durum::COZUM_YOK;
  }

private:
  /// 0.1 m aralikli yol; yon degisim noktalari ve yonler korunur
  static Yol sikla(const Yol & y)
  {
    Yol o;
    for (size_t i = 0; i < y.size(); ++i) {
      if (i == 0) {o.push_back(y[0]); continue;}
      const double dx = y[i].x - y[i - 1].x, dy = y[i].y - y[i - 1].y, d = std::hypot(dx, dy);
      if (d < 0.02) {continue;}
      const int n = std::max(1, static_cast<int>(std::lround(d / 0.1)));
      const double dh = fark(y[i].h - y[i - 1].h);
      for (int j = 1; j <= n; ++j) {
        const double f = static_cast<double>(j) / n;
        o.push_back({y[i - 1].x + f * dx, y[i - 1].y + f * dy, fark(y[i - 1].h + f * dh)});
      }
    }
    return o;
  }
  static double ara(const Yol & y, size_t i) {return std::hypot(y[i + 1].x - y[i].x, y[i + 1].y - y[i].y);}
  /// i -> i+1 parcasi geri mi
  static bool geri(const Yol & y, size_t i)
  {
    return (y[i + 1].x - y[i].x) * std::cos(y[i].h) + (y[i + 1].y - y[i].y) * std::sin(y[i].h) < 0.0;
  }
  static bool geride(const Yol & y, size_t k) {return k + 1 < y.size() && geri(y, k);}

  /// Yoldaki yeri izler; ayni yerden gecen ileri ve geri parcalar karismasin diye yon degisimini atlamaz
  static void ilerle(const Yol & y, size_t & k, const Poz & p, double v, double dt)
  {
    const double en = 0.5 + 1.5 * std::fabs(v) * dt;
    double s = 0.0, iyi = std::hypot(y[k].x - p.x, y[k].y - p.y);
    size_t b = k;
    for (size_t i = k; i + 1 < y.size() && s < en; ++i) {
      if (i > k && geri(y, i) != geri(y, i - 1)) {
        const bool vardi = std::hypot(y[i].x - p.x, y[i].y - p.y) < 0.35 && (geri(y, i) ? v < 0.1 : v > -0.1);
        if (vardi) {k = i;} else {k = b;}
        return;
      }
      s += ara(y, i);
      const double d = std::hypot(y[i + 1].x - p.x, y[i + 1].y - p.y);
      if (d < iyi) {iyi = d; b = i + 1;}
    }
    k = b;
  }
  /// Izlenen yolda ilk temasa kalan mesafe, yoksa -1. Arac yolun tam ustunde degildir: simdiki sapmasi YAKINSA m
  /// icinde sifira iner sayilir, boylece aracin gercekten supurecegi serit denetlenir.
  double temas(const Poz & p, const Bosluk & c, const Yasak & zs) const
  {
    const double ex = p.x - yol_[k_].x, ey = p.y - yol_[k_].y;
    double eh = fark(p.h - yol_[k_].h), s = 0.0;
    if (std::hypot(ex, ey) > 1.0 || std::fabs(eh) > 1.0) {eh = 0.0;}
    for (size_t i = k_; i < yol_.size(); ++i) {
      if (i > k_) {s += ara(yol_, i - 1);}
      if (s > a_.bak || (i > k_ && i + 1 < yol_.size() && geri(yol_, i) != geri(yol_, k_))) {break;}   // yon degisiminin otesi varinca
      if ((i - k_) % 2 != 0 && i + 1 != yol_.size()) {continue;}
      const double f = std::max(0.0, 1.0 - s / YAKINSA), g = std::max(0.0, 1.0 - s / 1.5);
      const Poz q{yol_[i].x + f * ex, yol_[i].y + f * ey, yol_[i].h + g * eh};
      // Zaten degiyorsa ve uzaklasiyorsa ilk 0.3 m sayilmaz: yanindaki engelden siyrilabilsin
      if (s < 0.3 ? c(q) <= 0.0 : c(q) < a_.dar) {return s;}
      if (kayik_ && i < kuyruk_yol_ && s > 0.2 && s < 3.0 && zs(q)) {return s;}
    }
    return -1.0;
  }
  static constexpr double YAKINSA = 3.0, KENAR = 0.35;
  /// Izlenen yolda ilk yon degisimine kadar 4 m. Aracin su anki sapmasi temas() gibi hesaba katilir;
  /// bosluga_: en dar yere degil, darligin BASLADIGI yere kalan yol (hiz oraya varmadan insin)
  /// dar_: yalniz GERCEK gecit. Obur yanda (KENAR kadar otede) yer varsa dar sayilmaz; orasi bolgeyse yer yok demektir.
  void olc(const Poz & p, const Bosluk & c, const Yasak & z)
  {
    const double esik = dar_ ? a_.dar_cik : a_.dar_gir, ex = p.x - yol_[k_].x, ey = p.y - yol_[k_].y;
    double eh = fark(p.h - yol_[k_].h), s = 0.0;
    if (std::hypot(ex, ey) > 1.0 || std::fabs(eh) > 1.0) {eh = 0.0;}
    const auto sikisik = [&](const Poz & q) {
        for (const double y : {KENAR, -KENAR}) {
          const Poz o{q.x - y * std::sin(q.h), q.y + y * std::cos(q.h), q.h};
          if (c(o) >= esik && !z(o)) {return false;}
        }
        return true;
      };
    bosluk_ = c(p); yakina_ = bosluk_ < a_.yakin ? 0.0 : -1.0; bosluga_ = bosluk_ < esik && sikisik(p) ? 0.0 : -1.0;
    for (size_t i = k_; i < yol_.size() && s <= 4.0; ++i) {
      if (i > k_) {s += ara(yol_, i - 1);}
      if (i > k_ && i + 1 < yol_.size() && geri(yol_, i) != geri(yol_, k_)) {break;}
      if ((i - k_) % 2 != 0) {continue;}
      const double f = std::max(0.0, 1.0 - s / YAKINSA), g = std::max(0.0, 1.0 - s / 1.5);
      const Poz q{yol_[i].x + f * ex, yol_[i].y + f * ey, yol_[i].h + g * eh};
      const double b = c(q);
      if (b < a_.yakin && yakina_ < 0.0) {yakina_ = s;}
      if (b < esik && bosluga_ < 0.0 && sikisik(q)) {bosluga_ = s;}
      bosluk_ = std::min(bosluk_, b);
    }
    dar_ = bosluga_ >= 0.0;
    if (bosluga_ < 0.0) {bosluga_ = 0.0;}
  }
  void izle(const Poz & p)
  {
    if (iz_.empty()) {iz_.push_back(p); return;}
    if (std::hypot(p.x - iz_.back().x, p.y - iz_.back().y) > 1.5) {iz_.assign(1, p); return;}   // konum sicradi
    // Geri gidildikce iz kisalir
    while (iz_.size() > 1 && (iz_.back().x - p.x) * std::cos(p.h) + (iz_.back().y - p.y) * std::sin(p.h) > 0.05) {iz_.pop_back();}
    if (std::hypot(p.x - iz_.back().x, p.y - iz_.back().y) >= 0.1) {iz_.push_back(p);}
    if (iz_.size() > 60) {iz_.erase(iz_.begin(), iz_.begin() + 20);}
  }
  void kur(const Yol & y) {yol_ = y; kuyruk_ana_ = aday_kuyruk_; kuyruk_yol_ = y.size() - (ana_.size() - kuyruk_ana_); k_ = 0; ret_t_ = yakin_t_ = -1.0; bekle_t_ = -1.0; kayik_ = true;}

  /// Ana rotanin p'ye en yakin noktasi: son bilinen yerden ileriye dogru, ilk ileri parcada
  size_t ana_yer(const Poz & p)
  {
    double s = 0.0, iyi = 1e9;
    size_t b = ka_;
    size_t i = ka_;                               // geri cekilince yer de geriler: ayni parcada en cok 2.5 m
    while (i > 0 && s < 2.5 && geri(ana_, i - 1) == geride(ana_, ka_)) {s += ara(ana_, --i);}
    s = 0.0;
    for (const size_t j = i; i < ana_.size() && s < 6.0; ++i) {
      if (i > j) {s += ara(ana_, i - 1);}
      if (i > ka_ && i + 1 < ana_.size() && geri(ana_, i) != geri(ana_, i - 1)) {break;}
      const double d = std::hypot(ana_[i].x - p.x, ana_[i].y - p.y) + 0.5 * std::fabs(fark(ana_[i].h - p.h));
      if (d < iyi) {iyi = d; b = i;}
    }
    return b;
  }

  static double bes(double u, double q, double b)   // 0 -> q, baslangic egimi b (u birimiyle), bitis egimi 0
  {
    return b * u + (10 * q - 6 * b) * u * u * u + (-15 * q + 8 * b) * u * u * u * u + (6 * q - 3 * b) * u * u * u * u * u;
  }

  /// en_az: kabul edilen en kucuk bosluk
  bool dene(double t, const Poz & p, const Bosluk & c, const Yasak & z, Yol & cikti, double en_az)
  {
    if (ana_.size() < 5) {return false;}
    const size_t i0 = ana_yer(p);
    if (i0 + 1 >= ana_.size() || geri(ana_, i0)) {return false;}
    size_t son = i0;                                          // ilk yon degisimine ya da 14 m'ye kadar
    double boy = 0.0;
    while (son + 1 < ana_.size() && !geri(ana_, son) && boy < 14.0) {boy += ara(ana_, son); ++son;}
    if (boy < 2.0) {return false;}
    std::vector<double> S{0.0};
    for (size_t i = i0; i < son; ++i) {S.push_back(S.back() + ara(ana_, i));}
    const Poz & r = ana_[i0];
    const double d0 = -(p.x - r.x) * std::sin(r.h) + (p.y - r.y) * std::cos(r.h), th = fark(p.h - r.h);
    if (std::fabs(d0) > a_.en_yana + 0.4 || std::fabs(th) > 1.0) {return false;}
    // Ana rotanin dar araligi: istenen boslugun altindaki ilk yerden, 1.5 m kesintisiz acilana kadar
    double s1 = -1.0, s2 = -1.0;
    for (size_t j = 0; j < S.size(); j += 2) {
      if (s1 >= 0.0 && S[j] > s2 + 1.5) {break;}
      if (S[j] > 0.3 && c(ana_[i0 + j]) < a_.istenen) {if (s1 < 0.0) {s1 = S[j];} s2 = S[j];}
    }
    const double simdi = c(p);
    double iyi = 1e9, iyi_yana = 0.0;
    const int en_n = static_cast<int>(std::lround(a_.en_yana / ADIM));
    Yol y;
    for (int n = 0; n <= 2 * en_n; ++n) {                     // 0, +1, -1, +2, -2 ...: kucuk kaymadan buyuge
      const double D = ADIM * (n % 2 ? (n + 1) / 2 : -(n / 2));
      if (std::fabs(D) >= iyi || (s1 < 0.0 && n != 0)) {break;}
      for (const double L : {1.6, 2.2, 3.0, 4.0, 5.5}) {
        if (L > boy) {break;}
        for (const double Lr : {3.0, 5.0}) {
          double m = std::fabs(D) + 0.5 / L + 0.3 / Lr;
          if (t - taraf_t_ < a_.taraf_kilit && D * son_yana_ < 0.0) {m += 3.0;}
          if (t - taraf_t_ < a_.taraf_kilit) {m += 0.4 * std::fabs(D - son_yana_);}
          if (m >= iyi) {continue;}
          const double don = s1 < 0.0 ? L : std::max(L, s2 + 0.2);
          const double bit = s1 < 0.0 ? L : don + Lr;
          Yol q;
          std::vector<double> yan;
          double kes = 0.0;
          if (!ciz(i0, S, d0, std::tan(th), D, L, don, Lr, std::min(bit, boy), q, yan, kes)) {continue;}
          m += 0.6 * kes;
          double en = 1e9;
          bool ok = m < iyi;
          for (size_t j = 2; ok && j < q.size(); j += 2) {
            const double b = c(q[j]);
            // Arac zaten engelin dibindeyse ilk 0.6 m'de simdikinden kotuye gitmemesi yeter
            const bool bas = 0.1 * static_cast<double>(j) < 0.6 && simdi < en_az + 0.02;
            if (b < (bas ? std::max(0.02, simdi - 0.03) : en_az)) {ok = false; break;}
            if (!bas) {en = std::min(en, b);}
            ok = m + a_.agirlik * std::max(0.0, a_.istenen - en) < iyi;
          }
          // Bolge denetimi pahali: yalniz engelden gecen aday icin
          for (size_t j = 2; ok && j < q.size(); j += 2) {ok = std::fabs(yan[j]) < 0.1 || !z(q[j]);}
          if (!ok) {continue;}
          iyi = m + a_.agirlik * std::max(0.0, a_.istenen - en); iyi_yana = D; y = q;
          aday_kuyruk_ = std::min(i0 + basla(S, std::min(bit, boy)), ana_.size());
          y.insert(y.end(), ana_.begin() + static_cast<std::ptrdiff_t>(aday_kuyruk_), ana_.end());
        }
      }
    }
    if (y.empty()) {return false;}
    ka_ = i0;
    if (std::fabs(iyi_yana) > 0.05) {son_yana_ = iyi_yana; taraf_t_ = t;}
    cikti = y;
    return true;
  }
  /// Yerel arama (2026-12-28): yalniz ileri, yaricapi r_min'den dar olmayan yaylarla ana rotanin ilerisine (en cok 9 m)
  /// baglanan yol. A*: x, y 0.1 m, yon 5 derece. Ana rotaya donus kapali araligin otesinde olur.
  bool ara_yol(const Poz & p, const Bosluk & c, const Yasak & z, Yol & cikti, double pay)
  {
    if (ana_.size() < 5) {return false;}
    const size_t i0 = ana_yer(p);
    if (i0 + 1 >= ana_.size() || geri(ana_, i0)) {return false;}
    struct Hedef {Poz p; size_t i;};
    std::vector<Hedef> hedef;
    double s = 0.0, kapali = -1.0;
    std::vector<std::pair<double, size_t>> aday;
    for (size_t i = i0; i + 1 < ana_.size() && !geri(ana_, i) && s < 9.0; ++i) {
      if (i > i0) {s += ara(ana_, i - 1);}
      const double b = c(ana_[i]);
      if (b < pay && s > 0.3) {kapali = s;} else if (b >= pay + 0.05 && s > 1.5) {aday.push_back({s, i});}
    }
    for (const auto & a : aday) {if (a.first > kapali + 0.3 && !z(ana_[a.second])) {hedef.push_back({ana_[a.second], a.second});}}
    if (hedef.empty()) {return false;}
    constexpr int N = 180, A = 72, EN_COK = 15000;           // +-9 m
    constexpr double R = 0.1, U = 0.35;
    const double k0 = 1.0 / a_.r_min, simdi = c(p);
    struct Dugum {Poz p; int ust; double g; double b; double k; double yol;};
    std::vector<Dugum> D{{p, -1, 0.0, 0.0, 0.0, 0.0}};
    std::vector<float> en(static_cast<size_t>(N) * N * A, 1e9f);
    using Q = std::pair<double, int>;
    std::vector<Q> acik{{0.0, 0}};
    const auto kiyas = [](const Q & a, const Q & b) {return a.first > b.first;};
    const auto hz = [&](const Poz & q) {
        double e = 1e9;
        for (size_t i = 0; i < hedef.size(); i += 3) {e = std::min(e, std::hypot(hedef[i].p.x - q.x, hedef[i].p.y - q.y));}
        return e;
      };
    int bulundu = -1, sayac = 0;
    size_t kuyruk = 0;
    while (!acik.empty() && bulundu < 0 && ++sayac < EN_COK) {
      std::pop_heap(acik.begin(), acik.end(), kiyas);
      const int n = acik.back().second;
      acik.pop_back();
      const Dugum u = D[static_cast<size_t>(n)];
      for (const auto & h : hedef) {
        const double dx = u.p.x - h.p.x, dy = u.p.y - h.p.y, ch = std::cos(h.p.h), sh = std::sin(h.p.h);
        if (std::fabs(-dx * sh + dy * ch) < 0.12 && std::fabs(dx * ch + dy * sh) < 0.2 && std::fabs(fark(u.p.h - h.p.h)) < 0.16) {
          bulundu = n; kuyruk = h.i + 2;
          break;
        }
      }
      if (bulundu >= 0) {break;}
      for (const double k : {0.0, 0.5 * k0, -0.5 * k0, k0, -k0}) {
        // Once hucre: daha iyisi bilinen yere bosluk olcmeden bakma
        Poz q{u.p.x + U * std::cos(u.p.h + 0.5 * k * U), u.p.y + U * std::sin(u.p.h + 0.5 * k * U), u.p.h + k * U};
        const int ix = static_cast<int>(std::floor((q.x - p.x) / R)) + N / 2, iy = static_cast<int>(std::floor((q.y - p.y) / R)) + N / 2;
        if (ix < 0 || iy < 0 || ix >= N || iy >= N) {continue;}
        int ih = static_cast<int>(std::floor(fark(q.h) / 6.283185307179586 * A));
        ih = (ih % A + A) % A;
        float & e = en[(static_cast<size_t>(iy) * N + static_cast<size_t>(ix)) * A + static_cast<size_t>(ih)];
        const double don = 0.10 * std::fabs(k) + 0.15 * std::fabs(k - u.k);
        if (u.g + U + don >= e) {continue;}
        double b = 9.0;
        bool ok = true;
        for (int i = 1; ok && i <= 2; ++i) {                 // yay boyunca iki ara poz
          const double w = U * i / 2.0;
          q = {u.p.x + w * std::cos(u.p.h + 0.5 * k * w), u.p.y + w * std::sin(u.p.h + 0.5 * k * w), u.p.h + k * w};
          const double e1 = c(q);
          const bool bas = u.yol + w < 0.6 && simdi < pay + 0.02;
          ok = e1 >= (bas ? std::max(0.02, simdi - 0.03) : pay);
          b = std::min(b, e1);
        }
        if (!ok) {continue;}
        const double g = u.g + U * (1.0 + a_.ara_agirlik * std::max(0.0, a_.istenen - b)) + don;
        if (g >= e || z(q)) {continue;}
        e = static_cast<float>(g);
        D.push_back({q, n, g, b, k, u.yol + U});
        acik.push_back({g + 1.2 * hz(q), static_cast<int>(D.size()) - 1});
        std::push_heap(acik.begin(), acik.end(), kiyas);
      }
    }
    if (bulundu < 0) {return false;}
    Yol y;
    for (int n = bulundu; n > 0; n = D[static_cast<size_t>(n)].ust) {
      const Dugum & u = D[static_cast<size_t>(n)];
      const Poz o = D[static_cast<size_t>(u.ust)].p;
      for (const double w : {0.35, 0.2333, 0.1167}) {
        y.push_back({o.x + w * std::cos(o.h + 0.5 * u.k * w), o.y + w * std::sin(o.h + 0.5 * u.k * w), o.h + u.k * w});
      }
    }
    y.push_back(p);
    std::reverse(y.begin(), y.end());
    ka_ = i0;
    aday_kuyruk_ = std::min(kuyruk, ana_.size());
    y.insert(y.end(), ana_.begin() + static_cast<std::ptrdiff_t>(aday_kuyruk_), ana_.end());
    son_yana_ = 0.0;
    ++arama_;
    cikti = y;
    return true;
  }
  static size_t basla(const std::vector<double> & S, double s)
  {
    return static_cast<size_t>(std::upper_bound(S.begin(), S.end(), s + 0.03) - S.begin());
  }

  bool ciz(size_t i0, const std::vector<double> & S, double d0, double egim, double D, double L, double don, double Lr,
    double bit, Yol & q, std::vector<double> & yan, double & kes) const
  {
    size_t j = 0;
    for (double s = 0.0; s <= bit + 1e-6; s += 0.1) {
      while (j + 2 < S.size() && S[j + 1] < s) {++j;}
      const double f = S[j + 1] > S[j] ? std::clamp((s - S[j]) / (S[j + 1] - S[j]), 0.0, 1.0) : 0.0;
      const Poz & a = ana_[i0 + j], & b = ana_[i0 + j + 1];
      const double h = a.h + f * fark(b.h - a.h);
      double d = D;
      if (s < L) {d = d0 + bes(s / L, D - d0, egim * L);} else if (s > don) {d = D - bes(std::min(1.0, (s - don) / Lr), D, 0.0);}
      yan.push_back(d);
      q.push_back({a.x + f * (b.x - a.x) - d * std::sin(h), a.y + f * (b.y - a.y) + d * std::cos(h), h});
    }
    if (q.size() < 5) {return false;}
    std::vector<double> H(q.size());
    for (size_t i = 0; i < q.size(); ++i) {
      const Poz & a = q[i ? i - 1 : 0], & b = q[std::min(i + 1, q.size() - 1)];
      if ((b.x - a.x) * std::cos(q[i].h) + (b.y - a.y) * std::sin(q[i].h) <= 0.0) {return false;}
      H[i] = std::atan2(b.y - a.y, b.x - a.x);
    }
    // Egrilik 0.6 m'lik pencerede (tek nokta gurultusu sayilmasin)
    kes = 0.0;
    for (size_t i = 3; i + 3 < q.size(); ++i) {
      double u = 0.0;
      for (size_t k = i - 3; k < i + 3; ++k) {u += std::hypot(q[k + 1].x - q[k].x, q[k + 1].y - q[k].y);}
      kes = std::max(kes, std::fabs(fark(H[i + 3] - H[i - 3])) / std::max(u, 1e-3));
    }
    if (kes > 1.0 / a_.r_min) {return false;}
    for (size_t i = 0; i < q.size(); ++i) {q[i].h = H[i];}
    return true;
  }

  bool geri_dene(double t, const Poz & p, const Bosluk & c, const Yasak & z, Yol & cikti)
  {
    double b = 0.0;
    Yol g{p};
    double denenen = 0.0;
    bool basta = c(p) < a_.dar;                     // engele degecek kadar yakin baslamis olabilir
    for (size_t i = iz_.size(); i-- > 0; ) {
      const double d = std::hypot(iz_[i].x - g.back().x, iz_[i].y - g.back().y);
      if (d < 0.05) {continue;}
      b += d;
      if (b > a_.en_geri + 1e-6) {return false;}
      const bool dolu = c(iz_[i]) < a_.dar;
      if (dolu && !(basta && b < 0.6)) {return false;}
      basta = basta && dolu;
      g.push_back(iz_[i]);
      if (b < 0.4 || b - denenen < 0.3) {continue;}   // daha kisa geri gitmeye degmez; her 30 cm'de bir dene
      denenen = b;
      Yol y;
      if (dene(t, iz_[i], c, z, y, a_.en_az)) {
        cikti = g;
        cikti.insert(cikti.end(), y.begin() + 1, y.end());
        return true;
      }
    }
    return false;
  }

  Ayar a_;
  Yol ana_, yol_, iz_;
  size_t k_{0}, ka_{0}, kuyruk_yol_{0}, kuyruk_ana_{0}, aday_kuyruk_{0};   // kuyruk: izlenen yolun ana rotayla ayni devami
  static constexpr double ADIM = 0.05;
  int arama_{0};
  bool kayik_{false}, dar_{false}, ara_dar_{false};
  double yakina_{-1.0};
  double ret_t_{-1.0}, yakin_t_{-1.0}, orta_t_{-1e9}, ara_t_{-1e9}, bosluk_{9.0}, bosluga_{0.0};
  double t_{-1.0}, bekle_t_{-1.0}, geri_t_{-1e9}, taraf_t_{-1e9}, son_yana_{0.0}, engele_{-1.0};
};
}  // namespace yana_kay
