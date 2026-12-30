// Dar yer icin 5 cm'lik yerel arama (2026-12-30). ROS'suz: bilgisayarda kayitla denenebilir.
// Genel harita 20 cm: bolge, pano ve agac karelere yuvarlaninca 1,80 m'lik gecit kapali cikiyordu. Burada pencere
// aracin cevresi (20 x 20 m), engel ve bolge payi ayri ayri ve gercek olcuyle denetlenir.
#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace ince
{
struct Poz {double x, y, h;};
using Cokgen = std::vector<std::pair<double, double>>;

struct Izgara
{
  int w{0}, h{0};
  double r{0.05}, x0{0.0}, y0{0.0};
  std::vector<float> v;
  void kur(int w_, int h_, double r_, double x, double y, float d) {w = w_; h = h_; r = r_; x0 = x; y0 = y; v.assign(size_t(w) * h, d);}
  bool ic(int i, int j) const {return i >= 0 && j >= 0 && i < w && j < h;}
  int sut(double x) const {return int(std::floor((x - x0) / r));}
  int sat(double y) const {return int(std::floor((y - y0) / r));}
  float & at(int i, int j) {return v[size_t(j) * w + i];}
  float at(int i, int j) const {return v[size_t(j) * w + i];}
  float oku(double x, double y, float dis) const {const int i = sut(x), j = sat(y); return ic(i, j) ? at(i, j) : dis;}
};

inline bool icinde(const Cokgen & k, double x, double y)
{
  bool ic = false;
  for (size_t i = 0, j = k.size() - 1; i < k.size(); j = i++) {
    if ((k[i].second > y) != (k[j].second > y) &&
      x < (k[j].first - k[i].first) * (y - k[i].second) / (k[j].second - k[i].second) + k[i].first) {ic = !ic;}
  }
  return ic;
}
inline double kenar(const Cokgen & k, double x, double y)
{
  double en = 1e18;
  for (size_t i = 0; i < k.size(); ++i) {
    const auto & a = k[i]; const auto & b = k[(i + 1) % k.size()];
    const double dx = b.first - a.first, dy = b.second - a.second, l = dx * dx + dy * dy;
    const double f = l < 1e-12 ? 0.0 : std::clamp(((x - a.first) * dx + (y - a.second) * dy) / l, 0.0, 1.0);
    en = std::min(en, std::hypot(x - a.first - f * dx, y - a.second - f * dy));
  }
  return en;
}
/// Noktanin en yakin bolgeye uzakligi, icindeyse 0
inline double bolgeye(const std::vector<Cokgen> & b, double x, double y)
{
  double en = 9.0;
  for (const auto & k : b) {
    if (k.size() < 3) {continue;}
    if (icinde(k, x, y)) {return 0.0;}
    en = std::min(en, kenar(k, x, y));
  }
  return en;
}

/// Dolu (0) hucrelere uzaklik, m (Felzenszwalb, tam Oklid)
inline void uzaklik(Izgara & g)
{
  const int n = std::max(g.w, g.h);
  std::vector<double> f(n), z(n + 1);
  std::vector<int> v(n);
  const auto bir = [&](int m, const std::function<float *(int)> & p) {
      for (int q = 0; q < m; ++q) {f[q] = *p(q);}
      int k = 0;
      v[0] = 0; z[0] = -1e30; z[1] = 1e30;
      for (int q = 1; q < m; ++q) {
        double s;
        while (true) {
          s = ((f[q] + double(q) * q) - (f[v[k]] + double(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
          if (s > z[k]) {break;}
          --k;
        }
        ++k; v[k] = q; z[k] = s; z[k + 1] = 1e30;
      }
      k = 0;
      for (int q = 0; q < m; ++q) {
        while (z[k + 1] < q) {++k;}
        *p(q) = float((q - v[k]) * double(q - v[k]) + f[v[k]]);
      }
    };
  for (int i = 0; i < g.w; ++i) {bir(g.h, [&](int j) {return &g.at(i, j);});}
  for (int j = 0; j < g.h; ++j) {bir(g.w, [&](int i) {return &g.at(i, j);});}
  for (auto & d : g.v) {d = float(std::sqrt(d) * g.r);}
}

/// 8 komsulu en kisa mesafe; kapali(i,j) gecilmez
template<class K>
void yay(Izgara & d, std::vector<std::pair<int, int>> tohum, const K & kapali)
{
  using D = std::pair<float, int>;
  std::priority_queue<D, std::vector<D>, std::greater<D>> q;
  for (const auto & t : tohum) {q.push({d.at(t.first, t.second), t.second * d.w + t.first});}
  while (!q.empty()) {
    const auto [c, k] = q.top(); q.pop();
    const int i = k % d.w, j = k / d.w;
    if (c > d.at(i, j)) {continue;}
    for (int a = -1; a <= 1; ++a) {
      for (int b = -1; b <= 1; ++b) {
        if ((!a && !b) || !d.ic(i + a, j + b) || kapali(i + a, j + b)) {continue;}
        const float y = c + float(d.r * (a && b ? M_SQRT2 : 1.0));
        if (y < d.at(i + a, j + b)) {d.at(i + a, j + b) = y; q.push({y, (j + b) * d.w + i + a});}
      }
    }
  }
}

/// Genel haritadaki (20 cm) engel hucrelerinden en az `en_az` komsulu kumelerin ortalari. Cam pano yerel haritadan
/// kismen siliniyor, genel haritada butun duruyor; tek tek kalan izler ise bos geciti kapatmasin.
inline std::vector<std::pair<double, double>> kumeler(const Izgara & g, int en_az)
{
  std::vector<char> bak(g.v.size(), 0);
  std::vector<std::pair<double, double>> s;
  for (int b = 0; b < int(g.v.size()); ++b) {
    if (bak[b] || g.v[b] <= 0.0f) {continue;}
    std::vector<int> k{b};
    bak[b] = 1;
    for (size_t n = 0; n < k.size(); ++n) {
      for (int a = 0; a < 9; ++a) {
        const int i = k[n] % g.w + a % 3 - 1, j = k[n] / g.w + a / 3 - 1;
        if (g.ic(i, j) && !bak[size_t(j) * g.w + i] && g.at(i, j) > 0.0f) {bak[size_t(j) * g.w + i] = 1; k.push_back(j * g.w + i);}
      }
    }
    if (int(k.size()) < en_az) {continue;}
    for (int c : k) {s.push_back({g.x0 + (c % g.w + 0.5) * g.r, g.y0 + (c / g.w + 0.5) * g.r});}
  }
  return s;
}

/// Kumeleri 5 cm'lik haritaya isler; 0.3 m yakininda yerel (hassas) iz varsa atlar: kare ortasi izi 10 cm kalinlastiriyor
inline void ekle(Izgara & nokta, const std::vector<std::pair<double, double>> & k)
{
  std::vector<std::pair<int, int>> yeni;
  const int n = int(std::lround(0.3 / nokta.r));
  for (const auto & p : k) {
    const int i = nokta.sut(p.first), j = nokta.sat(p.second);
    if (!nokta.ic(i, j)) {continue;}
    bool var = false;
    for (int b = -n; b <= n && !var; ++b) {
      for (int a = -n; a <= n && !var; ++a) {var = a * a + b * b <= n * n && nokta.ic(i + a, j + b) && nokta.at(i + a, j + b) > 0.0f;}
    }
    if (!var) {yeni.push_back({i, j});}
  }
  for (const auto & y : yeni) {nokta.at(y.first, y.second) = 1.0f;}
}

struct Ayar
{
  double yari{10.0};        // pencere yarisi, m
  double cikis{8.0};        // bu kadar uzakta genel rotaya baglanir, m
  double engel_pay{0.12};   // govde - engel, m (YolAcik 0.08 ister)
  double bolge_pay{0.60};   // govde - girilmez bolge, m (rover_bt BOLGE_PAY)
  double donus{2.0};        // en kucuk donus yaricapi, m
  double sure{3.0};         // s
  double degisim{1.5};      // her ileri-geri degisimin bedeli, m
  double uzak{0.40};        // engelden bu kadar uzak durmayi yegler, m
  double gorulmedi{0.0};    // gorulmemis yere geri gidilen metre basina ek bedel
  double agirlik{1.2};      // hedefe kalanin agirligi: buyudukce hizli, rota biraz uzayabilir
};

class Arama
{
public:
  static constexpr int YON = 72;
  static constexpr double ADIM = 2.0 * M_PI / YON;
  static constexpr double HUC = 0.10;
  Izgara engel, bolge, h;   // engele / bolgeye uzaklik, hedefe kalan
  Ayar a;
  int acilan{0};
  double ms{0.0};
  const char * neden{""};

  /// dolu(x,y): engel mi. kaba: hedefe uzaklik (20 cm izgara, hedeften yayilmis)
  template<class F>
  void kur(const Poz & s, const F & dolu, const std::vector<Cokgen> & bolgeler, const Izgara & kaba)
  {
    const int n = int(2 * a.yari / 0.05);
    const double x0 = s.x - a.yari, y0 = s.y - a.yari;
    engel.kur(n, n, 0.05, x0, y0, 1e6f);
    bolge.kur(n, n, 0.05, x0, y0, 9.0f);
    for (int j = 0; j < n; ++j) {
      for (int i = 0; i < n; ++i) {if (dolu(x0 + (i + 0.5) * 0.05, y0 + (j + 0.5) * 0.05)) {engel.at(i, j) = 0.0f;}}
    }
    uzaklik(engel);
    // bolge uzakligi 10 cm'de bir hesaplanir, araya dogrusal konur (uzaklik 1-Lipschitz: hata < 1 cm)
    std::vector<Cokgen> yakin;
    for (const auto & k : bolgeler) {
      if (k.size() >= 3 && (icinde(k, s.x, s.y) || kenar(k, s.x, s.y) < a.yari * 1.5 + 2.0)) {yakin.push_back(k);}
    }
    if (!yakin.empty()) {
      for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {bolge.at(i, j) = float(bolgeye(yakin, x0 + (i + 0.5) * 0.05, y0 + (j + 0.5) * 0.05));}
      }
    }
    h.kur(n, n, 0.05, x0, y0, 1e9f);
    std::vector<std::pair<int, int>> t;
    const auto kapali = [&](int i, int j) {
        const double x = x0 + (i + 0.5) * 0.05, y = y0 + (j + 0.5) * 0.05;
        if (std::hypot(x - s.x, y - s.y) < 1.2) {return engel.at(i, j) < 0.10f;}
        return engel.at(i, j) < 0.30 + a.engel_pay || bolge.at(i, j) < 0.30 + a.bolge_pay;
      };
    hedef_icte = false;
    for (int j = 0; j < n; ++j) {
      for (int i = 0; i < n; ++i) {
        const bool k = i == 0 || j == 0 || i == n - 1 || j == n - 1;
        const float d = kaba.oku(x0 + (i + 0.5) * 0.05, y0 + (j + 0.5) * 0.05, 1e9f);
        if (d < 0.3f) {hedef_icte = true;}
        if ((k || d < 0.3f) && d < 1e8f && !kapali(i, j)) {h.at(i, j) = d; t.push_back({i, j});}
      }
    }
    yay(h, t, kapali);
  }
  bool hedef_icte{false};
  std::function<double(const Poz &)> arka;   // arka kenarin gorulmemis kismi, 0..1
  double kus{0.0};           // hedefe kus ucusu, m; 0 = dolanma denetimi yok

  /// Govdenin en yakin engele ve bolgeye uzakligi
  std::pair<double, double> bosluk(const Poz & p) const
  {
    const double c = std::cos(p.h), s = std::sin(p.h);
    float e = 1e6f, b = 9.0f;
    const auto bak = [&](double u, double v) {
        const double x = p.x + c * u - s * v, y = p.y + s * u + c * v;
        e = std::min(e, engel.oku(x, y, 1e6f)); b = std::min(b, bolge.oku(x, y, 9.0f));
      };
    for (int i = 0; i <= 8; ++i) {const double u = -0.17 + i * 0.1175; bak(u, 0.32); bak(u, -0.32); bak(u, 0.0); bak(u, 0.16); bak(u, -0.16);}
    return {e, b};
  }

  struct Dugum {float x, y, h, g, engel; int once; int8_t yon, dir;};
  /// Yol: bas -> cikis (ya da hedef). gec(poz): cikis kabul mu; false ise baska cikis aranir.
  template<class G>
  bool ara(const Poz & s, const G & gec, std::vector<Poz> & yol)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const int n = int(2 * a.yari / HUC);
    std::vector<float> en(size_t(n) * n * YON * 2, 1e9f);
    std::vector<Dugum> d;
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    const auto ilk = bosluk(s);
    if (ilk.first <= 0.0) {neden = "arac engele degiyor"; return false;}
    if (kalan(s) > 1e8) {neden = "gecit yok"; return false;}
    // Gecit kapaliyken bolgelerin cevresinden dolasan yola sapiyordu (2026-12-30: 21 m yerine 44 m, 8 s bosa bekleme)
    if (kus > 0.0 && kalan(s) > 1.5 * kus + 5.0) {neden = "gecit kapali, dolanma reddedildi"; return false;}
    d.push_back({float(s.x), float(s.y), float(s.h), 0.0f, float(ilk.first), -1, 0, 0});
    q.push({float(kalan(s)), 0});
    std::vector<Poz> red;
    neden = "yol yok";
    acilan = 0;
    double dis = 0.0;                                      // cikis denetiminde (genel plan) gecen sure sayilmaz
    while (!q.empty()) {
      const auto [f, k] = q.top(); q.pop();
      const Dugum e = d[k];
      const int ks = anahtar(e, n);
      if (ks < 0 || e.g > en[ks] + 1e-4f) {continue;}
      if ((++acilan & 1023) == 0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() - dis > a.sure) {neden = "sure bitti"; break;}
      const Poz p{e.x, e.y, e.h};
      const double u = std::hypot(p.x - s.x, p.y - s.y), kl = kalan(p);
      const bool vardi = hedef_icte ? kl < 0.35 : (u >= a.cikis && e.yon >= 0 && kl < 1e8 && e.engel >= 0.45f && bosluk(p).second >= std::max(a.bolge_pay, 0.70));   // genel plan bolgeyi 0.5-0.6 m payla yasak sayar
      if (vardi && std::none_of(red.begin(), red.end(), [&](const Poz & r) {return std::hypot(r.x - p.x, r.y - p.y) < 1.0;})) {
        const auto t1 = std::chrono::steady_clock::now();
        const bool ol = gec(p);
        dis += std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
        if (ol) {
          yol.clear();
          for (int i = k; i >= 0; i = d[i].once) {yol.push_back({d[i].x, d[i].y, d[i].h});}
          std::reverse(yol.begin(), yol.end());
          bitir(t0); neden = "bulundu";
          return true;
        }
        red.push_back(p);
        if (red.size() >= 6 || dis > 3.0) {neden = "cikistan hedefe yol yok"; break;}
      }
      for (int8_t yon : {1, -1}) {
        for (int8_t dir : {0, 1, -1}) {
          const double L = a.donus * ADIM;                  // 17 cm
          Poz y;
          const double dh = dir * yon * ADIM, m = p.h + dh / 2;
          y.x = p.x + yon * L * std::cos(m); y.y = p.y + yon * L * std::sin(m); y.h = std::remainder(p.h + dh, 2 * M_PI);
          const auto bs = bosluk(y);
          const double yak = std::hypot(y.x - s.x, y.y - s.y);
          // Baslangic paylardan dardaysa yakininda daha da daralmamak sart
          const double pe = yak < 1.0 ? std::min(a.engel_pay, ilk.first - 0.01) : a.engel_pay;
          const double pb = yak < 2.0 ? std::min(a.bolge_pay, ilk.second - 0.01) : a.bolge_pay;
          if (bs.first < pe || bs.second < pb) {continue;}
          const double kl2 = kalan(y);
          if (kl2 > 1e8) {continue;}
          double c = L * (yon > 0 ? 1.0 : 3.0);
          c += L * 2.0 * std::max(0.0, a.uzak - bs.first);    // engelden uzak dursun
          if (yon < 0 && a.gorulmedi > 0.0 && arka) {c += L * a.gorulmedi * arka(y);}
          if (e.yon && e.yon != yon) {c += a.degisim;}
          c += 0.05 * std::abs(dir - e.dir) + (dir ? 0.02 : 0.0);
          Dugum z{float(y.x), float(y.y), float(y.h), float(e.g + c), float(bs.first), k, yon, dir};
          const int az = anahtar(z, n);
          if (az < 0 || z.g >= en[az] - 1e-4f) {continue;}
          en[az] = z.g;
          d.push_back(z);
          q.push({float(z.g + a.agirlik * kl2), int(d.size()) - 1});
        }
      }
    }
    bitir(t0);
    return false;
  }

private:
  double kalan(const Poz & p) const {return h.oku(p.x, p.y, 1e9f);}
  void bitir(const std::chrono::steady_clock::time_point & t) {ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();}
  int anahtar(const Dugum & e, int n) const
  {
    const int i = int(std::floor((e.x - h.x0) / HUC)), j = int(std::floor((e.y - h.y0) / HUC));
    if (i < 0 || j < 0 || i >= n || j >= n) {return -1;}
    const int t = ((int(std::lround(e.h / ADIM)) % YON) + YON) % YON;
    return ((j * n + i) * YON + t) * 2 + (e.yon < 0 ? 1 : 0);
  }
};
}  // namespace ince
