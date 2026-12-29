// Engele uzaklik haritasi (2026-12-28): her hucrenin en yakin engele uzakligi bir kez hesaplanir, govde boslugu cevredeki
// ~40 noktadan okunur. Once her yol adayi icin yuzlerce hucre tek tek geziliyordu; 5 cm harita ancak boyle tasinir.
// ROS kullanmaz.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace yana_kay
{
class Uzaklik
{
public:
  static constexpr double ARKA = -0.17, ON = 0.77, YAN = 0.32;   // govde, base_link
  static constexpr double EN_COK = 9.0;

  /// dolu(i): i. hucre engel mi (satir satir)
  template<class F>
  void kur(int nx, int ny, double coz, double ox, double oy, F dolu)
  {
    nx_ = nx; ny_ = ny; r_ = coz; ox_ = ox; oy_ = oy;
    const float B = 1e9f;
    d_.assign(static_cast<size_t>(nx) * ny, B);
    bool var = false;
    for (size_t i = 0; i < d_.size(); ++i) {if (dolu(i)) {d_[i] = 0.0f; var = true;}}
    if (!var) {std::fill(d_.begin(), d_.end(), static_cast<float>(EN_COK)); return;}
    const int n = std::max(nx, ny);
    f_.resize(n); g_.resize(n); v_.resize(n); z_.resize(n + 1);
    for (int x = 0; x < nx; ++x) {
      for (int y = 0; y < ny; ++y) {f_[y] = d_[static_cast<size_t>(y) * nx + x];}
      bir(ny);
      for (int y = 0; y < ny; ++y) {d_[static_cast<size_t>(y) * nx + x] = g_[y];}
    }
    for (int y = 0; y < ny; ++y) {
      float * s = &d_[static_cast<size_t>(y) * nx];
      std::copy(s, s + nx, f_.begin());
      bir(nx);
      for (int x = 0; x < nx; ++x) {s[x] = static_cast<float>(std::min(EN_COK, std::max(0.0, std::sqrt(g_[x]) * r_ - 0.5 * r_)));}
    }
  }
  double nokta(double x, double y) const
  {
    const double gx = (x - ox_) / r_, gy = (y - oy_) / r_;
    if (gx < 0 || gy < 0 || gx >= nx_ || gy >= ny_) {return EN_COK;}    // harita disi: bilinmiyor = bos
    return d_[static_cast<size_t>(gy) * nx_ + static_cast<size_t>(gx)];
  }
  /// Govdenin en yakin engele uzakligi, m; degiyorsa 0
  double govde(double x, double y, double h) const
  {
    const double c = std::cos(h), s = std::sin(h);
    const auto at = [&](double a, double b) {return nokta(x + c * a - s * b, y + s * a + c * b);};
    // orta cizgi: govdenin icinde kalan engel cevre noktalarindan gorunmeyebilir
    const double orta = at(0.5 * (ARKA + ON), 0.0);
    if (orta > 2.5) {return orta - 0.6;}                                 // cevrede hic engel yok
    for (double a = ARKA + 0.12; a < ON - 0.05; a += 0.12) {if (at(a, 0.0) < YAN - 0.08) {return 0.0;}}
    double en = EN_COK;
    for (int i = 0; i <= 12; ++i) {
      const double a = ARKA + i * (ON - ARKA) / 12.0;
      en = std::min({en, at(a, YAN), at(a, -YAN)});
    }
    for (int i = 1; i < 8; ++i) {
      const double b = -YAN + i * YAN / 4.0;
      en = std::min({en, at(ARKA, b), at(ON, b)});
    }
    return en;
  }

private:
  void bir(int n)                                                        // Felzenszwalb, 1 boyut
  {
    int k = 0;
    v_[0] = 0; z_[0] = -1e18; z_[1] = 1e18;
    for (int q = 1; q < n; ++q) {
      double s;
      while (true) {
        const double p = v_[k];
        s = ((f_[q] + static_cast<double>(q) * q) - (f_[v_[k]] + p * p)) / (2.0 * q - 2.0 * p);
        if (s > z_[k] || k == 0) {break;}
        --k;
      }
      if (s <= z_[k]) {v_[k] = q; z_[k + 1] = 1e18; continue;}
      ++k; v_[k] = q; z_[k] = s; z_[k + 1] = 1e18;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
      while (z_[k + 1] < q) {++k;}
      const double u = q - v_[k];
      g_[q] = static_cast<float>(u * u + f_[v_[k]]);
    }
  }
  int nx_{0}, ny_{0};
  double r_{0.1}, ox_{0}, oy_{0};
  std::vector<float> d_, f_, g_;
  std::vector<int> v_;
  std::vector<double> z_;
};
}  // namespace yana_kay
