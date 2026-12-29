// Girilmez bolge payi katmani (2026-12-26). geo_map bolgeyi 0.2..0.4 m buyutup gecilmez isler; arac bu paya girince
// planlayici "baslangic yasak yerde" deyip hic rota cizemiyordu (gorev iptal). Arac paya degiyorsa cevresindeki PAY
// hucreleri gecilebilir ama pahali yapilir, rota oradan cikar. Bolgenin kendisi hep gecilmez kalir. static_layer'dan
// hemen sonra calismali: kamera engelleri uzerine islenir, silinmez.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_bt
{
class BolgePayLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("yaricap", rclcpp::ParameterValue(1.5));
    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".yaricap", r_);
    rclcpp::SubscriptionOptions o;
    o.callback_group = callback_group_;
    sub_ = node->create_subscription<nav_msgs::msg::Path>("/girilmez_bolgeler",
        rclcpp::QoS(1).transient_local().reliable(), [this](nav_msgs::msg::Path::SharedPtr m) {
          std::lock_guard<std::mutex> k(kilit_);
          c_.clear();
          double z = -1.0;
          for (const auto & p : m->poses) {
            if (c_.empty() || p.pose.position.z != z) {c_.emplace_back(); z = p.pose.position.z;}
            c_.back().push_back({p.pose.position.x, p.pose.position.y});
          }
        }, o);
    current_ = true;
  }

  void updateBounds(double rx, double ry, double ryaw, double * x0, double * y0, double * x1, double * y1) override
  {
    current_ = true;
    if (!enabled_) {return;}
    std::lock_guard<std::mutex> k(kilit_);
    // Onceki yer de katilir: acilan pay static_layer'dan yeniden cizilip kapanir
    kat(rx, ry, x0, y0, x1, y1);
    if (var_) {kat(rx_, ry_, x0, y0, x1, y1);}
    rx_ = rx; ry_ = ry; ryaw_ = ryaw; var_ = true;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & g, int i0, int j0, int i1, int j1) override
  {
    if (!enabled_ || !var_) {return;}
    std::lock_guard<std::mutex> k(kilit_);
    const double c = std::cos(ryaw_), s = std::sin(ryaw_), h = g.getResolution() / 2;
    int a0, b0, a1, b1;
    g.worldToMapEnforceBounds(rx_ - r_, ry_ - r_, a0, b0);
    g.worldToMapEnforceBounds(rx_ + r_, ry_ + r_, a1, b1);
    std::vector<std::pair<int, int>> pay;
    bool degiyor = false;
    for (int j = std::max(j0, b0); j < std::min(j1, b1 + 1); ++j) {
      for (int i = std::max(i0, a0); i < std::min(i1, a1 + 1); ++i) {
        if (g.getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
        double x, y;
        g.mapToWorld(i, j, x, y);
        const double d = uzak(x, y);
        const double u = c * (x - rx_) + s * (y - ry_), v = -s * (x - rx_) + c * (y - ry_);
        // Planlayicinin govde payi + konumu ve hucreyi (20 cm), yonu (5 derece) yuvarlamasi: baslangic bu kutunun
        // disina bakmaz
        const double p = 0.10 + 2 * h * M_SQRT2 + 0.08;
        const bool dibinde = u > -0.17 - p && u < 0.77 + p && std::fabs(v) < 0.32 + p;
        degiyor = degiyor || (dibinde && d <= PAY_EN_COK);
        // Haritadaki tek gecilmez deger bolgeler (yol disi 70, bina 90). Uzakta yalniz bolgeden iyice uzak hucreler
        // acilir: rota kenara sokulmasin. Govdenin dibinde ortasi bolge disinda kalan her hucre; govdeden 30 cm uzaktaysa
        // cizginin ustune dusen de (en cok 10 cm iceri), yoksa bolgeye 40 cm kala bile rota cizilemiyor
        const double gu = std::max({-0.17 - u, u - 0.77, 0.0}), gv = std::max(std::fabs(v) - 0.32, 0.0);
        const double alt = !dibinde ? UZAK_PAY : std::hypot(gu, gv) >= 0.30 ? -0.10 : 0.0;
        if (d > alt && d <= PAY_EN_COK && std::hypot(x - rx_, y - ry_) <= r_) {pay.push_back({i, j});}
      }
    }
    if (!degiyor) {return;}
    for (const auto & q : pay) {g.setCost(q.first, q.second, PAHALI);}
  }

  void reset() override {}
  bool isClearable() override {return false;}

private:
  static constexpr unsigned char PAHALI = 240;
  static constexpr double UZAK_PAY = 0.25;
  static constexpr double PAY_EN_COK = 0.75;      // geo_map'in en genis payi (kosede 0.4 * kok2) + hucre
  void kat(double x, double y, double * x0, double * y0, double * x1, double * y1) const
  {
    const double p = r_ + 0.3;
    *x0 = std::min(*x0, x - p); *y0 = std::min(*y0, y - p);
    *x1 = std::max(*x1, x + p); *y1 = std::max(*y1, y + p);
  }
  /// Noktanin en yakin bolge kenarina uzakligi, m; icindeyse eksi
  double uzak(double x, double y) const
  {
    double son = 1e9;
    for (const auto & k : c_) {
      bool ic = false;
      double en = 1e9;
      for (size_t i = 0, j = k.size() - 1; i < k.size(); j = i++) {
        const auto & a = k[i]; const auto & b = k[j];
        const double dx = b.first - a.first, dy = b.second - a.second, l = dx * dx + dy * dy;
        if ((a.second > y) != (b.second > y) && x < dx * (y - a.second) / dy + a.first) {ic = !ic;}
        const double f = l < 1e-12 ? 0.0 : std::clamp(((x - a.first) * dx + (y - a.second) * dy) / l, 0.0, 1.0);
        en = std::min(en, std::hypot(x - a.first - f * dx, y - a.second - f * dy));
      }
      son = std::min(son, ic ? -en : en);
    }
    return son;
  }
  std::mutex kilit_;
  std::vector<std::vector<std::pair<double, double>>> c_;
  double r_{1.5}, rx_{0.0}, ry_{0.0}, ryaw_{0.0};
  bool var_{false};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_;
};
}  // namespace rover_bt

PLUGINLIB_EXPORT_CLASS(rover_bt::BolgePayLayer, nav2_costmap_2d::Layer)
