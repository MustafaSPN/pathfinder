// Konumla birlikte kayan engel katmani (2026-12-29). Genel harita GPS'e (map), kamera engelleri araca bagli. GPS duzeltmesi
// map<-odom'u kaydirinca gorus disinda kalan izler haritada eski yerinde kaliyor, araca gore 0,4-1,7 m yana dusuyordu.
// Kayma esigi asinca aracin yakinindaki izler araca gore ayni yerde kalacak sekilde tasinir. Iz silinmez. Uzaktakilere
// dokunulmaz: onlari cizen konum cok daha eski, tekerlek hatasi birikmistir.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"

namespace rover_bt
{
class KayanEngelLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void onInitialize() override
  {
    ObstacleLayer::onInitialize();
    auto node = node_.lock();
    declareParameter("kayma_esigi", rclcpp::ParameterValue(0.20));
    declareParameter("kayma_yaricap", rclcpp::ParameterValue(6.0));
    declareParameter("kayma_cerceve", rclcpp::ParameterValue(std::string("odom")));
    node->get_parameter(name_ + ".kayma_esigi", esik_);
    node->get_parameter(name_ + ".kayma_yaricap", r_);
    node->get_parameter(name_ + ".kayma_cerceve", odom_);
  }

  void updateBounds(double rx, double ry, double ryaw, double * x0, double * y0, double * x1, double * y1) override
  {
    if (enabled_ && esik_ > 0.0) {kaydir(rx, ry, x0, y0, x1, y1);}
    ObstacleLayer::updateBounds(rx, ry, ryaw, x0, y0, x1, y1);
  }

  void reset() override {var_ = false; ObstacleLayer::reset();}

private:
  struct Donusum
  {
    double x{0.0}, y{0.0}, c{1.0}, s{0.0};
    std::pair<double, double> ileri(double a, double b) const {return {x + c * a - s * b, y + s * a + c * b};}
    std::pair<double, double> geri(double a, double b) const
    {
      return {c * (a - x) + s * (b - y), -s * (a - x) + c * (b - y)};
    }
  };

  void kaydir(double rx, double ry, double * x0, double * y0, double * x1, double * y1)
  {
    Donusum t;
    try {
      const auto m = tf_->lookupTransform(global_frame_, odom_, tf2::TimePointZero).transform;
      const double a = tf2::getYaw(m.rotation);
      t.x = m.translation.x; t.y = m.translation.y; t.c = std::cos(a); t.s = std::sin(a);
    } catch (const tf2::TransformException &) {
      return;
    }
    if (!var_) {eski_ = t; var_ = true; return;}
    const auto o = t.geri(rx, ry);                       // arac odom'da
    const auto e = eski_.ileri(o.first, o.second);       // ayni yer, onceki duzeltmeyle haritada
    const double d = std::hypot(rx - e.first, ry - e.second);
    if (d < esik_) {return;}
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> k(*getMutex());
    int a0, b0, a1, b1;
    worldToMapEnforceBounds(e.first - r_, e.second - r_, a0, b0);
    worldToMapEnforceBounds(e.first + r_, e.second + r_, a1, b1);
    std::vector<std::pair<double, double>> iz;
    for (int j = b0; j <= b1; ++j) {
      for (int i = a0; i <= a1; ++i) {
        if (getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
        double x, y;
        mapToWorld(i, j, x, y);
        if (std::hypot(x - e.first, y - e.second) > r_) {continue;}
        const auto q = eski_.geri(x, y);
        iz.push_back(t.ileri(q.first, q.second));
        setCost(i, j, default_value_);
      }
    }
    for (const auto & q : iz) {
      unsigned int i, j;
      if (worldToMap(q.first, q.second, i, j)) {setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);}
    }
    eski_ = t;
    const double p = r_ + getResolution();
    *x0 = std::min({*x0, e.first - p, rx - p}); *y0 = std::min({*y0, e.second - p, ry - p});
    *x1 = std::max({*x1, e.first + p, rx + p}); *y1 = std::max({*y1, e.second + p, ry + p});
    RCLCPP_INFO(logger_, "konum %.2f m kaydi, %zu engel izi aracla birlikte tasindi", d, iz.size());
  }

  double esik_{0.20}, r_{6.0};
  std::string odom_{"odom"};
  Donusum eski_;
  bool var_{false};
};
}  // namespace rover_bt

PLUGINLIB_EXPORT_CLASS(rover_bt::KayanEngelLayer, nav2_costmap_2d::Layer)
