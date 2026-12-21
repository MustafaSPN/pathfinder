// Gecici kapali yer katmani (2026-12-21): rota ayni dar yerde ust uste reddedilince YolAcik orayi bildirir, planlayici
// kisa sure baska yol arar. /kapali_yer (PointStamped, map): x, y = yer, z = sure (s); z <= 0 hepsini acar.
#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_bt
{
class KapaliLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("yaricap", rclcpp::ParameterValue(0.3));
    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".yaricap", r_);
    rclcpp::SubscriptionOptions o;
    o.callback_group = callback_group_;
    sub_ = node->create_subscription<geometry_msgs::msg::PointStamped>("/kapali_yer", rclcpp::QoS(5).reliable(),
        [this](geometry_msgs::msg::PointStamped::SharedPtr m) {
          std::lock_guard<std::mutex> k(kilit_);
          const auto simdi = clock_->now();
          if (m->point.z <= 0.0) {
            for (auto & y : yer_) {y.bitis = simdi;}
          } else {
            yer_.push_back({m->point.x, m->point.y, simdi + rclcpp::Duration::from_seconds(std::min(m->point.z, 60.0))});
          }
        }, o);
    current_ = true;
  }

  void updateBounds(double rx, double ry, double ryaw, double * x0, double * y0, double * x1, double * y1) override
  {
    std::lock_guard<std::mutex> k(kilit_);
    rx_ = rx; ry_ = ry; ryaw_ = ryaw;
    const auto simdi = clock_->now();
    const double p = r_ + 0.3;
    for (const auto & y : yer_) {           // suresi biten de katilir: o alan bir kez yeniden cizilip temizlenir
      *x0 = std::min(*x0, y.x - p); *y0 = std::min(*y0, y.y - p);
      *x1 = std::max(*x1, y.x + p); *y1 = std::max(*y1, y.y + p);
    }
    yer_.erase(std::remove_if(yer_.begin(), yer_.end(), [&](const Yer & y) {return y.bitis <= simdi;}), yer_.end());
    current_ = true;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & g, int i0, int j0, int i1, int j1) override
  {
    if (!enabled_) {return;}
    std::lock_guard<std::mutex> k(kilit_);
    const double c = std::cos(ryaw_), s = std::sin(ryaw_);
    for (const auto & y : yer_) {
      int a0, b0, a1, b1;
      g.worldToMapEnforceBounds(y.x - r_, y.y - r_, a0, b0);
      g.worldToMapEnforceBounds(y.x + r_, y.y + r_, a1, b1);
      for (int j = std::max(j0, b0); j < std::min(j1, b1 + 1); ++j) {
        for (int i = std::max(i0, a0); i < std::min(i1, a1 + 1); ++i) {
          double wx, wy;
          g.mapToWorld(i, j, wx, wy);
          if (std::hypot(wx - y.x, wy - y.y) > r_) {continue;}
          // Aracin kendi ustu kapatilmaz, yoksa "baslangic yasak bolgede" olur
          const double u = c * (wx - rx_) + s * (wy - ry_), v = -s * (wx - rx_) + c * (wy - ry_);
          if (u > -0.55 && u < 1.15 && std::fabs(v) < 0.70) {continue;}
          g.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }

  void reset() override {}
  bool isClearable() override {return false;}

private:
  struct Yer {double x, y; rclcpp::Time bitis;};
  std::mutex kilit_;
  std::vector<Yer> yer_;
  double r_{0.3}, rx_{0.0}, ry_{0.0}, ryaw_{0.0};
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
};
}  // namespace rover_bt

PLUGINLIB_EXPORT_CLASS(rover_bt::KapaliLayer, nav2_costmap_2d::Layer)
