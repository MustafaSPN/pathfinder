// SmacPlannerHybrid'in ayni surecte iki kez guvenle calisan hali (2026-12-28).
//
// nav2_smac_planner 1.1.20 arama tablolarini (hareket adimlari, izgara boyu, mesafe tablosu) static tutar ve yalniz
// harita boyu degisince yeniden kurar. GridBased (20 cm) ile Kaba (40 cm) ayni surecte olunca Kaba bir kez calistiktan
// sonra GridBased onun tablolariyla ariyordu: uzun rotalar bulunmuyor ya da hedeften 125 m uzakta bitiyordu.
// Burada her planlayici kendi tablolarini saklar, sira ona gelince geri koyar. Ek olarak hedefe varmayan rota reddedilir.
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rover_planlayici
{
using nav2_smac_planner::NodeHybrid;

class AyriHibrit : public nav2_smac_planner::SmacPlannerHybrid
{
public:
  ~AyriHibrit() override
  {
    std::lock_guard<std::mutex> k(kilit());
    if (sahip() == this) {sahip() = nullptr;}
  }

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & dugum, std::string ad, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> harita) override
  {
    std::lock_guard<std::mutex> k(kilit());
    if (sahip() && sahip() != this) {sahip()->sakla();}
    sahip() = this;                       // asagida kurulan tablolar bunun
    ad_ = ad;
    SmacPlannerHybrid::configure(dugum, ad, tf, harita);
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef) override
  {
    std::lock_guard<std::mutex> k(kilit());
    if (sahip() != this) {
      if (sahip()) {sahip()->sakla();}
      koy();
      sahip() = this;
    }
    auto yol = SmacPlannerHybrid::createPlan(bas, hedef);
    if (!yol.poses.empty()) {
      const auto & s = yol.poses.back().pose.position;
      const double d = std::hypot(s.x - hedef.pose.position.x, s.y - hedef.pose.position.y);
      if (d > EN_COK_UZAK) {
        RCLCPP_ERROR(rclcpp::get_logger("rover_planlayici"), "%s: rota hedefin %.1f m uzaginda bitiyor, reddedildi", ad_.c_str(), d);
        yol.poses.clear();                // planner_server bos rotayi basarisiz sayar, agac yedege gecer
      }
    }
    return yol;
  }

private:
  static constexpr double EN_COK_UZAK = 1.5;      // m; tolerance 1.0 + hucre payi

  struct Tablo
  {
    nav2_smac_planner::HybridMotionTable hareket;
    nav2_smac_planner::LookupTable mesafe;
    float boy{0.0f};
    double adim{0.0};
  };

  void sakla()
  {
    t_.hareket = NodeHybrid::motion_table;
    t_.mesafe.swap(NodeHybrid::dist_heuristic_lookup_table);
    t_.boy = NodeHybrid::size_lookup;
    t_.adim = NodeHybrid::travel_distance_cost;
  }

  void koy()
  {
    NodeHybrid::motion_table = t_.hareket;        // hic plan yapmadiysa bos; taban ilk planda kendisi kurar
    NodeHybrid::dist_heuristic_lookup_table.swap(t_.mesafe);
    NodeHybrid::size_lookup = t_.boy;
    NodeHybrid::travel_distance_cost = t_.adim;
  }

  static std::mutex & kilit() {static std::mutex m; return m;}
  static AyriHibrit * & sahip() {static AyriHibrit * s = nullptr; return s;}

  Tablo t_;
  std::string ad_;
};
}  // namespace rover_planlayici

PLUGINLIB_EXPORT_CLASS(rover_planlayici::AyriHibrit, nav2_core::GlobalPlanner)
