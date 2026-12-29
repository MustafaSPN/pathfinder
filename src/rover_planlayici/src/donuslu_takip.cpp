// RPP + kesin yon degisimi (2026-12-28).
// Geri cekilip ayni izden ileri donen rotada geri ve ileri parcalar ust uste biner. Arac donus noktasini birkac cm gecince
// RPP en yakin noktayi yine ESKI parcada buluyor, havuc arkada/onde kaliyor ve rota degismeden ileri-geri gidip geliyordu
// (10 s sonra "Failed to make progress"). Burada donus noktasina varilinca eski parca rotadan silinir; geri kalan her sey RPP'nindir.
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rover_planlayici
{
using RPP = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

class DonusluTakip : public RPP
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    tampon_ = tf;
    gunluk_ = parent.lock()->get_logger();
    RPP::configure(parent, name, tf, costmap);
  }

  void setPlan(const nav_msgs::msg::Path & y) override
  {
    kalan_ = sikla(y);
    donus_ = ilk_donus(kalan_);
    RPP::setPlan(kalan_);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & poz, const geometry_msgs::msg::Twist & hiz,
    nav2_core::GoalChecker * hedef) override
  {
    if (donus_ > 0 && vardi(poz)) {
      kalan_.poses.erase(kalan_.poses.begin(), kalan_.poses.begin() + donus_);
      donus_ = ilk_donus(kalan_);
      RCLCPP_INFO(gunluk_, "donus noktasina varildi, siradaki parca");
      RPP::setPlan(kalan_);
    }
    return RPP::computeVelocityCommands(poz, hiz, hedef);
  }

private:
  /// Noktalari en cok 10 cm aralikli yapar. RPP yerini rota basindan max_robot_pose_search_dist (0.5 m) icinde arar;
  /// Kaba planlayici 58 cm aralikli rota verince hep ilk noktada kaliyor, bos alanda 60 s ileri-geri gidiyordu (2026-12-28).
  static nav_msgs::msg::Path sikla(const nav_msgs::msg::Path & y)
  {
    if (y.poses.size() < 2) {return y;}
    nav_msgs::msg::Path o;
    o.header = y.header;
    o.poses.push_back(y.poses.front());
    for (size_t i = 0; i + 1 < y.poses.size(); ++i) {
      const auto & a = y.poses[i].pose;
      const auto & b = y.poses[i + 1].pose;
      const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
      const double ha = tf2::getYaw(a.orientation), e = tf2::getYaw(b.orientation) - ha, dh = std::atan2(std::sin(e), std::cos(e));
      const int n = static_cast<int>(std::ceil(std::hypot(dx, dy) / 0.1 - 1e-6));
      for (int j = 1; j < n; ++j) {
        const double f = static_cast<double>(j) / n;
        auto q = y.poses[i];
        q.pose.position.x = a.position.x + f * dx;
        q.pose.position.y = a.position.y + f * dy;
        q.pose.orientation.x = q.pose.orientation.y = 0.0;
        q.pose.orientation.z = std::sin((ha + f * dh) / 2);
        q.pose.orientation.w = std::cos((ha + f * dh) / 2);
        o.poses.push_back(q);
      }
      o.poses.push_back(y.poses[i + 1]);
    }
    return o;
  }

  /// Ilk yon degisim noktasinin sirasi; yoksa 0
  static int ilk_donus(const nav_msgs::msg::Path & y)
  {
    double ax = 0.0, ay = 0.0;
    for (size_t i = 0; i + 1 < y.poses.size(); ++i) {
      const auto & a = y.poses[i].pose.position;
      const auto & b = y.poses[i + 1].pose.position;
      const double dx = b.x - a.x, dy = b.y - a.y;
      if (std::hypot(dx, dy) < 1e-3) {continue;}
      if (ax * dx + ay * dy < 0.0) {return static_cast<int>(i);}
      ax = dx; ay = dy;
    }
    return 0;
  }

  /// Arac siradaki donus noktasina varmis ya da onu gecmis mi
  bool vardi(const geometry_msgs::msg::PoseStamped & poz) const
  {
    if (static_cast<size_t>(donus_) + 2 > kalan_.poses.size()) {return false;}
    geometry_msgs::msg::PoseStamped p;
    try {
      const auto t = tampon_->lookupTransform(kalan_.header.frame_id, poz.header.frame_id, tf2::TimePointZero);
      tf2::doTransform(poz, p, t);
    } catch (const tf2::TransformException &) {
      return false;
    }
    const auto & c = kalan_.poses[donus_].pose;
    int k = donus_ - 1;                                      // gelis yonu: donusten en az 5 cm onceki nokta
    while (k > 0 && std::hypot(c.position.x - kalan_.poses[k].pose.position.x,
      c.position.y - kalan_.poses[k].pose.position.y) < 0.05) {--k;}
    const double ux = c.position.x - kalan_.poses[k].pose.position.x, uy = c.position.y - kalan_.poses[k].pose.position.y;
    const double n = std::hypot(ux, uy), dx = p.pose.position.x - c.position.x, dy = p.pose.position.y - c.position.y;
    if (n < 1e-3 || std::hypot(dx, dy) > 0.6) {return false;}
    const double e = tf2::getYaw(p.pose.orientation) - tf2::getYaw(c.orientation);
    return (dx * ux + dy * uy) / n > -0.05 && std::fabs(std::atan2(std::sin(e), std::cos(e))) < 0.7;
  }

  std::shared_ptr<tf2_ros::Buffer> tampon_;
  rclcpp::Logger gunluk_{rclcpp::get_logger("DonusluTakip")};
  nav_msgs::msg::Path kalan_;
  int donus_{0};
};
}  // namespace rover_planlayici

PLUGINLIB_EXPORT_CLASS(rover_planlayici::DonusluTakip, nav2_core::Controller)
