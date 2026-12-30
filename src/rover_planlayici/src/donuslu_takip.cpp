// RPP + kesin yon degisimi (2026-12-28).
// Geri cekilip ayni izden ileri donen rotada geri ve ileri parcalar ust uste biner. Arac donus noktasini birkac cm gecince
// RPP en yakin noktayi yine ESKI parcada buluyor, havuc arkada/onde kaliyor ve rota degismeden ileri-geri gidip geliyordu
// (10 s sonra "Failed to make progress"). Burada donus noktasina varilinca eski parca rotadan silinir; geri kalan her sey RPP'nindir.
// 2026-12-30: RPP donus noktasina yaklastikca takip mesafesini sifira indiriyordu; birkac cm sapmada direksiyon sona dayaniyor,
// arac rotanin istemedigi kadar donup sonraki parcada geri aliyordu (sag geri 44 derece, sag ileri 44 derece). Simdi RPP'ye yalniz
// siradaki parca verilir ve parca, sonundaki egrilikle 3.2 m uzatilir: takip mesafesi hic kisalmaz.
#include <algorithm>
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
    carpma_sn_ = max_allowed_time_to_collision_up_to_carrot_;
    if (auto n = parent.lock()) {
      if (!n->has_parameter(name + ".egrilik_duzelt")) {n->declare_parameter(name + ".egrilik_duzelt", true);}
      n->get_parameter(name + ".egrilik_duzelt", duzelt_);
    }
  }

  void setPlan(const nav_msgs::msg::Path & y) override
  {
    kalan_ = sikla(y);
    ver();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & poz, const geometry_msgs::msg::Twist & hiz,
    nav2_core::GoalChecker * hedef) override
  {
    double kalan = donus_ > 0 ? donuse(poz, hiz) : 9.0;
    if (kalan <= 0.0) {
      kalan_.poses.erase(kalan_.poses.begin(), kalan_.poses.begin() + donus_);
      ver();
      RCLCPP_INFO(gunluk_, "donus noktasina varildi, siradaki parca");
      kalan = donus_ > 0 ? donuse(poz, hiz) : 9.0;
    }
    // Carpma denetimi uzatilan kisma bakmasin: arac orada zaten donecek
    max_allowed_time_to_collision_up_to_carrot_ =
      std::min(carpma_sn_, (std::max(kalan, 0.0) + 0.15) / std::max(0.4, std::fabs(hiz.linear.x)));
    auto c = RPP::computeVelocityCommands(poz, hiz, hedef);
    const double v = std::max(0.4, std::sqrt(std::max(0.0, kalan)));      // 0.5 m/s2 ile donus noktasinda duracak hiz
    if (donus_ > 0 && std::fabs(c.twist.linear.x) > v) {
      const double o = v / std::fabs(c.twist.linear.x);                    // egrilik ayni kalir
      c.twist.linear.x *= o;
      c.twist.angular.z *= o;
    }
    if (duzelt_) {telafi(c.twist);}
    return c;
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

  /// Arac istenen egrilikten az doner (kayitlardan: 18 derecede 0.54 yerine 0.47, 27 derecede 0.85 yerine 0.65 1/m), virajda
  /// rotanin 0.4-0.6 m disina tasiyordu (2026-12-30). Istenen egriligi gercekten verecek direksiyona gore w hesaplanir.
  static void telafi(geometry_msgs::msg::Twist & t)
  {
    const double v = t.linear.x;
    if (std::fabs(v) < 0.05) {return;}
    const double k = std::fabs(t.angular.z / v);
    const double a = k < 0.47 ? 18.0 * k / 0.47 : std::min(27.0, 18.0 + 9.0 * (k - 0.47) / 0.18);
    t.angular.z = std::copysign(std::fabs(v) * std::max(k, std::tan(a * M_PI / 180.0) / 0.6), t.angular.z);
  }

  /// RPP'ye siradaki parcayi verir (donus varsa uzatilmis)
  void ver()
  {
    donus_ = ilk_donus(kalan_);
    if (donus_ <= 0) {RPP::setPlan(kalan_); return;}
    nav_msgs::msg::Path p;
    p.header = kalan_.header;
    p.poses.assign(kalan_.poses.begin(), kalan_.poses.begin() + donus_ + 1);
    const auto & c = kalan_.poses[donus_].pose;
    int k = donus_;
    double L = 0.0;
    while (k > 0 && L < 0.5) {
      L += std::hypot(p.poses[k].pose.position.x - p.poses[k - 1].pose.position.x, p.poses[k].pose.position.y - p.poses[k - 1].pose.position.y);
      --k;
    }
    double h = tf2::getYaw(c.orientation), x = c.position.x, y = c.position.y;
    const double yon = (x - p.poses[k].pose.position.x) * std::cos(h) + (y - p.poses[k].pose.position.y) * std::sin(h) < 0.0 ? -1.0 : 1.0;
    const double e = L < 0.05 ? 0.0 :
      std::clamp(std::remainder(h - tf2::getYaw(p.poses[k].pose.orientation), 2 * M_PI) / L, -0.5, 0.5);
    for (int i = 0; i < 32; ++i) {
      x += yon * 0.1 * std::cos(h + 0.05 * e); y += yon * 0.1 * std::sin(h + 0.05 * e); h += 0.1 * e;
      auto q = p.poses.back();
      q.pose.position.x = x; q.pose.position.y = y;
      q.pose.orientation.x = q.pose.orientation.y = 0.0;
      q.pose.orientation.z = std::sin(h / 2); q.pose.orientation.w = std::cos(h / 2);
      p.poses.push_back(q);
    }
    RPP::setPlan(p);
  }

  /// Siradaki donus noktasina kalan yol (m); varildiysa ya da gecildiyse 0
  double donuse(const geometry_msgs::msg::PoseStamped & poz, const geometry_msgs::msg::Twist & hiz) const
  {
    if (static_cast<size_t>(donus_) + 2 > kalan_.poses.size()) {return 9.0;}
    geometry_msgs::msg::PoseStamped p;
    try {
      const auto t = tampon_->lookupTransform(kalan_.header.frame_id, poz.header.frame_id, tf2::TimePointZero);
      tf2::doTransform(poz, p, t);
    } catch (const tf2::TransformException &) {
      return 9.0;
    }
    const auto uz = [&](int i, int j) {
        return std::hypot(kalan_.poses[i].pose.position.x - kalan_.poses[j].pose.position.x,
                 kalan_.poses[i].pose.position.y - kalan_.poses[j].pose.position.y);
      };
    int en = 0;                                              // aracin parcadaki yeri
    double ed = 1e9;
    for (int i = 0; i <= donus_; ++i) {
      const double u = std::hypot(kalan_.poses[i].pose.position.x - p.pose.position.x, kalan_.poses[i].pose.position.y - p.pose.position.y);
      if (u < ed) {ed = u; en = i;}
    }
    double yol = 0.0;
    for (int i = en; i < donus_; ++i) {yol += uz(i, i + 1);}
    const auto & c = kalan_.poses[donus_].pose;
    int k = donus_ - 1;                                      // gelis yonu: donusten en az 5 cm onceki nokta
    while (k > 0 && uz(donus_, k) < 0.05) {--k;}
    const double ux = c.position.x - kalan_.poses[k].pose.position.x, uy = c.position.y - kalan_.poses[k].pose.position.y;
    const double n = std::hypot(ux, uy);
    if (n < 1e-3) {return yol;}
    const double ileri = -((p.pose.position.x - c.position.x) * ux + (p.pose.position.y - c.position.y) * uy) / n;
    // Son 40 cm'de olcu izdusum: yandan kacirsa da gectigi an doner, uzatilan kisimda gitmez. Durma yolu kadar erken.
    if (yol < 0.4) {return std::max(0.0, ileri - 0.05 - 0.15 * std::fabs(hiz.linear.x));}
    return yol;
  }

  std::shared_ptr<tf2_ros::Buffer> tampon_;
  rclcpp::Logger gunluk_{rclcpp::get_logger("DonusluTakip")};
  nav_msgs::msg::Path kalan_;
  int donus_{0};
  double carpma_sn_{1.5};
  bool duzelt_{true};
};
}  // namespace rover_planlayici

PLUGINLIB_EXPORT_CLASS(rover_planlayici::DonusluTakip, nav2_core::Controller)
