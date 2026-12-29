// Nav2 davranis agaci parcalari (2026-12-18). IsPathValid yalniz carpismaya bakar; burada:
//  YoldaMi : arac yoldan / yon olarak saptiysa, ya da ters yonde baslayan planda durana kadar kaydiysa
//            FAILURE (= bulundugu yerden yeniden planla).
//  YeniHedef (2026-12-19): hedef listesi degistiyse SUCCESS. GlobalUpdatedGoal'dan farki: yalniz gecilen
//            ara noktalar bastan silindiyse degisti saymaz; eldeki yol kalan noktalardan zaten geciyor.
//  YolTemizle (2026-12-19): ust uste binen noktalari siler. Ara noktada iki rota eklenirken ayni nokta iki
//            kez yaziliyor, RPP o noktadaki ileri/geri degisimini goremiyor ve erkenden geri vitese geciyordu.
//  YolAcik (2026-12-19): IsPathValid yerine. Yolun yalniz onundeki 'mesafe' metresine, yerel haritada ve plandan
//            daha kucuk payla bakar. Cizim ve denetim ayni 18 cm payi kullaninca yeni rota 0.6 s sonra
//            reddediliyordu (16 rotanin 14'u); ustelik engel 11-15 m ileride, o anki manevra bosuna bozuluyordu.
//            2026-12-21: ayni yerde ikinci retten sonra orasi 'kapat' saniye kapatilir (/kapali_yer -> KapaliLayer).
//  KapaliAc (2026-12-21): baska yol yoksa kapatilan yeri geri acar.
//  GeriKac / SinirdanCik (2026-12-21): kaymayi da hesaba katarak planin 18 cm sinirini asmadan geri kac / sinirda
//            kaldiysa en yakin acik yone cik. Eski BackUp 0.9 m + 0.35 m kayiyor, engele 17 cm kala plan cizilemiyordu.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_util/odometry_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "uzaklik.hpp"
#include "yana_kay.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

using nav_msgs::msg::Path;

static double yaw(const geometry_msgs::msg::Pose & p) {return tf2::getYaw(p.orientation);}

/// Planin ilk hareketi: +1 ileri, -1 geri, 0 belirsiz
static int ilkYon(const Path & p)
{
  for (size_t i = 1; i < p.poses.size(); ++i) {
    const auto & a = p.poses[0].pose, & b = p.poses[i].pose;
    const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y;
    if (std::hypot(dx, dy) > 0.1) {
      return dx * std::cos(yaw(a)) + dy * std::sin(yaw(a)) >= 0.0 ? 1 : -1;
    }
  }
  return 0;
}

static double hiz(const BT::NodeConfiguration & c)
{
  return c.blackboard->get<std::shared_ptr<nav2_util::OdomSmoother>>("odom_smoother")->getTwist().linear.x;
}

class YoldaMi : public BT::ConditionNode
{
public:
  YoldaMi(const std::string & n, const BT::NodeConfiguration & c)
  : BT::ConditionNode(n, c)
  {
    node_ = c.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Path>("path"), BT::InputPort<double>("max_dist", 0.5, "m"),
      BT::InputPort<double>("max_yaw", 0.7, "rad"), BT::InputPort<double>("min_sure", 2.0, "iki plan arasi, s")};
  }
  BT::NodeStatus tick() override
  {
    Path path;
    if (!getInput("path", path) || path.poses.size() < 2) {return BT::NodeStatus::SUCCESS;}
    geometry_msgs::msg::PoseStamped p;
    if (!nav2_util::getCurrentPose(p, *tf_, path.header.frame_id, "base_link", 0.1)) {
      return BT::NodeStatus::SUCCESS;
    }
    const double v = hiz(config());
    const rclcpp::Time now = node_->now(), st = path.header.stamp;
    if (st != son_) {                       // yeni plan
      son_ = st;
      alindi_ = now;
      kayiyor_ = std::fabs(v) > 0.25 && ilkYon(path) * v < 0.0;
    }
    double d = std::numeric_limits<double>::max(), a = M_PI;
    for (const auto & q : path.poses) {
      d = std::min(d, std::hypot(q.pose.position.x - p.pose.position.x, q.pose.position.y - p.pose.position.y));
    }
    for (const auto & q : path.poses) {     // ayni yerden gecen ileri/geri parcalardan en uygunu
      if (std::hypot(q.pose.position.x - p.pose.position.x, q.pose.position.y - p.pose.position.y) < d + 0.25) {
        const double e = yaw(q.pose) - yaw(p.pose);
        a = std::min(a, std::fabs(std::atan2(std::sin(e), std::cos(e))));
      }
    }
    if (kayiyor_) {
      if (std::fabs(v) > 0.07) {return BT::NodeStatus::SUCCESS;}
      kayiyor_ = false;
      if (std::hypot(path.poses[0].pose.position.x - p.pose.position.x,
        path.poses[0].pose.position.y - p.pose.position.y) > 0.25) {return sapti("durdu, plan basi geride", d, a);}
    }
    double md = 0.5, my = 0.7, ms = 2.0;
    getInput("max_dist", md); getInput("max_yaw", my); getInput("min_sure", ms);
    if ((now - alindi_).seconds() > ms && (d > md || a > my)) {return sapti("yoldan sapti", d, a);}
    return BT::NodeStatus::SUCCESS;
  }

private:
  BT::NodeStatus sapti(const char * neden, double d, double a)
  {
    RCLCPP_INFO(node_->get_logger(), "yeniden plan: %s (%.2f m, %.0f derece)", neden, d, a * 180.0 / M_PI);
    return BT::NodeStatus::FAILURE;
  }
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Time son_{0, 0, RCL_ROS_TIME}, alindi_{0, 0, RCL_ROS_TIME};
  bool kayiyor_{false};
};

class YeniHedef : public BT::ConditionNode
{
public:
  using Hedefler = std::vector<geometry_msgs::msg::PoseStamped>;
  YeniHedef(const std::string & n, const BT::NodeConfiguration & c)
  : BT::ConditionNode(n, c) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<Hedefler>("goals")};}
  BT::NodeStatus tick() override
  {
    Hedefler h;
    getInput("goals", h);
    // Zaman damgasi da karsilastirilir: ayni noktaya yeniden gonderilen gorev yeni hedeftir.
    const bool ayni = !ilk_ && !h.empty() && h.size() <= son_.size() &&
      std::equal(h.begin(), h.end(), son_.end() - static_cast<std::ptrdiff_t>(h.size()));
    ilk_ = false;
    son_ = h;
    return ayni ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  }

private:
  bool ilk_{true};
  Hedefler son_;
};

class YolTemizle : public BT::SyncActionNode
{
public:
  YolTemizle(const std::string & n, const BT::NodeConfiguration & c)
  : BT::SyncActionNode(n, c) {}
  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<Path>("path"), BT::InputPort<double>("min_aralik", 0.05, "m")};
  }
  BT::NodeStatus tick() override
  {
    Path p;
    double m = 0.05;
    getInput("min_aralik", m);
    if (!getInput("path", p) || p.poses.size() < 3) {return BT::NodeStatus::SUCCESS;}
    Path y;
    y.header = p.header;
    for (const auto & q : p.poses) {
      if (y.poses.empty() || std::hypot(q.pose.position.x - y.poses.back().pose.position.x,
        q.pose.position.y - y.poses.back().pose.position.y) >= m) {y.poses.push_back(q);}
    }
    if (y.poses.size() > 1) {y.poses.back() = p.poses.back();}   // son nokta hep hedefin kendisi
    if (y.poses.size() > 1 && y.poses.size() < p.poses.size()) {setOutput("path", y);}
    return BT::NodeStatus::SUCCESS;
  }
};

/// Yerel haritayi (local_costmap/costmap_raw) dinler, govde carpisma denetimi yapar
class YerelHarita
{
public:
  explicit YerelHarita(rclcpp::Node::SharedPtr node)
  : node_(node)
  {
    grup_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    exec_.add_callback_group(grup_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions o;
    o.callback_group = grup_;
    sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>("local_costmap/costmap_raw",
        rclcpp::QoS(1).transient_local().reliable(),
        [this](nav2_msgs::msg::Costmap::SharedPtr m) {m_ = m; kurulan_ = nullptr;}, o);
  }
  /// Taze harita var mi
  bool guncel()
  {
    exec_.spin_some();
    return m_ && (node_->now() - rclcpp::Time(m_->header.stamp)).seconds() <= 2.0;
  }
  const std::string & cerceve() const {return m_->header.frame_id;}
  /// Govdenin en yakin engele uzakligi, m (degiyorsa 0). Uzaklik haritasi her yeni yerel harita icin bir kez kurulur.
  double bosluk(double x, double y, double h)
  {
    if (kurulan_ != m_.get()) {
      const auto & m = m_->metadata;
      u_.kur(static_cast<int>(m.size_x), static_cast<int>(m.size_y), m.resolution, m.origin.position.x, m.origin.position.y,
        [this](size_t i) {return m_->data[i] == 254;});
      kurulan_ = m_.get();
    }
    return u_.govde(x, y, h);
  }
  /// Govde + pay dikdortgeninin icinde engel hucresi var mi (yerel harita disi: bilinmiyor = bos)
  bool carpar(double x, double y, double h, double pay) const
  {
    return kutu(x, y, h, -0.17 - pay, 0.77 + pay, 0.32 + pay);
  }
  /// Arac cercevesinde x0..x1, -y1..y1 kutusunda engel hucresi var mi
  bool kutu(double x, double y, double h, double x0, double x1, double y1) const
  {
    const auto & m = m_->metadata;
    const double c = std::cos(h), s = std::sin(h), adim = m.resolution * 0.5;
    for (double a = x0; a <= x1 + 1e-6; a += adim) {
      for (double b = -y1; b <= y1 + 1e-6; b += adim) {
        const double gx = (x + c * a - s * b - m.origin.position.x) / m.resolution;
        const double gy = (y + s * a + c * b - m.origin.position.y) / m.resolution;
        if (gx < 0 || gy < 0 || gx >= m.size_x || gy >= m.size_y) {continue;}
        if (m_->data[static_cast<size_t>(gy) * m.size_x + static_cast<size_t>(gx)] == 254) {return true;}
      }
    }
    return false;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr grup_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr sub_;
  nav2_msgs::msg::Costmap::SharedPtr m_;
  const void * kurulan_{nullptr};
  yana_kay::Uzaklik u_;
};

/// Girilmez bolgeler (geo_map, /girilmez_bolgeler; map cercevesi, z = bolge sirasi). Plan bunlari haritadan gorur,
/// plansiz hareketler (GeriKac, SinirdanCik) buradan denetlenir (2026-12-21)
class Bolgeler
{
public:
  explicit Bolgeler(rclcpp::Node::SharedPtr node)
  : node_(node)
  {
    grup_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    exec_.add_callback_group(grup_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions o;
    o.callback_group = grup_;
    sub_ = node_->create_subscription<Path>("/girilmez_bolgeler", rclcpp::QoS(1).transient_local().reliable(),
        [this](Path::SharedPtr m) {
          c_.clear();
          double z = -1.0;
          for (const auto & p : m->poses) {
            if (c_.empty() || p.pose.position.z != z) {c_.emplace_back(); z = p.pose.position.z;}
            c_.back().push_back({p.pose.position.x, p.pose.position.y});
          }
        }, o);
    harita_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local().reliable(),
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr m) {map_ = m;}, o);
  }
  /// Govde (5 cm payla) /map'te gecilmez hucreye degiyor mu: alan haritasindaki duvarlar kameranin yakin gecmisinde
  /// olmayabilir, geri giderken carpilirdi (2026-12-28). Harita yoksa ya da disindaysa: bilinmiyor = bos
  bool duvarda(double x, double y, double h) const
  {
    if (!map_) {return false;}
    const auto & m = map_->info;
    const double c = std::cos(h), s = std::sin(h);
    for (int i = 0; i <= 10; ++i) {
      const double a = -0.22 + i * 0.104;
      for (int j = 0; j <= 6; ++j) {
        const double b = -0.37 + j * 0.74 / 6.0;
        const double gx = (x + c * a - s * b - m.origin.position.x) / m.resolution;
        const double gy = (y + s * a + c * b - m.origin.position.y) / m.resolution;
        if (gx < 0 || gy < 0 || gx >= m.width || gy >= m.height) {continue;}
        if (map_->data[static_cast<size_t>(gy) * m.width + static_cast<size_t>(gx)] >= 100) {return true;}
      }
    }
    return false;
  }
  bool haritaVar() const {return static_cast<bool>(map_);}
  bool var() {exec_.spin_some(); return !c_.empty();}
  /// 15 cm payli govdenin kac ornek noktasi bolge icinde (map cercevesinde poz)
  int say(double x, double y, double h) const
  {
    int n = 0;
    const double c = std::cos(h), s = std::sin(h);
    for (double a = -0.32; a <= 0.93; a += 0.10) {
      for (double b = -0.47; b <= 0.48; b += 0.10) {
        const double px = x + c * a - s * b, py = y + s * a + c * b;
        for (const auto & k : c_) {if (icinde(k, px, py)) {++n; break;}}
      }
    }
    return n;
  }
  /// Govdenin (on/arka/yan, paysiz) en yakin bolgeye uzakligi, m; icindeyse 0
  double uzak(double x, double y, double h) const
  {
    const double c = std::cos(h), s = std::sin(h);
    Cokgen g;
    for (const auto & k : Cokgen{{-0.17, -0.32}, {0.77, -0.32}, {0.77, 0.32}, {-0.17, 0.32}}) {
      g.push_back({x + c * k.first - s * k.second, y + s * k.first + c * k.second});
    }
    double en = 2.0;                                         // 2 m'den uzagi onemsiz
    const Nokta o{x + 0.3 * c, y + 0.3 * s};                 // govde ortasi; koseler buna 0.57 m
    for (const auto & k : c_) {
      double m = 1e9;
      for (size_t i = 0; i < k.size(); ++i) {m = std::min(m, nokta(o, k[i], k[(i + 1) % k.size()]));}
      if (!icinde(k, o.first, o.second) && m - 0.6 > std::min(en, 2.0)) {continue;}   // uzak bolge: ayrintiya girme
      if (icinde(k, g[0].first, g[0].second) || icinde(g, k[0].first, k[0].second)) {return 0.0;}
      for (size_t i = 0; i < k.size(); ++i) {
        for (size_t j = 0; j < 4; ++j) {en = std::min(en, parca(k[i], k[(i + 1) % k.size()], g[j], g[(j + 1) % 4]));}
      }
    }
    return en;
  }

private:
  using Nokta = std::pair<double, double>;
  using Cokgen = std::vector<Nokta>;
  static double yon(const Nokta & a, const Nokta & b, const Nokta & p)
  {
    return (b.first - a.first) * (p.second - a.second) - (b.second - a.second) * (p.first - a.first);
  }
  static double nokta(const Nokta & p, const Nokta & a, const Nokta & b)
  {
    const double dx = b.first - a.first, dy = b.second - a.second, l = dx * dx + dy * dy;
    const double f = l < 1e-12 ? 0.0 : std::clamp(((p.first - a.first) * dx + (p.second - a.second) * dy) / l, 0.0, 1.0);
    return std::hypot(p.first - a.first - f * dx, p.second - a.second - f * dy);
  }
  /// Iki dogru parcasinin uzakligi; kesisiyorsa 0
  static double parca(const Nokta & a, const Nokta & b, const Nokta & c, const Nokta & e)
  {
    if (yon(a, b, c) * yon(a, b, e) < 0.0 && yon(c, e, a) * yon(c, e, b) < 0.0) {return 0.0;}
    return std::min({nokta(a, c, e), nokta(b, c, e), nokta(c, a, b), nokta(e, a, b)});
  }
  static bool icinde(const Cokgen & k, double x, double y)
  {
    bool ic = false;
    for (size_t i = 0, j = k.size() - 1; i < k.size(); j = i++) {
      if ((k[i].second > y) != (k[j].second > y) &&
        x < (k[j].first - k[i].first) * (y - k[i].second) / (k[j].second - k[i].second) + k[i].first) {ic = !ic;}
    }
    return ic;
  }
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr grup_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Subscription<Path>::SharedPtr sub_;
  std::vector<Cokgen> c_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr harita_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
};

/// Kapatmanin bitis zamani ve birakma zamani agacin ortak hafizasinda (s)
static double oku(const BT::NodeConfiguration & c, const std::string & ad)
{
  double d = 0.0;
  return c.blackboard->get<double>(ad, d) ? d : 0.0;
}
static void kapaliYayinla(rclcpp::Publisher<geometry_msgs::msg::PointStamped> & p, const rclcpp::Time & t,
  const std::string & cerceve, double x, double y, double sure)
{
  geometry_msgs::msg::PointStamped m;
  m.header.stamp = t; m.header.frame_id = cerceve;
  m.point.x = x; m.point.y = y; m.point.z = sure;
  p.publish(m);
}

class YolAcik : public BT::ConditionNode
{
public:
  YolAcik(const std::string & n, const BT::NodeConfiguration & c)
  : BT::ConditionNode(n, c), node_(c.blackboard->get<rclcpp::Node::SharedPtr>("node")), harita_(node_)
  {
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    pub_ = node_->create_publisher<geometry_msgs::msg::PointStamped>("/kapali_yer", rclcpp::QoS(5).reliable());
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Path>("path"), BT::InputPort<double>("mesafe", 5.0, "yol boyunca, m"),
      BT::InputPort<double>("pay", 0.08, "govde cevresine pay, m"),
      BT::InputPort<double>("kapat", 10.0, "ust uste reddedilen yer kac s kapansin, 0 = hic")};
  }
  BT::NodeStatus tick() override
  {
    Path path;
    if (!getInput("path", path) || path.poses.empty()) {return BT::NodeStatus::FAILURE;}
    geometry_msgs::msg::PoseStamped p;
    geometry_msgs::msg::TransformStamped tr;
    // Harita yoksa ya da eskiyse rotayi bozma: takipcinin kendi carpisma denetimi surer.
    if (!harita_.guncel() ||
      !nav2_util::getCurrentPose(p, *tf_, path.header.frame_id, "base_link", 0.1))
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "YolAcik: yerel harita ya da konum yok");
      return BT::NodeStatus::SUCCESS;
    }
    try {
      tr = tf_->lookupTransform(harita_.cerceve(), path.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::SUCCESS;
    }
    if (bekle_ > 0.0) {                     // yer yeni kapandi: planlayici haritasina islensin (2 Hz), sonra planla
      if (node_->now().seconds() < bekle_) {return BT::NodeStatus::SUCCESS;}
      bekle_ = 0.0;
      return BT::NodeStatus::FAILURE;
    }
    // Denetim 5 Hz: yeni cizilen rota da kapaliysa her 0.2 s'de bir degil, en cok 2 Hz yeniden cizilsin
    if ((node_->now() - rclcpp::Time(path.header.stamp)).seconds() < 0.5) {return BT::NodeStatus::SUCCESS;}
    double mesafe = 5.0, pay = 0.08;
    getInput("mesafe", mesafe); getInput("pay", pay);
    const auto uzak = [&](size_t i) {
        const auto & q = path.poses[i].pose.position;
        return std::hypot(q.x - p.pose.position.x, q.y - p.pose.position.y);
      };
    size_t k = 0;
    for (size_t i = 1; i < path.poses.size(); ++i) {if (uzak(i) < uzak(k)) {k = i;}}
    const double ty = tf2::getYaw(tr.transform.rotation), tc = std::cos(ty), ts = std::sin(ty);
    double yol = 0.0;
    for (size_t i = k; i < path.poses.size(); ++i) {
      const auto & q = path.poses[i].pose;
      double bx = 0.0, by = 0.0;
      if (i > k) {
        const auto & o = path.poses[i - 1].pose.position;
        bx = q.position.x - o.x; by = q.position.y - o.y;
        yol += std::hypot(bx, by);
      }
      if (yol > mesafe) {break;}
      // noktalar ~0.35 m arali: aradaki yarim adima da bak
      for (int y = i > k ? 0 : 1; y < 2; ++y) {
        const double gx = q.position.x - (y ? 0.0 : bx / 2), gy = q.position.y - (y ? 0.0 : by / 2);
        if (harita_.carpar(tc * gx - ts * gy + tr.transform.translation.x,
          ts * gx + tc * gy + tr.transform.translation.y, yaw(q) + ty, pay))
        {
          RCLCPP_INFO(node_->get_logger(), "yeniden plan: %.1f m ileride yol kapali", yol);
          return ret(path, q) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        }
      }
    }
    return BT::NodeStatus::SUCCESS;
  }

private:
  struct Ret {double x, y, t; int n; bool kapandi;};
  /// Reddi kaydeder; ayni yer (1 m) 30 s icinde ikinci kez reddedildiyse kapatir -> true. Kapanmis yere tek ret yeter.
  bool ret(const Path & path, const geometry_msgs::msg::Pose & q)
  {
    double kapat = 10.0;
    getInput("kapat", kapat);
    const rclcpp::Time st = path.header.stamp;
    if (kapat <= 0.0 || st == son_) {return false;}   // plan cizilemediyse eski yol yeniden sayilmasin
    son_ = st;
    const double t = node_->now().seconds(), x = q.position.x + 0.3 * std::cos(yaw(q)), y = q.position.y + 0.3 * std::sin(yaw(q));
    ret_.erase(std::remove_if(ret_.begin(), ret_.end(), [&](const Ret & e) {return t - e.t > 30.0;}), ret_.end());
    auto e = std::find_if(ret_.begin(), ret_.end(), [&](const Ret & o) {return std::hypot(o.x - x, o.y - y) < 1.0;});
    if (e == ret_.end()) {
      ret_.push_back({x, y, t, 1, false});
      return false;
    }
    e->x = x; e->y = y; e->t = t; ++e->n;
    // Baska yol olmadigi icin az once acildiysa yeniden kapatma
    if ((e->n < 2 && !e->kapandi) || t - oku(config(), "kapali_birakildi") < kapat) {return false;}
    e->kapandi = true;
    kapaliYayinla(*pub_, node_->now(), path.header.frame_id, x, y, kapat);
    config().blackboard->set<double>("kapali_bitis", t + kapat);
    config().blackboard->set<double>("kapali_x", x);
    config().blackboard->set<double>("kapali_y", y);
    bekle_ = t + 0.7;
    RCLCPP_INFO(node_->get_logger(), "dar yer %.0f s kapali: (%.1f, %.1f), %d. ret", kapat, x, y, e->n);
    return true;
  }
  rclcpp::Node::SharedPtr node_;
  YerelHarita harita_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
  std::vector<Ret> ret_;
  rclcpp::Time son_{0, 0, RCL_ROS_TIME};
  double bekle_{0.0};
};

class KapaliAc : public BT::StatefulActionNode
{
public:
  KapaliAc(const std::string & n, const BT::NodeConfiguration & c)
  : BT::StatefulActionNode(n, c)
  {
    node_ = c.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    pub_ = node_->create_publisher<geometry_msgs::msg::PointStamped>("/kapali_yer", rclcpp::QoS(5).reliable());
  }
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override
  {
    t_ = node_->now().seconds();
    const double bitis = oku(config(), "kapali_bitis");
    if (bitis <= t_) {return BT::NodeStatus::SUCCESS;}
    // Arac kayarken kapali yer govdenin altinda kalmis olabilir: yakindaysa ilk seferde acma, harita guncellenince yeniden dene
    geometry_msgs::msg::PoseStamped p;
    const bool yakin = nav2_util::getCurrentPose(p, *tf_, "map", "base_link", 0.1) &&
      std::hypot(p.pose.position.x - oku(config(), "kapali_x"), p.pose.position.y - oku(config(), "kapali_y")) < 1.7;
    if (yakin && denenen_ != bitis) {
      denenen_ = bitis;
      return BT::NodeStatus::RUNNING;
    }
    kapaliYayinla(*pub_, node_->now(), "map", 0.0, 0.0, 0.0);
    config().blackboard->set<double>("kapali_bitis", 0.0);
    config().blackboard->set<double>("kapali_birakildi", t_);
    RCLCPP_INFO(node_->get_logger(), "baska yol yok, kapali yer acildi");
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    return node_->now().seconds() - t_ < 0.7 ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
  }
  void onHalted() override {}

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  double t_{0.0}, denenen_{0.0};
};

/// GeriKac: en cok 'mesafe' geri. SinirdanCik: govde plan sinirindaysa en kisa acik yone. Surus drive_on_heading'de.
class GuvenliSur : public nav2_behavior_tree::BtActionNode<nav2_msgs::action::DriveOnHeading>
{
public:
  GuvenliSur(const std::string & n, const BT::NodeConfiguration & c, bool cik)
  : BtActionNode(n, "drive_on_heading", c), cik_(cik), harita_(node_), bolge_(node_)
  {
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<double>("mesafe", 0.9, "en cok, m"), BT::InputPort<double>("hiz", 0.8, "m/s")});
  }
  void on_tick() override
  {
    should_send_goal_ = false;
    double en = 0.9, v = 0.8;
    getInput("mesafe", en); getInput("hiz", v);
    geometry_msgs::msg::PoseStamped p;
    if (!harita_.guncel() || !nav2_util::getCurrentPose(p, *tf_, harita_.cerceve(), "base_link", 0.1)) {
      RCLCPP_WARN(node_->get_logger(), "%s: yerel harita ya da konum yok", name().c_str());
      return;
    }
    const double x = p.pose.position.x, y = p.pose.position.y, h = yaw(p.pose);
    const auto dolu = [&](double s, double pay) {return harita_.carpar(x + s * std::cos(h), y + s * std::sin(h), h, pay);};
    // Duz gidiste yeni temas yalniz one gecen kenardan olur; yandaki ya da arkada kalan engel kipirdamayi engellemez
    const auto uc = [&](double s, double pay) {
        return harita_.kutu(x + s * std::cos(h), y + s * std::sin(h), h, s < 0 ? -0.17 - pay : 0.77, s < 0 ? -0.17 : 0.77 + pay, 0.36);
      };
    // Girilmez bolge: plan bolgeye BOLGE_PAY'dan yakinken cizilemiyor (buyutulmus hucre + 18 cm). Hareket govdeyi bu
    // paydan iceri sokmaz; zaten icerideyse daha da yaklastirmaz. Konum map'te bulunamazsa bolge varken kipirdama
    geometry_msgs::msg::PoseStamped pm;
    const bool bolge_var = bolge_.var();
    if (bolge_var && !nav2_util::getCurrentPose(pm, *tf_, "map", "base_link", 0.1)) {
      RCLCPP_WARN(node_->get_logger(), "%s: map konumu yok, girilmez bolge denetlenemiyor", name().c_str());
      return;
    }
    const bool duvar_var = bolge_.haritaVar() && (bolge_var || nav2_util::getCurrentPose(pm, *tf_, "map", "base_link", 0.1));
    const double mx = pm.pose.position.x, my = pm.pose.position.y, mh = bolge_var || duvar_var ? yaw(pm.pose) : 0.0;
    const auto bolgede = [&](double s) {return bolge_var ? bolge_.say(mx + s * std::cos(mh), my + s * std::sin(mh), mh) : 0;};
    const auto uzak = [&](double s) {return bolge_var ? bolge_.uzak(mx + s * std::cos(mh), my + s * std::sin(mh), mh) : 1e9;};
    const int simdi = bolgede(0.0);
    const double uz0 = uzak(0.0);
    const bool duvar_bak = duvar_var && !bolge_.duvarda(mx, my, mh);      // zaten degiyorsa hareketi kilitleme
    const auto bolge_olur = [&](double s) {
        if (duvar_bak && bolge_.duvarda(mx + s * std::cos(mh), my + s * std::sin(mh), mh)) {return false;}
        const double u = uzak(s);
        return u >= BOLGE_PAY || (u >= uz0 - 0.005 && bolgede(s) <= simdi);
      };
    const bool kenarda = uz0 < BOLGE_PAY;
    bool engelledi = false;
    if (cik_ && !kenarda && !dolu(0.0, 0.24)) {return;}           // sinirda degil, sorun baska
    // Planin 18 cm'si 20 cm'lik hucrelerde: once rahat pay. Komut bittikten sonra ~0.45 s'lik yol daha kayiyor.
    double iyi = 0.0;
    const auto ara = [&](int yon, double pay, bool yalniz_uc) {
        double b = 0.0;
        for (double s = 0.1; s <= en + 1e-6 && !uc(yon * s, 0.10); s += 0.05) {
          bool ok = true;
          for (double k = 0.0; ok && k <= 0.45 * hizi(s, v) + 0.05; k += 0.05) {
            ok = yalniz_uc ? !uc(yon * (s + k), pay) : !dolu(yon * (s + k), pay);
            if (ok && !bolge_olur(yon * (s + k))) {ok = false; engelledi = true;}
          }
          if (ok && cik_ && kenarda) {                // bolgeden uzaklastiran en kisa hareket, paya varinca dur
            const double u = uzak(yon * s);
            if (u >= std::max(uz0, uzak(b)) + 0.02 || bolgede(yon * s) < bolgede(b)) {b = yon * s;}
            if (u >= BOLGE_PAY + 0.02) {break;}
            continue;
          }
          if (ok) {b = yon * s;}
          if (ok && cik_) {break;}
        }
        return b;
      };
    for (const double pay : {0.28, 0.24, 0.20}) {
      iyi = ara(-1, pay, false);
      if (cik_) {
        const double ileri = ara(1, pay, false);
        const double ui = std::min(uzak(ileri), BOLGE_PAY), ug = std::min(uzak(iyi), BOLGE_PAY);
        if (ileri != 0.0 && (iyi == 0.0 || (kenarda && ui > ug + 0.05) || (!(kenarda && ug > ui + 0.05) && ileri <= -iyi))) {
          iyi = ileri;
        }
      }
      if (iyi != 0.0) {break;}
    }
    // Zaten sinirdaysa: arkasi 28 cm acik kaldikca geri gitmek durumu kotulestirmez
    if (iyi == 0.0 && !cik_ && dolu(0.0, 0.20)) {iyi = ara(-1, 0.28, true);}
    if (iyi == 0.0) {
      RCLCPP_INFO(node_->get_logger(), "%s: guvenli yer yok%s, yerinde kaliyor", name().c_str(),
        engelledi ? " (girilmez bolge)" : "");
      return;
    }
    RCLCPP_INFO(node_->get_logger(), "%s: %.2f m %s", name().c_str(), std::fabs(iyi), iyi > 0 ? "ileri" : "geri");
    goal_.target.x = iyi;
    goal_.speed = std::copysign(hizi(std::fabs(iyi), v), iyi);
    goal_.time_allowance = rclcpp::Duration::from_seconds(8.0);
    should_send_goal_ = true;
  }

private:
  static constexpr double BOLGE_PAY = 0.60;
  static double hizi(double s, double v) {return s < 0.5 ? std::min(v, 0.5) : v;}
  bool cik_;
  YerelHarita harita_;
  Bolgeler bolge_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

/// Yol tikaninca geri gitmeden once bir kez yerinden yeni rota denensin mi? Son denemeden beri arac 0.5 m
/// ilerlemediyse ya da sure dolmadiysa FAILURE: ayni yerde yine tikandi, geri git. 20 s sonra eski tikanma
/// unutulur (bir dakika sonra ayni yere donen arac bosuna geri gidiyordu).
/// Ara noktadan hangi yonle gecilecegi onemsizdir ama planlayici hedefteki yone uymak icin geri manevra yapiyordu
/// (2026-12-28: gorev ortasinda cizilen 730 rotanin 528'inde geri parca). Gorev basinda secilen yon, arac baska yerden
/// geliyorsa artik uygun degil. Siradaki noktanin yonu, arac -> nokta -> sonraki nokta ileri yolu en kisa olacak sekilde
/// secilir. Cikti ayri: {goals} degismez, yoksa YeniHedef her seferinde yeni gorev sanir.
class SerbestYon : public BT::SyncActionNode
{
public:
  using Hedefler = std::vector<geometry_msgs::msg::PoseStamped>;
  SerbestYon(const std::string & n, const BT::NodeConfiguration & c)
  : BT::SyncActionNode(n, c), node_(c.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Hedefler>("goals"), BT::OutputPort<Hedefler>("cikti"),
      BT::InputPort<double>("kazanc", 1.0, "yon ancak yolu bu kadar kisaltirsa degisir, m")};
  }
  BT::NodeStatus tick() override
  {
    Hedefler h;
    if (!getInput("goals", h) || h.empty()) {return BT::NodeStatus::FAILURE;}
    double kazanc = 1.0;
    getInput("kazanc", kazanc);
    geometry_msgs::msg::PoseStamped p;
    if (nav2_util::getCurrentPose(p, *tf_, h[0].header.frame_id, "base_link", 0.1)) {
      using yana_kay::Poz;
      const auto poz = [](const geometry_msgs::msg::Pose & q) {return Poz{q.position.x, q.position.y, yaw(q)};};
      const Poz a = poz(p.pose), g = poz(h[0].pose);
      const auto boy = [&](double y) {
          const Poz q{g.x, g.y, y};
          return yana_kay::ileri_yol(a, q, 2.0) + (h.size() > 1 ? yana_kay::ileri_yol(q, poz(h[1].pose), 2.0) : 0.0);
        };
      const double eski = boy(g.h);
      double iyi = eski, yon = g.h;
      for (int i = 1; i < 24; ++i) {
        const double y = g.h + i * M_PI / 12.0, b = boy(y);
        if (b < iyi - 1e-6) {iyi = b; yon = y;}
      }
      if (eski - iyi >= kazanc) {
        h[0].pose.orientation.x = h[0].pose.orientation.y = 0.0;
        h[0].pose.orientation.z = std::sin(yon / 2); h[0].pose.orientation.w = std::cos(yon / 2);
        RCLCPP_INFO(node_->get_logger(), "ara nokta yonu serbest: yol %.1f -> %.1f m", eski, iyi);
      }
    }
    setOutput("cikti", h);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

class IlkTikanma : public BT::ConditionNode
{
public:
  IlkTikanma(const std::string & n, const BT::NodeConfiguration & c)
  : BT::ConditionNode(n, c), node_(c.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  }
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("sure", 8.0, "iki deneme arasi en az, s")};}
  BT::NodeStatus tick() override
  {
    double sure = 8.0;
    getInput("sure", sure);
    geometry_msgs::msg::PoseStamped p;
    if (!nav2_util::getCurrentPose(p, *tf_, "odom", "base_link", 0.1)) {return BT::NodeStatus::FAILURE;}
    const double t = node_->now().seconds(), x = p.pose.position.x, y = p.pose.position.y;
    if (var_ && (t - t_ < sure || (t - t_ < 20.0 && std::hypot(x - x_, y - y_) < 0.5))) {return BT::NodeStatus::FAILURE;}
    var_ = true; t_ = t; x_ = x; y_ = y;
    RCLCPP_INFO(node_->get_logger(), "tikandi: geri gitmeden yeni rota deneniyor");
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  bool var_{false};
  double t_{0.0}, x_{0.0}, y_{0.0};
};

/// Uzerinde engel olan gorev noktasi (2026-12-21): nokta park etmis arabanin ustundeydi, rota cizilemeyip gorev dustu.
/// Arac 'mesafe'den yakinken nokta 'sure' boyunca kapaliysa ara nokta listeden silinir, son nokta /nokta_durumu ile
/// panele bildirilir (panel gorevi bitirir). bekle=true: rota cizilemedi, karar verilene kadar yerinde bekler.
class KapaliNokta : public BT::StatefulActionNode
{
public:
  using Hedefler = std::vector<geometry_msgs::msg::PoseStamped>;
  KapaliNokta(const std::string & n, const BT::NodeConfiguration & c)
  : BT::StatefulActionNode(n, c), node_(c.blackboard->get<rclcpp::Node::SharedPtr>("node")), harita_(node_)
  {
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    pub_ = node_->create_publisher<std_msgs::msg::String>("/nokta_durumu", rclcpp::QoS(5).reliable());
  }
  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<Hedefler>("goals"), BT::InputPort<double>("mesafe", 5.0, "m"),
      BT::InputPort<double>("pay", 0.10, "govde cevresine pay, m"), BT::InputPort<double>("sure", 5.0, "s"),
      BT::InputPort<bool>("bekle", false, "kapali noktada karar verilene kadar bekle")};
  }
  BT::NodeStatus onStart() override {return bak();}
  BT::NodeStatus onRunning() override {return bak();}
  void onHalted() override {}

private:
  BT::NodeStatus bak()
  {
    Hedefler h;
    double mesafe = 5.0, pay = 0.10, sure = 5.0;
    bool bekle = false;
    getInput("mesafe", mesafe); getInput("pay", pay); getInput("sure", sure); getInput("bekle", bekle);
    geometry_msgs::msg::PoseStamped p;
    geometry_msgs::msg::TransformStamped tr;
    if (!getInput("goals", h) || h.empty() || !harita_.guncel() ||
      !nav2_util::getCurrentPose(p, *tf_, h[0].header.frame_id, "base_link", 0.1)) {return BT::NodeStatus::SUCCESS;}
    try {
      tr = tf_->lookupTransform(harita_.cerceve(), h[0].header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::SUCCESS;
    }
    const double ty = tf2::getYaw(tr.transform.rotation), tc = std::cos(ty), ts = std::sin(ty), t = node_->now().seconds();
    size_t k = h.size();
    for (size_t i = 0; i < h.size() && k == h.size(); ++i) {
      const auto & q = h[i].pose;
      if (std::hypot(q.position.x - p.pose.position.x, q.position.y - p.pose.position.y) <= mesafe &&
        harita_.carpar(tc * q.position.x - ts * q.position.y + tr.transform.translation.x,
        ts * q.position.x + tc * q.position.y + tr.transform.translation.y, yaw(q) + ty, pay)) {k = i;}
    }
    if (k == h.size()) {
      t0_ = -1.0;
      return BT::NodeStatus::SUCCESS;
    }
    const double x = h[k].pose.position.x, y = h[k].pose.position.y;
    const bool son = k + 1 == h.size();
    // Baska nokta ya da uzun ara: sayac bastan
    if (t0_ < 0.0 || std::hypot(x - x_, y - y_) > 0.1 || t - gorulen_ > 6.0) {t0_ = t; x_ = x; y_ = y;}
    gorulen_ = t;
    if (t - t0_ < sure) {return bekle ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;}
    if (son && !bekle) {return BT::NodeStatus::SUCCESS;}      // son noktaya rota oldukca yaklasmaya devam
    std_msgs::msg::String m;
    m.data = "{\"x\": " + std::to_string(x) + ", \"y\": " + std::to_string(y) + ", \"son\": " + (son ? "true}" : "false}");
    if (son) {
      if (t - bildirilen_ > 10.0) {
        bildirilen_ = t;
        pub_->publish(m);
        RCLCPP_WARN(node_->get_logger(), "son nokta kapali: (%.1f, %.1f)", x, y);
      }
      // panel gorevi iptal edene kadar kisa bekle; etmezse eskisi gibi kurtarma surer
      return t - t0_ < sure + 2.0 ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
    }
    pub_->publish(m);
    RCLCPP_WARN(node_->get_logger(), "ara nokta kapali, atlandi: (%.1f, %.1f), kalan %zu", x, y, h.size() - 1);
    h.erase(h.begin() + static_cast<std::ptrdiff_t>(k));
    setOutput("goals", h);
    t0_ = -1.0;
    return BT::NodeStatus::SUCCESS;
  }
  rclcpp::Node::SharedPtr node_;
  YerelHarita harita_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  double t0_{-1.0}, gorulen_{0.0}, bildirilen_{-100.0}, x_{0.0}, y_{0.0};
};

/// Engeli ana rotayi bozmadan gecer (2026-12-26, hesap: yana_kay.hpp). Planlayicinin cizdigi rota 'ana' rotadir; yol
/// kapaninca {path} yana kaydirilmis haliyle degistirilir. SUCCESS: izlemeye devam (beklerken de). FAILURE: cozum yok,
/// butun rota yeniden cizilsin (3 s ya da yeni rota gelene kadar surer). Durum /engel_durumu'nda, engel_fren dinler.
class YanaKay : public BT::ConditionNode
{
public:
  YanaKay(const std::string & n, const BT::NodeConfiguration & c)
  : BT::ConditionNode(n, c), node_(c.blackboard->get<rclcpp::Node::SharedPtr>("node")), harita_(node_), bolge_(node_)
  {
    tf_ = c.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    pub_ = node_->create_publisher<std_msgs::msg::String>("/engel_durumu", rclcpp::QoS(5).reliable());
    yana_kay::Ayar a;
    getInput("en_yana", a.en_yana); getInput("bekle", a.bekle); getInput("en_geri", a.en_geri);
    k_ = yana_kay::Kaydirici(a);
  }
  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<Path>("path"), BT::InputPort<double>("en_yana", 2.0, "en cok yana kayma, m"),
      BT::InputPort<double>("bekle", 1.5, "gecis yoksa bekleme, s"),
      BT::InputPort<double>("en_geri", 2.0, "tek geri cekilme, m")};
  }
  BT::NodeStatus tick() override
  {
    Path path;
    if (!getInput("path", path) || path.poses.size() < 2) {return BT::NodeStatus::FAILURE;}
    const double t = node_->now().seconds();
    const rclcpp::Time st = path.header.stamp;
    if (st != son_) {                       // planlayicidan yeni rota
      son_ = st;
      birak_ = 0.0;
      yana_kay::Yol y;
      for (const auto & q : path.poses) {y.push_back({q.pose.position.x, q.pose.position.y, yaw(q.pose)});}
      k_.ana(y);
    }
    if (t < birak_) {return BT::NodeStatus::FAILURE;}
    geometry_msgs::msg::PoseStamped p;
    geometry_msgs::msg::TransformStamped tr;
    if (!harita_.guncel() || !nav2_util::getCurrentPose(p, *tf_, path.header.frame_id, "base_link", 0.1)) {
      return BT::NodeStatus::FAILURE;       // YolAcik kendi kuraliyla karar verir (veri yoksa rotayi bozmaz)
    }
    try {
      tr = tf_->lookupTransform(harita_.cerceve(), path.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::FAILURE;
    }
    const double ty = tf2::getYaw(tr.transform.rotation), tc = std::cos(ty), ts = std::sin(ty);
    const auto bosluk = [&](const yana_kay::Poz & q) {
        return harita_.bosluk(tc * q.x - ts * q.y + tr.transform.translation.x,
                 ts * q.x + tc * q.y + tr.transform.translation.y, q.h + ty);
      };
    const yana_kay::Poz arac{p.pose.position.x, p.pose.position.y, yaw(p.pose)};
    const bool bolge_var = bolge_.var();
    const double sinir = bolge_var ? std::min(BOLGE_PAY, bolge_.uzak(arac.x, arac.y, arac.h) - 0.005) : 0.0;
    const bool duvar_bak = bolge_.haritaVar() && !bolge_.duvarda(arac.x, arac.y, arac.h);
    const auto yasak = [&](const yana_kay::Poz & q) {
        return (bolge_var && bolge_.uzak(q.x, q.y, q.h) < sinir) || (duvar_bak && bolge_.duvarda(q.x, q.y, q.h));
      };
    // Kayilan yol cizildikten sonra konum duzelince bolgeye yaklasmis olabilir: 35 cm'den yakinsa yol gecersiz
    const auto yasak_sert = [&](const yana_kay::Poz & q) {
        return bolge_var && bolge_.uzak(q.x, q.y, q.h) < std::min(0.35, sinir - 0.02);
      };

    const auto d = k_.adim(t, arac, hiz(config()), bosluk, yasak, yasak_sert);
    using D = yana_kay::Durum;
    if (d == D::KAYDI || d == D::GERI_CEKILDI) {
      Path y;
      y.header = path.header;
      y.header.stamp = node_->now();
      for (const auto & q : k_.yol()) {
        geometry_msgs::msg::PoseStamped s;
        s.header = y.header;
        s.pose.position.x = q.x; s.pose.position.y = q.y;
        s.pose.orientation.z = std::sin(q.h / 2); s.pose.orientation.w = std::cos(q.h / 2);
        y.poses.push_back(s);
      }
      son_ = y.header.stamp;                // kendi rotamiz: 'ana' sayma
      setOutput("path", y);
      RCLCPP_INFO(node_->get_logger(), "engel %.1f m: %s, %.1f m %s", k_.engele(),
        d == D::KAYDI ? "yana kayiyor" : "geri cekilip kayiyor", std::fabs(k_.yana()), k_.yana() > 0 ? "sola" : "saga");
    } else if (d == D::BEKLIYOR && onceki_ != D::BEKLIYOR) {
      RCLCPP_INFO(node_->get_logger(), "engel %.1f m: gecis yok, bekliyor", k_.engele());
    } else if (d == D::COZUM_YOK) {
      RCLCPP_INFO(node_->get_logger(), "engel %.1f m: yana gecis yok, butun rota yeniden", k_.engele());
      birak_ = t + 3.0;
    }
    onceki_ = d;
    std_msgs::msg::String m;
    m.data = std::string("{\"durum\": \"") + (d == D::BEKLIYOR ? "bekle" : k_.geride() ? "geri" : k_.kayik() ? "yana" : "") +
      "\", \"mesafe\": " + (k_.engele() < 0.0 ? std::string("null") : std::to_string(k_.engele())) +
      ", \"dar\": " + (k_.dar() ? "true" : "false") + ", \"bosluk\": " + std::to_string(k_.bosluk()) +
      ", \"bosluga\": " + std::to_string(k_.bosluga()) +
      ", \"yakina\": " + (k_.yakina() < 0.0 ? std::string("null") : std::to_string(k_.yakina())) + "}";
    pub_->publish(m);
    return d == D::COZUM_YOK ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  }

private:
  static constexpr double BOLGE_PAY = 0.60;   // planlayici 0.5-0.6 m istiyor; 0.45te rota cizilemeyen yere kayiyordu (2026-12-26)
  rclcpp::Node::SharedPtr node_;
  YerelHarita harita_;
  Bolgeler bolge_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  yana_kay::Kaydirici k_;
  yana_kay::Durum onceki_{yana_kay::Durum::DEVAM};
  rclcpp::Time son_{0, 0, RCL_ROS_TIME};
  double birak_{0.0};
};

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<YanaKay>("YanaKay");
  factory.registerNodeType<KapaliNokta>("KapaliNokta");
  factory.registerNodeType<IlkTikanma>("IlkTikanma");
  factory.registerNodeType<SerbestYon>("SerbestYon");
  factory.registerNodeType<YolAcik>("YolAcik");
  factory.registerNodeType<KapaliAc>("KapaliAc");
  factory.registerBuilder<GuvenliSur>("GeriKac", [](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<GuvenliSur>(n, c, false);
    });
  factory.registerBuilder<GuvenliSur>("SinirdanCik", [](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<GuvenliSur>(n, c, true);
    });
  factory.registerNodeType<YolTemizle>("YolTemizle");
  factory.registerNodeType<YeniHedef>("YeniHedef");
  factory.registerNodeType<YoldaMi>("YoldaMi");
}
