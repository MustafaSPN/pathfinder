// SmacPlannerHybrid'in ayni surecte iki kez guvenle calisan hali (2026-12-28).
//
// nav2_smac_planner 1.1.20 arama tablolarini (hareket adimlari, izgara boyu, mesafe tablosu) static tutar ve yalniz
// harita boyu degisince yeniden kurar. GridBased (20 cm) ile Kaba (40 cm) ayni surecte olunca Kaba bir kez calistiktan
// sonra GridBased onun tablolariyla ariyordu: uzun rotalar bulunmuyor ya da hedeften 125 m uzakta bitiyordu.
// Burada her planlayici kendi tablolarini saklar, sira ona gelince geri koyar. Ek olarak hedefe varmayan rota reddedilir.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "ince_arama.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"

namespace rover_planlayici
{
using nav2_smac_planner::NodeHybrid;

/// Kameranin son 10 dk'da bos gordugu ve aracin gectigi yerler (harita cercevesi, 20 cm). Arkada kamera yok: gorulmemis yere
/// geri gitmek pahali sayilir (2026-12-30: sanal arac kalkarken arkasinda duran, hic gorulmemis engele degdi).
class Gorulen
{
public:
  void kur(double x0, double y0, int w, int h) {std::lock_guard<std::mutex> k(m_); x0_ = x0; y0_ = y0; w_ = w; h_ = h; v_.assign(size_t(w) * h, 0);}
  bool kurulu() const {return w_ > 0;}
  void isaretle(const sensor_msgs::msg::LaserScan & s, double x, double y, double h, double t)
  {
    std::lock_guard<std::mutex> k(m_);
    if (std::hypot(x - sx_, y - sy_) > 2.0) {std::fill(v_.begin(), v_.end(), 0);}      // konum sicradi: eski bilgi baska yere ait
    sx_ = x; sy_ = y; son_ = uint32_t(t);
    const double c = std::cos(h), n = std::sin(h);
    for (double a = -0.27; a <= 0.88; a += 0.1) {for (double b = -0.42; b <= 0.43; b += 0.1) {koy(x + c * a - n * b, y + n * a + c * b);}}
    for (size_t i = 0; i < s.ranges.size(); ++i) {
      const float r = s.ranges[i];
      if (std::isnan(r)) {continue;}
      const double a = h + s.angle_min + i * s.angle_increment, son = std::min(double(r), 5.0);
      for (double u = 0.9; u < son; u += 0.15) {koy(x + u * std::cos(a), y + u * std::sin(a));}
    }
  }
  /// Arac bu pozdayken arka kenarinin 10 cm gerisinin gorulmemis kismi, 0..1
  double arka(double x, double y, double h)
  {
    std::lock_guard<std::mutex> k(m_);
    if (w_ == 0) {return 0.0;}
    int n = 0;
    for (int b = -1; b <= 1; ++b) {
      const double px = x - 0.27 * std::cos(h) - 0.3 * b * std::sin(h), py = y - 0.27 * std::sin(h) + 0.3 * b * std::cos(h);
      const int i = int(std::floor((px - x0_) / 0.2)), j = int(std::floor((py - y0_) / 0.2));
      const bool ic = i >= 0 && j >= 0 && i < w_ && j < h_;
      n += !(ic && v_[size_t(j) * w_ + i] && son_ - v_[size_t(j) * w_ + i] < 600);
    }
    return n / 3.0;
  }

private:
  void koy(double x, double y)
  {
    const int i = int(std::floor((x - x0_) / 0.2)), j = int(std::floor((y - y0_) / 0.2));
    if (i >= 0 && j >= 0 && i < w_ && j < h_) {v_[size_t(j) * w_ + i] = son_;}
  }
  std::mutex m_;
  std::vector<uint32_t> v_;
  double x0_{0}, y0_{0}, sx_{0}, sy_{0};
  int w_{0}, h_{0};
  uint32_t son_{0};
};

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
    genel_ = harita;
    tf_ = tf;
    denetle_ = ad == "GridBased";
    dugum_ = dugum.lock();
    const auto ayar = [&](const std::string & a, auto & v) {      // uc iyilestirme ayri ayri kapatilabilir
        const std::string t = "rover_" + a;
        if (!dugum_->has_parameter(t)) {dugum_->declare_parameter(t, v);}
        dugum_->get_parameter(t, v);
      };
    ayar("dar_once", dar_once_); ayar("az_hamle", az_hamle_); ayar("kor_ceza", kor_ceza_);
    grup_ = dugum_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    exec_.add_callback_group(grup_, dugum_->get_node_base_interface());
    ops_.callback_group = grup_;
    yerel_sub_ = dugum_->create_subscription<nav2_msgs::msg::Costmap>("/local_costmap/costmap_raw", rclcpp::QoS(1).transient_local().reliable(),
        [this](nav2_msgs::msg::Costmap::SharedPtr m) {yerel_ = m;}, ops_);
    SmacPlannerHybrid::configure(dugum, ad, tf, harita);
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef) override
  {
    return denetle_ ? sec(bas, hedef) : temel(bas, hedef);
  }

  nav_msgs::msg::Path temel(const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef)
  {
    std::lock_guard<std::mutex> k(kilit());
    // Az once ayni yerden uzun arayip bulamadiysa ve cevredeki engeller azalmadiysa yeniden arama (2026-12-30: gorevlerde
    // 37 kez 4'er s bosa aradi; agacin iki kolu ayni rotayi ust uste istiyor)
    const int dolu = hafiza_ ? say(bas.pose.position.x, bas.pose.position.y) : 0;
    const auto simdi = std::chrono::steady_clock::now();
    if (hafiza_ && atla(bas, hedef, dolu, 15.0))
    {
      RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"), "%s: ayni yerden az once bulunamadi, atlandi", ad_.c_str());
      nav_msgs::msg::Path bos;
      bos.header.frame_id = genel_->getGlobalFrameID();
      return bos;
    }
    if (!bagli(bas, hedef, EN_YARI)) {              // arama 2-4 s surup yine bulamayacakti
      RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"), "%s: 20 cm haritada gecit kapali, aranmadi", ad_.c_str());
      nav_msgs::msg::Path bos;
      bos.header.frame_id = genel_->getGlobalFrameID();
      return bos;
    }
    if (sahip() != this) {
      if (sahip()) {sahip()->sakla();}
      koy();
      sahip() = this;
    }
    nav_msgs::msg::Path yol;
    try {
      yol = SmacPlannerHybrid::createPlan(bas, hedef);
    } catch (...) {
      if (hafiza_) {red_ = false;}
      throw;
    }
    if (hafiza_) {
      yaz(bas, hedef, dolu, yol.poses.empty() && std::chrono::duration<double>(std::chrono::steady_clock::now() - simdi).count() > 1.0);
    }
    if (!yol.poses.empty()) {
      const auto & s = yol.poses.back().pose.position;
      const double d = std::hypot(s.x - hedef.pose.position.x, s.y - hedef.pose.position.y);
      if (d > EN_COK_UZAK) {
        RCLCPP_ERROR(rclcpp::get_logger("rover_planlayici"), "%s: rota hedefin %.1f m uzaginda bitiyor, reddedildi", ad_.c_str(), d);
        yol.poses.clear();                // planner_server bos rotayi basarisiz sayar, agac yedege gecer
      }
    }
    if (denetle_ && !yol.poses.empty()) {
      const double e = inceBosluk(yol);
      if (e < 0.10) {
        RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"), "%s: rota 5 cm haritada engele %.2f m, reddedildi", ad_.c_str(), e);
        yol.poses.clear();
      }
    }
    return yol;
  }

protected:
  /// Ince planlayicinin ikinci rotasi; genis: bolge payi hep 0.60 m, az hamle
  using Yedek = std::function<nav_msgs::msg::Path(const geometry_msgs::msg::PoseStamped &, const geometry_msgs::msg::PoseStamped &, bool)>;
  static Yedek & yedek() {static Yedek y; return y;}
  static Gorulen & gorulen() {static Gorulen g; return g;}

  /// Rotanin bedeli (m): yol + 2 x geri + 3 x yon degisimi + gorulmemis yere geri
  static double bedel(const nav_msgs::msg::Path & y, double ceza, int & degisim, double & kor)
  {
    double L = 0.0, geri = 0.0;
    int once = 0;
    degisim = 0; kor = 0.0;
    for (size_t i = 0; i + 1 < y.poses.size(); ++i) {
      const auto & a = y.poses[i].pose, & b = y.poses[i + 1].pose;
      const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y, l = std::hypot(dx, dy), h = tf2::getYaw(a.orientation);
      if (l < 1e-3) {continue;}
      const int yon = dx * std::cos(h) + dy * std::sin(h) < 0.0 ? -1 : 1;
      L += l;
      if (yon < 0) {geri += l; kor += l * gorulen().arka(b.position.x, b.position.y, tf2::getYaw(b.orientation));}
      degisim += once && yon != once;
      once = yon;
    }
    return L + 2.0 * geri + 3.0 * degisim + ceza * kor;
  }

  using Yol = nav_msgs::msg::Path;
  using PozS = geometry_msgs::msg::PoseStamped;
  using Iyi = std::function<Yol(Yol, const PozS &, const PozS &, int)>;
  static Iyi & iyilestir() {static Iyi y; return y;}

  /// GridBased: dar yerde once ince arama (genel arama orada 3-4 s bosa suruyordu), sonra genel plan + sadelestirme
  Yol sec(const PozS & bas0, const PozS & hedef)
  {
    const PozS bas = ekle_bas(bas0);
    Yol y;
    if (dar_once_ && yedek() && bagli(bas, hedef, EN_YARI) && !bagli(bas, hedef, 0.57)) {y = yedek()(bas, hedef, false);}
    if (y.poses.empty()) {
      y = temel(bas, hedef);
      if (!y.poses.empty() && iyilestir()) {y = iyilestir()(y, bas, hedef, 0);}
    }
    bitti(y, hedef);
    return y;
  }

  /// Cok noktali gorevde ayaklar arka arkaya planlanir ama her ayak bir oncekinin ISTENEN varis acisindan baslatilir; rota oraya
  /// baska aciyla vardiysa arada aci sicramasi olurdu. Ayak, oncekinin gercekten bittigi pozdan baslar.
  struct Uc {PozS hedef, uc; std::chrono::steady_clock::time_point t; bool var{false};};
  static Uc & son() {static Uc u; return u;}
  static PozS ekle_bas(const PozS & b)
  {
    const auto & u = son();
    if (!u.var || std::chrono::steady_clock::now() - u.t > std::chrono::seconds(12) ||
      std::hypot(b.pose.position.x - u.hedef.pose.position.x, b.pose.position.y - u.hedef.pose.position.y) > 0.02 ||
      std::fabs(std::remainder(tf2::getYaw(b.pose.orientation) - tf2::getYaw(u.hedef.pose.orientation), 2 * M_PI)) > 0.02) {return b;}
    PozS q = b;
    q.pose = u.uc.pose;
    return q;
  }
  static void bitti(const Yol & y, const PozS & hedef)
  {
    son().var = !y.poses.empty();
    if (son().var) {son().hedef = hedef; son().uc = y.poses.back(); son().t = std::chrono::steady_clock::now();}
  }
  bool dar_once_{true}, az_hamle_{true};
  double kor_ceza_{0.0};      // denendi, bekleme iki katina cikti (2026-12-30): kapali

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> genel_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr dugum_;
  rclcpp::CallbackGroup::SharedPtr grup_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::SubscriptionOptions ops_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr yerel_sub_;
  nav2_msgs::msg::Costmap::SharedPtr yerel_;
  bool hafiza_{true};
  bool denetle_{false};                   // yalniz GridBased: rota 20 cm haritada acik, 5 cm haritada panoya degiyordu (2026-12-30)

  /// Son "sn" saniyede ayni yerden ayni hedefe uzun arayip bulamadi ve cevredeki engeller azalmadi mi
  bool atla(const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef, int dolu, double sn) const
  {
    const auto & a = red_bas_.pose, & h = red_hedef_.pose;
    return red_ && std::chrono::duration<double>(std::chrono::steady_clock::now() - red_t_).count() < sn && dolu > red_dolu_ - 3 &&
           std::hypot(bas.pose.position.x - a.position.x, bas.pose.position.y - a.position.y) < 0.5 &&
           std::fabs(std::remainder(tf2::getYaw(bas.pose.orientation) - tf2::getYaw(a.orientation), 2 * M_PI)) < 0.3 &&
           std::hypot(hedef.pose.position.x - h.position.x, hedef.pose.position.y - h.position.y) < 1.0;
  }
  void yaz(const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef, int dolu, bool red)
  {
    red_ = red;
    if (red) {red_bas_ = bas; red_hedef_ = hedef; red_t_ = std::chrono::steady_clock::now(); red_dolu_ = dolu;}
  }
  /// Cevredeki (10 m) gecilmez hucre sayisi
  int say(double x, double y)
  {
    auto * c = genel_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> k(*c->getMutex());
    int i0, j0, i1, j1, n = 0;
    c->worldToMapEnforceBounds(x - 10, y - 10, i0, j0);
    c->worldToMapEnforceBounds(x + 10, y + 10, i1, j1);
    for (int j = j0; j <= j1; ++j) {for (int i = i0; i <= i1; ++i) {n += c->getCost(i, j) == nav2_costmap_2d::LETHAL_OBSTACLE;}}
    return n;
  }

private:
  /// Arac eninin sigabilecegi hucrelerle bas ile hedef birbirine bagli mi. Kesin degil: "hayir" derse Smac da bulamaz.
  bool bagli(const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef, double yari)
  {
    auto * c = genel_->getCostmap();
    std::vector<uint8_t> k;
    int w, h, bi, bj, hi, hj;
    double r;
    {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> kl(*c->getMutex());
      w = c->getSizeInCellsX(); h = c->getSizeInCellsY(); r = c->getResolution();
      c->worldToMapEnforceBounds(bas.pose.position.x, bas.pose.position.y, bi, bj);
      c->worldToMapEnforceBounds(hedef.pose.position.x, hedef.pose.position.y, hi, hj);
      k.assign(size_t(w) * h, 0);
      const unsigned char * m = c->getCharMap();
      const int n = int(yari / r);
      std::vector<std::pair<int, int>> dk;
      for (int j = -n; j <= n; ++j) {for (int i = -n; i <= n; ++i) {if (std::hypot(i, j) * r <= yari) {dk.push_back({i, j});}}}
      const auto yakin = [&](int i, int j, int a, int b, double m_) {return std::hypot(i - a, j - b) * r < m_;};
      for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
          if (m[size_t(j) * w + i] != nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
          k[size_t(j) * w + i] = 1;
          // Kalkis ve varis cevresinde arac engele yandan yakin durabilir: yalniz engelin kendisi kapali
          if (yakin(i, j, bi, bj, 1.2) || yakin(i, j, hi, hj, 1.8)) {continue;}
          for (const auto & q : dk) {
            const int a = i + q.first, b = j + q.second;
            if (a >= 0 && b >= 0 && a < w && b < h) {k[size_t(b) * w + a] = 1;}
          }
        }
      }
    }
    const int nv = int(1.0 / r);                       // planlayici hedefin 1 m yakinina da razi
    std::vector<int> q{bj * w + bi};
    k[q[0]] = 2;
    for (size_t s = 0; s < q.size(); ++s) {
      const int i = q[s] % w, j = q[s] / w;
      if (std::abs(i - hi) <= nv && std::abs(j - hj) <= nv) {return true;}
      for (int a = 0; a < 9; ++a) {
        const int x = i + a % 3 - 1, y = j + a / 3 - 1;
        if (x < 0 || y < 0 || x >= w || y >= h || k[size_t(y) * w + x]) {continue;}
        k[size_t(y) * w + x] = 2;
        q.push_back(y * w + x);
      }
    }
    return false;
  }

  /// Rotanin ilk 6 m'sinde govdenin yerel (5 cm) haritadaki engellere en kucuk uzakligi; bakilamiyorsa 9
  double inceBosluk(const nav_msgs::msg::Path & yol)
  {
    exec_.spin_some();
    if (!yerel_ || (dugum_->now() - rclcpp::Time(yerel_->header.stamp)).seconds() > 2.0) {return 9.0;}
    geometry_msgs::msg::TransformStamped tr;
    try {
      tr = tf_->lookupTransform(yerel_->header.frame_id, yol.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return 9.0;
    }
    const auto & m = yerel_->metadata;
    ince::Izgara g;
    g.kur(m.size_x, m.size_y, m.resolution, m.origin.position.x, m.origin.position.y, 1e9f);
    bool var = false;
    for (size_t i = 0; i < g.v.size(); ++i) {if (yerel_->data[i] == nav2_costmap_2d::LETHAL_OBSTACLE) {g.v[i] = 0.0f; var = true;}}
    if (!var) {return 9.0;}
    ince::uzaklik(g);
    const double ty = tf2::getYaw(tr.transform.rotation), tc = std::cos(ty), ts = std::sin(ty);
    double en = 9.0, L = 0.0, ilk = 9.0;
    for (size_t i = 0; i < yol.poses.size() && L < 6.0; ++i) {
      const auto & a = yol.poses[i].pose;
      if (i) {L += std::hypot(a.position.x - yol.poses[i - 1].pose.position.x, a.position.y - yol.poses[i - 1].pose.position.y);}
      const double h = tf2::getYaw(a.orientation), c = std::cos(h), s = std::sin(h);
      double e = 9.0;
      for (int u = 0; u <= 8; ++u) {
        for (int v = -2; v <= 2; ++v) {
          const double bx = -0.17 + u * 0.1175, by = v * 0.16, x = a.position.x + c * bx - s * by, y = a.position.y + s * bx + c * by;
          e = std::min(e, double(g.oku(tc * x - ts * y + tr.transform.translation.x, ts * x + tc * y + tr.transform.translation.y, 9.0f)));
        }
      }
      if (i == 0) {ilk = e;}
      // Arac zaten dardaysa kalkistaki yakinlik rotanin kusuru degil
      if (L < 1.0 && e >= ilk - 0.01) {continue;}
      en = std::min(en, e);
    }
    return en;
  }
  static constexpr double EN_YARI = 0.50;         // m; yarim en 0.32 + footprint_padding 0.10 + kare payi (kayittaki 9 anda Smac ile ayni sonuc)
  bool red_{false};
  geometry_msgs::msg::PoseStamped red_bas_, red_hedef_;
  std::chrono::steady_clock::time_point red_t_;
  int red_dolu_{0};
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

/// Dar yer planlayicisi (2026-12-30): 20 cm haritada rota yoksa aracin cevresinde 5 cm'lik yerel haritayla gecidi arar,
/// 8 m ileride genel rotaya baglar. Bolge payi RTK Fixed iken 0.40 m (kullanici karari, 2026-12-30), degilse 0.60 m; engel payi 0.12 m; agacta GridBased'den sonra denenir.
class Ince : public AyriHibrit
{
public:
  ~Ince() override {yedek() = nullptr; iyilestir() = nullptr;}

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & dugum, std::string ad, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> harita) override
  {
    AyriHibrit::configure(dugum, ad, tf, harita);
    hafiza_ = false;                      // cikislari tek tek dener
    yedek() = [this](const auto & b, const auto & h, bool genis) {
        exec_.spin_some();
        genis_ = genis;
        bitis_ = std::chrono::steady_clock::now() + std::chrono::seconds(genis ? 1 : 5);
        auto y = incele(b, h, 0);
        genis_ = false;
        return y;
      };
    iyilestir() = [this](Yol y, const auto & b, const auto & h, int halka) {
        if (halka == 0) {exec_.spin_some(); bitis_ = std::chrono::steady_clock::now() + std::chrono::seconds(3);}
        return sade(std::move(y), b, h, halka);
      };
    if (kor_ceza_ > 0.0) {
      auto * c = genel_->getCostmap();
      gor_sub_ = dugum_->create_subscription<sensor_msgs::msg::LaserScan>("/oak/scan", rclcpp::QoS(2).best_effort(),
          [this, c](sensor_msgs::msg::LaserScan::SharedPtr m) {
            const int w = int(c->getSizeInMetersX() / 0.2) + 1, h = int(c->getSizeInMetersY() / 0.2) + 1;
            if (w != gw_ || h != gh_ || c->getOriginX() != gx_ || c->getOriginY() != gy_) {
              gw_ = w; gh_ = h; gx_ = c->getOriginX(); gy_ = c->getOriginY();
              gorulen().kur(gx_, gy_, w, h);
            }
            try {
              const auto t = tf_->lookupTransform(genel_->getGlobalFrameID(), "base_link", tf2::TimePointZero);
              gorulen().isaretle(*m, t.transform.translation.x, t.transform.translation.y, tf2::getYaw(t.transform.rotation), rclcpp::Time(m->header.stamp).seconds());
            } catch (const tf2::TransformException &) {}
          });
    }
    const auto & o = ops_;
    const auto q = rclcpp::QoS(1).transient_local().reliable();
    bolge_sub_ = dugum_->create_subscription<nav_msgs::msg::Path>("/girilmez_bolgeler", q,
        [this](nav_msgs::msg::Path::SharedPtr m) {
          bolge_.clear();
          bolge_geldi_ = true;
          double z = -1.0;
          for (const auto & p : m->poses) {
            if (bolge_.empty() || p.pose.position.z != z) {bolge_.emplace_back(); z = p.pose.position.z;}
            bolge_.back().push_back({p.pose.position.x, p.pose.position.y});
          }
        }, o);
    fix_sub_ = dugum_->create_subscription<sensor_msgs::msg::NavSatFix>("/fix", rclcpp::QoS(1).best_effort(),
        [this](sensor_msgs::msg::NavSatFix::SharedPtr m) {fix_ = m;}, o);
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & bas0, const geometry_msgs::msg::PoseStamped & hedef) override
  {
    const PozS bas = ekle_bas(bas0);
    auto y = plan(bas, hedef);
    bitti(y, hedef);
    return y;
  }

private:
  Yol plan(const PozS & bas, const PozS & hedef)
  {
    geometry_msgs::msg::PoseStamped arac;
    // Ara noktalardan sonraki ayaklar aractan uzakta baslar: once genel plan. Gecidin otesine gidip donen gorevde bu ayak
    // da kapali cikiyor, butun gorev rotasiz kaliyordu (2026-12-30, 2 dk) -> genel plan yoksa asagidaki arama
    const bool uzak = !genel_->getRobotPose(arac) || std::hypot(arac.pose.position.x - bas.pose.position.x,
        arac.pose.position.y - bas.pose.position.y) > 1.0;
    if (uzak) {
      auto y = temel(bas, hedef);
      if (!y.poses.empty()) {return iyilestir()(y, bas, hedef, 0);}
    }
    nav_msgs::msg::Path yol;
    yol.header.frame_id = genel_->getGlobalFrameID();
    yol.header.stamp = dugum_->now();
    exec_.spin_some();
    // 5 s: agacin ikinci kolu ayni aramayi yinelemesin; onundeki kisi cekilince hemen yeniden baksin diye kisa
    const int engeller = say(bas.pose.position.x, bas.pose.position.y);
    if (atla(bas, hedef, engeller, 5.0)) {
      RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"), "ince arama: ayni yerden az once bulunamadi, atlandi");
      return yol;
    }
    bitis_ = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    yol = incele(bas, hedef, 0);
    yaz(bas, hedef, engeller, yol.poses.empty() && std::chrono::steady_clock::now() > bitis_ - std::chrono::seconds(4));
    return yol;
  }

  /// Rotanin basindaki ve sonundaki kisa ileri-geri dizilerini ince aramayla yeniden cizer, ucuzsa onu alir.
  /// Smac yon degisimine bedel yazmiyor, varis acisini tutturmak icin 0.7 m'lik 5-10 hamle diziyordu (2026-12-30).
  Yol sade(Yol y, const PozS & bas, const PozS & hedef, int halka)
  {
    const int N = int(y.poses.size());
    if (N < 5 || halka > 2 || std::chrono::steady_clock::now() > bitis_) {return y;}
    std::vector<double> S(N, 0.0);
    std::vector<int> don;                             // yon degisim noktalari
    int once = 0;
    for (int i = 0; i + 1 < N; ++i) {
      const auto & a = y.poses[i].pose, & b = y.poses[i + 1].pose;
      const double dx = b.position.x - a.position.x, dy = b.position.y - a.position.y, l = std::hypot(dx, dy), h = tf2::getYaw(a.orientation);
      S[i + 1] = S[i] + l;
      if (l < 1e-3) {continue;}
      const int yon = dx * std::cos(h) + dy * std::sin(h) < 0.0 ? -1 : 1;
      if (once && yon != once) {don.push_back(i);}
      once = yon;
    }
    int n, n2;
    double k, k2, b = bedel(y, kor_ceza_, n, k);
    const auto dene = [&](int kes, const char * ad) {
        const bool g = genis_;
        genis_ = true;
        const PozS & s = kes ? y.poses[kes] : bas;
        Yol z = incele(s, hedef, halka + 1);
        genis_ = g;
        if (z.poses.empty()) {return;}
        if (kes) {z.poses.insert(z.poses.begin(), y.poses.begin(), y.poses.begin() + kes);}
        const double b2 = bedel(z, kor_ceza_, n2, k2);
        const bool al = b2 < b - 2.0;
        RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"), "sadelestirme (%s): %d hamle, gorulmemis geri %.1f m, bedel %.0f -> %d, %.1f, %.0f %s",
          ad, n, k, b, n2, k2, b2, al ? "alindi" : "birakildi");
        if (al) {y = z; b = b2; n = n2; k = k2;}
      };
    const auto say_ara = [&](double p, double q) {return std::count_if(don.begin(), don.end(), [&](int i) {return S[i] >= p && S[i] <= q;});};
    const double L = S[N - 1];
    if (az_hamle_ && L > 12.0 && say_ara(L - 10.0, L) >= 2) {
      // Kesim: son dizinin ilk donusunden en az 3 m once, hedefe 9.5 m'den yakin (pencere 10 m)
      int kes = 0;
      const int ilk = *std::find_if(don.begin(), don.end(), [&](int i) {return S[i] >= L - 10.0;});
      for (int i = 1; i < ilk; ++i) {
        const auto & p = y.poses[i].pose.position;
        if (S[ilk] - S[i] >= 2.0 && std::hypot(p.x - hedef.pose.position.x, p.y - hedef.pose.position.y) > 7.0) {kes = i;}
      }
      if (kes > 0) {dene(kes, "son");}
    }
    if ((az_hamle_ && say_ara(0.0, 10.0) >= 2) || (kor_ceza_ > 0.0 && k > 0.2)) {dene(0, "bas");}
    return y;
  }

  /// bas'tan 8 m'ye kadar ince arama, oradan genel plan; genel plan yoksa cikistan bir ince arama daha (en cok 4 halka)
  nav_msgs::msg::Path incele(const geometry_msgs::msg::PoseStamped & bas, const geometry_msgs::msg::PoseStamped & hedef, int halka)
  {
    nav_msgs::msg::Path yol;
    yol.header.frame_id = genel_->getGlobalFrameID();
    yol.header.stamp = dugum_->now();
    if (!bolge_geldi_) {return ret(yol, "girilmez bolgeler gelmedi");}
    if (!yerel_ || (halka == 0 && (dugum_->now() - rclcpp::Time(yerel_->header.stamp)).seconds() > 2.0)) {return ret(yol, "yerel harita yok");}
    geometry_msgs::msg::TransformStamped tr;
    try {
      tr = tf_->lookupTransform(yerel_->header.frame_id, yol.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return ret(yol, "konum yok");
    }
    const auto t0 = std::chrono::steady_clock::now();
    const ince::Poz s{bas.pose.position.x, bas.pose.position.y, tf2::getYaw(bas.pose.orientation)};
    const double gx = hedef.pose.position.x, gy = hedef.pose.position.y;
    ince::Izgara kaba, yakin;                       // kaba: hedefe uzaklik, yakin: genel haritadaki engeller
    std::vector<char> dolu;
    ince::Arama ar;
    const bool sabit = fix_ && fix_->status.status == 2 && std::fabs((dugum_->now() - rclcpp::Time(fix_->header.stamp)).seconds()) < 2.0;
    ar.a.bolge_pay = sabit && !genis_ ? 0.40 : 0.60;
    if (genis_) {ar.a.degisim = 3.0; ar.a.uzak = 0.60; ar.a.sure = 1.0;}
    ar.a.gorulmedi = kor_ceza_;
    ar.arka = [](const ince::Poz & p) {return gorulen().arka(p.x, p.y, p.h);};
    ar.kus = std::hypot(gx - s.x, gy - s.y);
    const double w = ar.a.yari;
    {
      auto * c = genel_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> k(*c->getMutex());
      const double r = c->getResolution();
      const auto kes = [&](ince::Izgara & g, double ax, double ay, double bx, double by, float ilk) {
          int i0, j0, i1, j1;
          c->worldToMapEnforceBounds(ax, ay, i0, j0);
          c->worldToMapEnforceBounds(bx, by, i1, j1);
          g.kur(i1 - i0 + 1, j1 - j0 + 1, r, c->getOriginX() + i0 * r, c->getOriginY() + j0 * r, ilk);
          return std::make_pair(i0, j0);
        };
      const auto a = kes(kaba, std::min(s.x, gx) - 25, std::min(s.y, gy) - 25, std::max(s.x, gx) + 25, std::max(s.y, gy) + 25, 1e9f);
      dolu.resize(kaba.v.size());
      for (int j = 0; j < kaba.h; ++j) {
        for (int i = 0; i < kaba.w; ++i) {
          dolu[size_t(j) * kaba.w + i] = c->getCost(a.first + i, a.second + j) == nav2_costmap_2d::LETHAL_OBSTACLE;
        }
      }
      const auto b = kes(yakin, s.x - w, s.y - w, s.x + w, s.y + w, 0.0f);
      for (int j = 0; j < yakin.h; ++j) {
        for (int i = 0; i < yakin.w; ++i) {
          if (c->getCost(b.first + i, b.second + j) == nav2_costmap_2d::LETHAL_OBSTACLE) {yakin.at(i, j) = 1.0f;}
        }
      }
    }
    // Bolgeler haritada 0.2..0.4 m buyutulmus: onlari ince arama kendisi olcer, engel sayma
    for (int j = 0; j < yakin.h; ++j) {
      for (int i = 0; i < yakin.w; ++i) {
        if (yakin.at(i, j) > 0.0f &&
          ince::bolgeye(bolge_, yakin.x0 + (i + 0.5) * yakin.r, yakin.y0 + (j + 0.5) * yakin.r) < 0.45) {yakin.at(i, j) = 0.0f;}
      }
    }
    std::vector<std::pair<int, int>> tohum;
    for (int j = -3; j <= 3; ++j) {
      for (int i = -3; i <= 3; ++i) {
        const int a = kaba.sut(gx) + i, b = kaba.sat(gy) + j;
        if (kaba.ic(a, b) && !dolu[size_t(b) * kaba.w + a]) {
          kaba.at(a, b) = float(kaba.r * std::hypot(i, j));
          tohum.push_back({a, b});
        }
      }
    }
    // Uzaklik tahmini: aracin cevresindeki kareli engeller sayilmaz (gecidi kapatan onlar), orayi ince arama bilir
    ince::yay(kaba, tohum, [&](int i, int j) {
        if (!dolu[size_t(j) * kaba.w + i]) {return false;}
        const double x = kaba.x0 + (i + 0.5) * kaba.r, y = kaba.y0 + (j + 0.5) * kaba.r;
        return std::fabs(x - s.x) > w || std::fabs(y - s.y) > w || ince::bolgeye(bolge_, x, y) < 0.45;
      });
    ince::Izgara nokta;                             // 5 cm: yerel harita + genel haritadaki kumeler
    nokta.kur(int(2 * w / 0.05), int(2 * w / 0.05), 0.05, s.x - w, s.y - w, 0.0f);
    const auto & m = yerel_->metadata;
    const double ty = tf2::getYaw(tr.transform.rotation), tc = std::cos(ty), ts = std::sin(ty);
    const double yx = m.origin.position.x, yy = m.origin.position.y;
    for (int j = 0; j < nokta.h; ++j) {
      for (int i = 0; i < nokta.w; ++i) {
        const double x = nokta.x0 + (i + 0.5) * nokta.r, y = nokta.y0 + (j + 0.5) * nokta.r;
        const double lx = (tc * x - ts * y + tr.transform.translation.x - yx) / m.resolution;
        const double ly = (ts * x + tc * y + tr.transform.translation.y - yy) / m.resolution;
        if (lx >= 0 && ly >= 0 && lx < m.size_x && ly < m.size_y &&
          yerel_->data[size_t(ly) * m.size_x + size_t(lx)] == nav2_costmap_2d::LETHAL_OBSTACLE) {nokta.at(i, j) = 1.0f;}
      }
    }
    ince::ekle(nokta, ince::kumeler(yakin, 4));
    ar.kur(s, [&](double x, double y) {return nokta.oku(x, y, 0.0f) > 0.0f;}, bolge_, kaba);
    const double haz = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::vector<ince::Poz> y;
    nav_msgs::msg::Path devam;
    const bool ok = ar.ara(s, [&](const ince::Poz & c) {
          if (ar.hedef_icte) {return true;}
          geometry_msgs::msg::PoseStamped b;
          b.header = yol.header;
          koy(b, c);
          try {
            devam = temel(b, hedef);
          } catch (const std::exception &) {
            devam.poses.clear();
          }
          if (devam.poses.empty() && halka < 3 && std::chrono::steady_clock::now() < bitis_) {devam = incele(b, hedef, halka + 1);}
          else if (!devam.poses.empty()) {devam = sade(devam, b, hedef, halka + 1);}
          return !devam.poses.empty();
        }, y);
    if (!ok) {
      RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"), "ince arama: %s (bolge payi %.2f m, hazirlik %.0f ms, arama %.0f ms)", ar.neden, ar.a.bolge_pay, haz, ar.ms);
      return yol;
    }
    double dar_e = 9.0, dar_b = 9.0;
    for (const auto & p : y) {
      const auto b = ar.bosluk(p);
      dar_e = std::min(dar_e, b.first); dar_b = std::min(dar_b, b.second);
      geometry_msgs::msg::PoseStamped q;
      q.header = yol.header;
      koy(q, p);
      yol.poses.push_back(q);
    }
    for (const auto & q : devam.poses) {             // genel plan basi kareye yuvarlanir: ilk 0.3 m atlanir
      if (std::hypot(q.pose.position.x - y.back().x, q.pose.position.y - y.back().y) > 0.3 || yol.poses.size() > y.size()) {
        yol.poses.push_back(q);
      }
    }
    yol.header.stamp = dugum_->now();
    RCLCPP_INFO(rclcpp::get_logger("rover_planlayici"),
      "ince arama: dar yerden rota bulundu (engele %.2f m, bolgeye %.2f m; hazirlik %.0f ms, arama %.0f ms)", dar_e, dar_b, haz, ar.ms);
    return yol;
  }

  static void koy(geometry_msgs::msg::PoseStamped & q, const ince::Poz & p)
  {
    q.pose.position.x = p.x; q.pose.position.y = p.y;
    q.pose.orientation.z = std::sin(p.h / 2); q.pose.orientation.w = std::cos(p.h / 2);
  }
  static nav_msgs::msg::Path ret(const nav_msgs::msg::Path & y, const char * n)
  {
    RCLCPP_WARN(rclcpp::get_logger("rover_planlayici"), "ince arama yapilamadi: %s", n);
    return y;
  }
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr bolge_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  sensor_msgs::msg::NavSatFix::SharedPtr fix_;
  std::vector<ince::Cokgen> bolge_;
  bool bolge_geldi_{false}, genis_{false};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr gor_sub_;
  int gw_{0}, gh_{0};
  double gx_{0}, gy_{0};
  std::chrono::steady_clock::time_point bitis_;
};
}  // namespace rover_planlayici

PLUGINLIB_EXPORT_CLASS(rover_planlayici::AyriHibrit, nav2_core::GlobalPlanner)
PLUGINLIB_EXPORT_CLASS(rover_planlayici::Ince, nav2_core::GlobalPlanner)
