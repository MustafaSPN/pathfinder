// Nav2 davranis agaci parcalari (2026-12-18). IsPathValid yalniz carpismaya bakar; burada:
//  YoldaMi : arac yoldan / yon olarak saptiysa, ya da ters yonde baslayan planda durana kadar kaydiysa
//            FAILURE (= bulundugu yerden yeniden planla).
//  YeniHedef (2026-12-19): hedef listesi degistiyse SUCCESS. GlobalUpdatedGoal'dan farki: yalniz gecilen
//            ara noktalar bastan silindiyse degisti saymaz; eldeki yol kalan noktalardan zaten geciyor.
//  YolTemizle (2026-12-19): ust uste binen noktalari siler. Ara noktada iki rota eklenirken ayni nokta iki
//            kez yaziliyor, RPP o noktadaki ileri/geri degisimini goremiyor ve erkenden geri vitese geciyordu.
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_util/odometry_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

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

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<YolTemizle>("YolTemizle");
  factory.registerNodeType<YeniHedef>("YeniHedef");
  factory.registerNodeType<YoldaMi>("YoldaMi");
}
