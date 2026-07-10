#pragma once

#include <string>
#include <memory>
#include <cmath>
#include <algorithm>
#include <limits>
#include <chrono>
#include <deque>
#include <tuple>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

namespace nav2_bt_nodes
{

class MissionElapsedGate : public BT::ConditionNode
{
public:
  MissionElapsedGate(
    const std::string & name,
    const BT::NodeConfig & config)
  : BT::ConditionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("min_elapsed_sec", 300.0, ""),
    };
  }

  BT::NodeStatus tick() override
  {
    if (!have_start_) {
      start_time_ = std::chrono::steady_clock::now();
      have_start_ = true;
    }

    double min_elapsed_sec = 300.0;
    getInput("min_elapsed_sec", min_elapsed_sec);

    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    return (elapsed >= min_elapsed_sec)
      ? BT::NodeStatus::SUCCESS
      : BT::NodeStatus::FAILURE;
  }

private:
  std::chrono::steady_clock::time_point start_time_;
  bool have_start_ {false};
};

class NetProgressStalled : public BT::ConditionNode
{
public:
  NetProgressStalled(
    const std::string & name,
    const BT::NodeConfig & config)
  : BT::ConditionNode(name, config)
  {
    node_ = rclcpp::Node::make_shared(
      "net_progress_stalled_node_" + std::to_string(reinterpret_cast<uintptr_t>(this)));
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("window_sec", 4.0, ""),
      BT::InputPort<double>("min_net_displacement", 0.12, ""),
      BT::InputPort<double>("min_net_rotation_rad", 0.35, ""),
    };
  }

  BT::NodeStatus tick() override
  {
    executor_->spin_some(std::chrono::milliseconds(10));

    double window_sec = 4.0;
    getInput("window_sec", window_sec);
    double min_net_displacement = 0.12;
    getInput("min_net_displacement", min_net_displacement);
    double min_net_rotation_rad = 0.35;
    getInput("min_net_rotation_rad", min_net_rotation_rad);

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(
        "map", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.2));
    } catch (const tf2::TransformException &) {
      return BT::NodeStatus::FAILURE;
    }

    const double now_s = node_->now().seconds();
    const double x = tf.transform.translation.x;
    const double y = tf.transform.translation.y;
    const double yaw = tf2::getYaw(tf.transform.rotation);

    history_.emplace_back(now_s, x, y, yaw);
    while (history_.size() > 1 && (now_s - std::get<0>(history_.front())) > window_sec) {
      history_.pop_front();
    }

    if ((now_s - std::get<0>(history_.front())) < window_sec) {
      return BT::NodeStatus::FAILURE;
    }

    const double ox = std::get<1>(history_.front());
    const double oy = std::get<2>(history_.front());
    const double oyaw = std::get<3>(history_.front());

    const double net_disp = std::hypot(x - ox, y - oy);
    double net_rot = yaw - oyaw;
    while (net_rot >  M_PI) net_rot -= 2.0 * M_PI;
    while (net_rot < -M_PI) net_rot += 2.0 * M_PI;

    const bool stalled =
      net_disp < min_net_displacement && std::fabs(net_rot) < min_net_rotation_rad;

    return stalled ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::deque<std::tuple<double, double, double, double>> history_;
};

class ControllerActuallyFailed : public BT::ConditionNode
{
public:
  ControllerActuallyFailed(
    const std::string & name,
    const BT::NodeConfig & config)
  : BT::ConditionNode(name, config)
  {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<unsigned short>("follow_path_error_code", 0, ""),
    };
  }

  BT::NodeStatus tick() override
  {
    unsigned short code = 0;
    if (!getInput("follow_path_error_code", code)) {
      return BT::NodeStatus::FAILURE;
    }
    return (code != 0) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

enum class EscapePhase
{
  FORWARD_ALONG_PATH = 0,
  ANGLED_BACKUP      = 1
};

enum class TurnSide
{
  NONE  = 0,
  LEFT  = 1,
  RIGHT = -1
};

class AngledBackupAction : public BT::StatefulActionNode
{
public:
  AngledBackupAction(
    const std::string & action_name,
    const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("backup_speed", 0.60, ""),
      BT::InputPort<double>("forward_speed", 0.40, ""),
      BT::InputPort<double>("max_forward_dist", 3.00, ""),
      BT::InputPort<double>("max_backup_dist", 2.00, ""),
      BT::InputPort<double>("min_phase_time", 0.0, ""),
      BT::InputPort<double>("predict_horizon", 0.6, ""),
      BT::InputPort<double>("predict_step", 0.05, ""),
      BT::InputPort<double>("wheel_base", 0.6934, ""),
      BT::InputPort<double>("max_steer_deg", 52.0, ""),
      BT::InputPort<double>("min_turning_radius", 0.65, ""),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<double>("lookahead_dist", 1.0, ""),
      BT::InputPort<double>("rear_half_length", 0.392, ""),
      BT::InputPort<double>("side_half_width", 0.357, ""),
      BT::InputPort<double>("safety_margin", 0.15, ""),
      BT::InputPort<double>("scan_topic_timeout", 0.5, ""),
      BT::InputPort<double>("los_check_step", 0.05, ""),
      BT::InputPort<double>("los_max_range", 5.0, ""),
      BT::InputPort<int>("los_confirm_ticks", 3, ""),
      BT::InputPort<double>("wz_slew_rate", 1.5, ""),
      BT::InputPort<double>("goal_tolerance_angle_deg", 3.0, ""),

      BT::InputPort<double>("backup_angle_offset_deg", 52.0, ""),
      BT::InputPort<double>("side_clearance_scan_window_deg", 70.0, ""),
      BT::InputPort<double>("min_side_clearance", 0.35, ""),

      BT::InputPort<double>("stop_distance", 0.06, ""),
      BT::InputPort<bool>("continue_on_soft_margin_breach", true, ""),
    };
  }

  BT::NodeStatus onStart()   override;
  BT::NodeStatus onRunning() override;
  void           onHalted()  override;

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr      cmd_vel_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr     costmap_sub_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr         executor_;
  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  double backup_speed_       {0.60};
  double forward_speed_      {0.40};
  double max_forward_dist_   {0.60};
  double max_backup_dist_    {2.00};
  double min_phase_time_     {0.25};
  double predict_horizon_    {0.6};
  double predict_step_       {0.05};
  double wheel_base_         {0.6934};
  double max_steer_          {0.9076};
  double min_turning_r_      {0.65};
  double lookahead_dist_     {1.0};
  double rear_half_length_   {0.392};
  double side_half_width_    {0.357};
  double safety_margin_      {0.15};
  double scan_topic_timeout_ {0.5};
  double los_check_step_     {0.05};
  double los_max_range_      {5.0};
  int    los_confirm_ticks_  {3};
  double wz_slew_rate_       {1.5};
  double goal_tol_angle_     {3.0 * M_PI / 180.0};

  double backup_angle_offset_       {52.0 * M_PI / 180.0};
  double side_clearance_scan_window_{70.0 * M_PI / 180.0};
  double min_side_clearance_        {0.35};
  double stop_distance_             {0.06};
  bool   continue_on_soft_margin_breach_ {true};

  EscapePhase phase_                    {EscapePhase::FORWARD_ALONG_PATH};
  double      wz_cmd_                   {0.0};
  int         los_clear_streak_         {0};
  rclcpp::Time last_cmd_time_;
  bool        have_last_cmd_time_       {false};
  size_t      last_path_idx_            {0};
  bool        have_last_path_idx_       {false};

  int         forward_unsafe_streak_    {0};
  int         backup_unsafe_streak_     {0};

  TurnSide    turn_side_                {TurnSide::NONE};

  rclcpp::Time started_time_;
  rclcpp::Time phase_start_time_;

  // Real odometry-based displacement since the current phase started. Using
  // actual TF displacement (rather than nominal_speed * elapsed_time) keeps
  // the forward/backup distance caps accurate even when creepSpeedIfBlocked()
  // slows the rover down near obstacles -- otherwise the phase would time out
  // and switch phases having covered far less than max_forward_dist/
  // max_backup_dist, cutting the forward probe short.
  bool        have_phase_start_pose_    {false};
  double      phase_start_x_            {0.0};
  double      phase_start_y_            {0.0};
  double      distanceTraveledSincePhaseStart(
    const geometry_msgs::msg::TransformStamped & robot_tf) const;

  sensor_msgs::msg::LaserScan::SharedPtr last_scan_;
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  nav2_msgs::msg::Costmap::SharedPtr last_costmap_;
  void costmapCallback(const nav2_msgs::msg::Costmap::SharedPtr msg);

  std::unique_ptr<nav2_costmap_2d::Costmap2D> buildCostmap2D() const;

  bool predictedPathIsSafe(double linear_speed, double angular_speed) const;
  bool predictedPathIsSafeDebounced(
    double linear_speed, double angular_speed, int & unsafe_streak,
    int max_unsafe_ticks) const;

  bool sweptPathClear(
    double linear_speed, double angular_speed,
    double fb_limit, double side_limit) const;

  double distanceToObstacleAhead(double half_cone_rad) const;

  geometry_msgs::msg::Point pickSteeringTarget(
    const geometry_msgs::msg::TransformStamped & robot_tf,
    bool from_rear) const;

  double computePurePursuitWz(
    double relative_angle, double lookahead, double speed) const;

  double slewLimit(double target_wz, double dt);

  bool lineOfSightClear(
    const geometry_msgs::msg::TransformStamped & robot_tf,
    const geometry_msgs::msg::Point & goal_point) const;

  bool tryLookupTf(geometry_msgs::msg::TransformStamped & out) const;

  void publishStop();

  TurnSide pickTurnSideFromScan() const;

  double applyVTurnOffset(double relative_angle, bool is_backup_phase) const;

  double creepSpeedIfBlocked(double nominal_speed, double angular_speed) const;
};

}  // namespace nav2_bt_nodes