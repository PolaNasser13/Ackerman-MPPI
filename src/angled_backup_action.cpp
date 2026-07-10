#include "MPPI_Ackerman/angled_backup_action.hpp"

namespace nav2_bt_nodes
{

AngledBackupAction::AngledBackupAction(
  const std::string & action_name,
  const BT::NodeConfig & config)
: BT::StatefulActionNode(action_name, config)
{
  node_ = rclcpp::Node::make_shared(
    "angled_backup_node_" + std::to_string(reinterpret_cast<uintptr_t>(this)));

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
    "cmd_vel", rclcpp::SystemDefaultsQoS());

  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(),
    std::bind(&AngledBackupAction::scanCallback, this, std::placeholders::_1));

  costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
    "local_costmap/costmap_raw", rclcpp::QoS(1).transient_local(),
    std::bind(&AngledBackupAction::costmapCallback, this, std::placeholders::_1));

  tf_buffer_   = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void AngledBackupAction::scanCallback(
  const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  last_scan_ = msg;
}

void AngledBackupAction::costmapCallback(
  const nav2_msgs::msg::Costmap::SharedPtr msg)
{
  last_costmap_ = msg;
}

std::unique_ptr<nav2_costmap_2d::Costmap2D> AngledBackupAction::buildCostmap2D() const
{
  if (!last_costmap_) {
    return nullptr;
  }

  const auto & meta = last_costmap_->metadata;
  auto costmap = std::make_unique<nav2_costmap_2d::Costmap2D>(
    meta.size_x, meta.size_y, meta.resolution,
    meta.origin.position.x, meta.origin.position.y,
    nav2_costmap_2d::FREE_SPACE);

  unsigned char * char_map = costmap->getCharMap();
  const size_t n =
    static_cast<size_t>(meta.size_x) * static_cast<size_t>(meta.size_y);
  if (last_costmap_->data.size() == n) {
    for (size_t i = 0; i < n; ++i) {
      char_map[i] = static_cast<unsigned char>(last_costmap_->data[i]);
    }
  }

  return costmap;
}

bool AngledBackupAction::tryLookupTf(
  geometry_msgs::msg::TransformStamped & out) const
{
  try {
    out = tf_buffer_->lookupTransform(
      "map", "base_link",
      tf2::TimePointZero,
      tf2::durationFromSec(0.5));
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

geometry_msgs::msg::Point AngledBackupAction::pickSteeringTarget(
  const geometry_msgs::msg::TransformStamped & robot_tf,
  bool from_rear) const
{
  nav_msgs::msg::Path path;
  bool have_path =
    static_cast<bool>(getInput("path", path)) && !path.poses.empty();

  if (have_path) {
    const double rx = robot_tf.transform.translation.x;
    const double ry = robot_tf.transform.translation.y;

    size_t search_begin = 0;
    size_t search_end   = path.poses.size();
    if (have_last_path_idx_ && last_path_idx_ < path.poses.size()) {
      constexpr size_t kWindow = 40;
      search_begin =
        (last_path_idx_ > kWindow) ? (last_path_idx_ - kWindow) : 0;
      search_end =
        std::min(path.poses.size(), last_path_idx_ + kWindow);
    }

    size_t closest_idx     = search_begin;
    double closest_dist_sq = std::numeric_limits<double>::max();
    for (size_t i = search_begin; i < search_end; ++i) {
      const double dx = path.poses[i].pose.position.x - rx;
      const double dy = path.poses[i].pose.position.y - ry;
      const double d2 = dx * dx + dy * dy;
      if (d2 < closest_dist_sq) {
        closest_dist_sq = d2;
        closest_idx     = i;
      }
    }

    const_cast<AngledBackupAction *>(this)->last_path_idx_      = closest_idx;
    const_cast<AngledBackupAction *>(this)->have_last_path_idx_ = true;

    if (from_rear) {
      double accumulated = 0.0;
      size_t target_idx  = closest_idx;
      for (size_t i = closest_idx; i > 0; --i) {
        const double dx =
          path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x;
        const double dy =
          path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y;
        accumulated += std::hypot(dx, dy);
        target_idx   = i - 1;
        if (accumulated >= lookahead_dist_) {
          break;
        }
      }
      return path.poses[target_idx].pose.position;
    }

    double accumulated = 0.0;
    size_t target_idx  = closest_idx;
    for (size_t i = closest_idx; i + 1 < path.poses.size(); ++i) {
      const double dx =
        path.poses[i + 1].pose.position.x - path.poses[i].pose.position.x;
      const double dy =
        path.poses[i + 1].pose.position.y - path.poses[i].pose.position.y;
      accumulated += std::hypot(dx, dy);
      target_idx   = i + 1;
      if (accumulated >= lookahead_dist_) {
        break;
      }
    }

    return path.poses[target_idx].pose.position;
  }

  geometry_msgs::msg::PoseStamped goal;
  getInput("goal", goal);
  return goal.pose.position;
}

double AngledBackupAction::computePurePursuitWz(
  double relative_angle, double lookahead, double speed) const
{
  if (std::fabs(relative_angle) < goal_tol_angle_) {
    return 0.0;
  }

  const double ld = std::max(lookahead, 0.05);

  const double kappa_from_steer  = std::tan(max_steer_) / wheel_base_;
  const double kappa_from_radius = 1.0 / std::max(min_turning_r_, 1e-6);
  const double kappa_max = std::min(kappa_from_steer, kappa_from_radius);

  double kappa_pp;
  constexpr double kHalfPi = M_PI / 2.0;
  if (std::fabs(relative_angle) <= kHalfPi) {
    kappa_pp = 2.0 * std::sin(relative_angle) / ld;
  } else {
    kappa_pp = std::copysign(kappa_max, relative_angle);
  }

  const double kappa = std::clamp(kappa_pp, -kappa_max, kappa_max);

  return kappa * std::max(std::fabs(speed), 1e-6);
}

double AngledBackupAction::slewLimit(double target_wz, double dt)
{
  if (!have_last_cmd_time_ || dt <= 0.0) {
    wz_cmd_ = target_wz;
    return wz_cmd_;
  }

  const double max_delta = wz_slew_rate_ * dt;
  const double delta = std::clamp(target_wz - wz_cmd_, -max_delta, max_delta);
  wz_cmd_ += delta;
  return wz_cmd_;
}

bool AngledBackupAction::lineOfSightClear(
  const geometry_msgs::msg::TransformStamped & robot_tf,
  const geometry_msgs::msg::Point & goal_point) const
{
  auto costmap = buildCostmap2D();
  if (!costmap) {
    return false;
  }

  const double rx = robot_tf.transform.translation.x;
  const double ry = robot_tf.transform.translation.y;
  const double dx = goal_point.x - rx;
  const double dy = goal_point.y - ry;
  const double dist = std::hypot(dx, dy);

  if (dist < 1e-6) {
    return true;
  }

  const double range = std::min(dist, los_max_range_);
  const double ux = dx / dist;
  const double uy = dy / dist;

  const unsigned char lethal = nav2_costmap_2d::LETHAL_OBSTACLE;
  const unsigned char inscribed = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;

  for (double s = 0.0; s <= range; s += los_check_step_) {
    const double wx = rx + ux * s;
    const double wy = ry + uy * s;

    unsigned int mx, my;
    if (!costmap->worldToMap(wx, wy, mx, my)) {
      return false;
    }

    const unsigned char cost = costmap->getCost(mx, my);
    if (cost == lethal || cost == inscribed) {
      return false;
    }
  }

  return true;
}

bool AngledBackupAction::sweptPathClear(
  double linear_speed, double angular_speed,
  double fb_limit, double side_limit) const
{
  if (!last_scan_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
      "AngledBackup: no scan data available, treating swept path as unsafe");
    return false;
  }

  rclcpp::Time scan_time(last_scan_->header.stamp);
  double age = (node_->now() - scan_time).seconds();
  if (age > scan_topic_timeout_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
      "AngledBackup: scan is stale (%.2fs old), treating swept path as unsafe", age);
    return false;
  }

  for (double t = predict_step_; t <= predict_horizon_ + 1e-9; t += predict_step_) {
    double dtheta = angular_speed * t;
    double dx, dy;

    if (std::fabs(angular_speed) < 1e-4) {
      dx = linear_speed * t;
      dy = 0.0;
    } else {
      const double radius = linear_speed / angular_speed;
      dx = radius * std::sin(dtheta);
      dy = radius * (1.0 - std::cos(dtheta));
    }

    const double cos_t = std::cos(dtheta);
    const double sin_t = std::sin(dtheta);

    for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
      const float r = last_scan_->ranges[i];
      if (!std::isfinite(r) ||
          r < last_scan_->range_min || r > last_scan_->range_max) {
        continue;
      }

      const double angle = last_scan_->angle_min +
        static_cast<double>(i) * last_scan_->angle_increment;
      const double px = r * std::cos(angle);
      const double py = r * std::sin(angle);

      const double rel_x =  cos_t * (px - dx) + sin_t * (py - dy);
      const double rel_y = -sin_t * (px - dx) + cos_t * (py - dy);

      if (std::fabs(rel_x) < fb_limit && std::fabs(rel_y) < side_limit) {
        return false;
      }
    }
  }

  return true;
}

bool AngledBackupAction::predictedPathIsSafe(double linear_speed, double angular_speed) const
{
  constexpr double kMaxTurnMarginBoost = 0.18;
  constexpr double kFullBoostWz        = 0.7;
  const double turn_boost = kMaxTurnMarginBoost *
    std::clamp(std::fabs(angular_speed) / kFullBoostWz, 0.0, 1.0);

  constexpr double kReverseExtraMargin = 0.05;
  const double reverse_boost = (linear_speed < 0.0) ? kReverseExtraMargin : 0.0;

  const double fb_limit   = rear_half_length_ + stop_distance_ + reverse_boost;
  const double side_limit = side_half_width_  + stop_distance_ + turn_boost;
  return sweptPathClear(linear_speed, angular_speed, fb_limit, side_limit);
}

double AngledBackupAction::distanceToObstacleAhead(double half_cone_rad) const
{
  if (!last_scan_ || last_scan_->ranges.empty()) {
    return std::numeric_limits<double>::infinity();
  }

  double min_range = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
    const float r = last_scan_->ranges[i];
    if (!std::isfinite(r) ||
        r < last_scan_->range_min || r > last_scan_->range_max) {
      continue;
    }
    const double angle = last_scan_->angle_min +
      static_cast<double>(i) * last_scan_->angle_increment;
    if (std::fabs(angle) > half_cone_rad) {
      continue;
    }
    min_range = std::min(min_range, static_cast<double>(r));
  }
  return min_range;
}

bool AngledBackupAction::predictedPathIsSafeDebounced(
  double linear_speed, double angular_speed, int & unsafe_streak,
  int max_unsafe_ticks) const
{
  const bool safe_this_tick = predictedPathIsSafe(linear_speed, angular_speed);

  if (safe_this_tick) {
    unsafe_streak = 0;
    return true;
  }

  ++unsafe_streak;
  return unsafe_streak < std::max(1, max_unsafe_ticks);
}

double AngledBackupAction::creepSpeedIfBlocked(
  double nominal_speed, double angular_speed) const
{
  constexpr double kCreepFractions[] = {0.5, 0.25, 0.12};
  for (double frac : kCreepFractions) {
    const double candidate = nominal_speed * frac;
    if (predictedPathIsSafe(candidate, angular_speed * frac)) {
      return candidate;
    }
  }
  return 0.0;
}

void AngledBackupAction::publishStop()
{
  if (cmd_vel_pub_) {
    geometry_msgs::msg::Twist stop;
    cmd_vel_pub_->publish(stop);
  }
}

double AngledBackupAction::distanceTraveledSincePhaseStart(
  const geometry_msgs::msg::TransformStamped & robot_tf) const
{
  if (!have_phase_start_pose_) {
    return 0.0;
  }
  const double dx = robot_tf.transform.translation.x - phase_start_x_;
  const double dy = robot_tf.transform.translation.y - phase_start_y_;
  return std::hypot(dx, dy);
}

TurnSide AngledBackupAction::pickTurnSideFromScan() const
{
  if (!last_scan_ || last_scan_->ranges.empty()) {
    return TurnSide::NONE;
  }

  double front_left = 0.0, front_right = 0.0, rear_left = 0.0, rear_right = 0.0;
  size_t fl_n = 0, fr_n = 0, rl_n = 0, rr_n = 0;

  for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
    const float r = last_scan_->ranges[i];
    if (!std::isfinite(r) ||
        r < last_scan_->range_min || r > last_scan_->range_max) {
      continue;
    }

    const double angle = last_scan_->angle_min +
      static_cast<double>(i) * last_scan_->angle_increment;
    const double clamped_r = std::min(static_cast<double>(r), los_max_range_);

    if (std::fabs(angle) <= side_clearance_scan_window_) {
      if (angle > 0.0) { front_left += clamped_r; ++fl_n; }
      else if (angle < 0.0) { front_right += clamped_r; ++fr_n; }
      continue;
    }

    double rear_angle = angle;
    if (rear_angle > 0.0) { rear_angle -= M_PI; } else { rear_angle += M_PI; }
    if (std::fabs(rear_angle) <= side_clearance_scan_window_) {
      if (rear_angle > 0.0) { rear_left += clamped_r; ++rl_n; }
      else if (rear_angle < 0.0) { rear_right += clamped_r; ++rr_n; }
    }
  }

  if (fl_n == 0 || fr_n == 0) {
    return TurnSide::NONE;
  }

  const double front_left_avg  = front_left / static_cast<double>(fl_n);
  const double front_right_avg = front_right / static_cast<double>(fr_n);
  const double rear_left_avg   = (rl_n > 0) ? rear_left / static_cast<double>(rl_n) : front_left_avg;
  const double rear_right_avg  = (rr_n > 0) ? rear_right / static_cast<double>(rr_n) : front_right_avg;

  const double left_score  = std::min(front_left_avg,  rear_left_avg);
  const double right_score = std::min(front_right_avg, rear_right_avg);

  const double diff = left_score - right_score;
  constexpr double kIndifferenceBand = 0.05;

  if (std::fabs(diff) < kIndifferenceBand &&
      std::max(left_score, right_score) < min_side_clearance_)
  {
    return TurnSide::NONE;
  }

  return (left_score >= right_score) ? TurnSide::LEFT : TurnSide::RIGHT;
}

double AngledBackupAction::applyVTurnOffset(
  double relative_angle, bool is_backup_phase) const
{
  if (backup_angle_offset_ <= 0.0) {
    return relative_angle;
  }

  // If the scan-based side scoring came back NONE (ambiguous/symmetric
  // clearance), we must NOT fall back to the raw, uncorrected relative_angle.
  // During the backup phase specifically, the raw angle points back along
  // the original (blocked) path -- returning it unmodified is exactly what
  // produced the reported "straight backup with no angle at all" and
  // "backup angle matches the path direction and re-closes it" symptoms.
  // Pick a deterministic default side so a real escape angle is always
  // applied.
  TurnSide effective_side = turn_side_;
  if (effective_side == TurnSide::NONE) {
    effective_side = TurnSide::LEFT;
  }

  const double side_sign = static_cast<double>(static_cast<int>(effective_side));
  const double phase_sign = is_backup_phase ? -1.0 : 1.0;

  constexpr double kHalfPi = M_PI / 2.0;
  // Taper UP (not down) as the raw path-relative angle approaches zero.
  // A near-zero relative_angle means the steering target sits almost
  // straight ahead/behind along the original blocked path -- exactly the
  // case that needs the full commanded escape angle, since there is no
  // natural angle to lean on. As the raw angle grows on its own, we taper
  // the extra offset down so we don't overshoot past a naturally large
  // turn that's already pointing away from the obstruction.
  const double taper = std::clamp(
    1.0 - std::fabs(relative_angle) / kHalfPi, 0.0, 1.0);
  const double min_taper = is_backup_phase ? 0.85 : 0.5;
  const double effective_taper = min_taper + (1.0 - min_taper) * taper;
  const double offset = side_sign * phase_sign * backup_angle_offset_ * effective_taper;

  double result = relative_angle + offset;
  result = std::clamp(result, -kHalfPi, kHalfPi);
  return result;
}

BT::NodeStatus AngledBackupAction::onStart()
{
  getInput("backup_speed",       backup_speed_);
  getInput("forward_speed",      forward_speed_);
  getInput("max_forward_dist",   max_forward_dist_);
  getInput("max_backup_dist",    max_backup_dist_);
  getInput("min_phase_time",     min_phase_time_);
  getInput("predict_horizon",    predict_horizon_);
  getInput("predict_step",       predict_step_);
  getInput("wheel_base",         wheel_base_);
  double max_steer_deg = 52.0;
  getInput("max_steer_deg",      max_steer_deg);
  max_steer_ = max_steer_deg * M_PI / 180.0;
  getInput("min_turning_radius", min_turning_r_);
  getInput("lookahead_dist",     lookahead_dist_);
  getInput("rear_half_length",   rear_half_length_);
  getInput("side_half_width",    side_half_width_);
  getInput("safety_margin",      safety_margin_);
  getInput("scan_topic_timeout", scan_topic_timeout_);
  getInput("los_check_step",     los_check_step_);
  getInput("los_max_range",      los_max_range_);
  getInput("los_confirm_ticks",  los_confirm_ticks_);
  getInput("wz_slew_rate",       wz_slew_rate_);

  double goal_tol_deg = 3.0;
  getInput("goal_tolerance_angle_deg", goal_tol_deg);
  goal_tol_angle_ = goal_tol_deg * M_PI / 180.0;

  double backup_angle_offset_deg = 52.0;
  getInput("backup_angle_offset_deg", backup_angle_offset_deg);
  backup_angle_offset_ = backup_angle_offset_deg * M_PI / 180.0;

  double side_clearance_scan_window_deg = 70.0;
  getInput("side_clearance_scan_window_deg", side_clearance_scan_window_deg);
  side_clearance_scan_window_ = side_clearance_scan_window_deg * M_PI / 180.0;

  getInput("min_side_clearance", min_side_clearance_);

  getInput("stop_distance", stop_distance_);
  getInput("continue_on_soft_margin_breach", continue_on_soft_margin_breach_);

  los_clear_streak_ = 0;
  forward_unsafe_streak_ = 0;
  backup_unsafe_streak_ = 0;
  have_last_cmd_time_ = false;
  have_last_path_idx_ = false;
  have_phase_start_pose_ = false;
  wz_cmd_ = 0.0;

  nav_msgs::msg::Path path_check;
  bool has_path = static_cast<bool>(getInput("path", path_check)) && !path_check.poses.empty();

  geometry_msgs::msg::PoseStamped goal;
  bool has_goal = static_cast<bool>(getInput("goal", goal));

  if (!has_path && !has_goal) {
    RCLCPP_ERROR(node_->get_logger(),
      "AngledBackup: neither path nor goal available on blackboard");
    return BT::NodeStatus::FAILURE;
  }

  if (executor_) {
    executor_->spin_some(std::chrono::milliseconds(50));
  }

  constexpr double kSanityCheckConeRad = 40.0 * M_PI / 180.0;
  constexpr double kSanityCheckClearRange = 1.2;
  const double obstacle_range_at_start = distanceToObstacleAhead(kSanityCheckConeRad);
  if (std::isfinite(obstacle_range_at_start) &&
      obstacle_range_at_start > kSanityCheckClearRange)
  {
    RCLCPP_WARN(node_->get_logger(),
      "AngledBackup: forward path is clear (%.2fm to nearest return, cone=%.0fdeg) -- "
      "refusing to commit to an escape maneuver, likely triggered by a non-physical "
      "failure (e.g. global planning). Failing so the tree can try replanning instead.",
      obstacle_range_at_start, kSanityCheckConeRad * 180.0 / M_PI);
    return BT::NodeStatus::FAILURE;
  }
  if (!std::isfinite(obstacle_range_at_start) && !last_scan_) {
    RCLCPP_WARN(node_->get_logger(),
      "AngledBackup: no scan data available at start -- refusing to commit blind");
    return BT::NodeStatus::FAILURE;
  }

  turn_side_ = pickTurnSideFromScan();
  RCLCPP_INFO(node_->get_logger(),
    "AngledBackup: committed V-turn side = %s (offset=%.1f deg)",
    turn_side_ == TurnSide::LEFT ? "LEFT" :
    (turn_side_ == TurnSide::RIGHT ? "RIGHT" : "NONE/straight"),
    backup_angle_offset_ * 180.0 / M_PI);

  geometry_msgs::msg::TransformStamped robot_tf;
  if (!tryLookupTf(robot_tf)) {
    RCLCPP_WARN(node_->get_logger(), "AngledBackup: tf failed - driving straight forward, no steering");
    wz_cmd_ = 0.0;
  } else {
    geometry_msgs::msg::Point steer_target = pickSteeringTarget(robot_tf, false);
    double robot_yaw     = tf2::getYaw(robot_tf.transform.rotation);
    double dx            = steer_target.x - robot_tf.transform.translation.x;
    double dy            = steer_target.y - robot_tf.transform.translation.y;
    double angle_to_goal = std::atan2(dy, dx);

    double relative_angle = angle_to_goal - robot_yaw;
    while (relative_angle >  M_PI) relative_angle -= 2.0 * M_PI;
    while (relative_angle < -M_PI) relative_angle += 2.0 * M_PI;

    relative_angle = applyVTurnOffset(relative_angle, false);

    const double effective_ld = std::min(lookahead_dist_, std::max(std::hypot(dx, dy), 0.05));
    const double target_wz = computePurePursuitWz(relative_angle, effective_ld, forward_speed_);
    wz_cmd_ = target_wz;

    phase_start_x_ = robot_tf.transform.translation.x;
    phase_start_y_ = robot_tf.transform.translation.y;
    have_phase_start_pose_ = true;

    RCLCPP_INFO(node_->get_logger(),
      "AngledBackup: forward phase along path, rel_angle=%.1f deg -> wz=%.3f rad/s",
      relative_angle * 180.0 / M_PI, wz_cmd_);
  }

  phase_ = EscapePhase::FORWARD_ALONG_PATH;
  started_time_ = node_->now();
  phase_start_time_ = started_time_;
  last_cmd_time_ = started_time_;
  have_last_cmd_time_ = true;
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AngledBackupAction::onRunning()
{
  if (executor_) {
    executor_->spin_some(std::chrono::milliseconds(10));
  }

  double phase_elapsed = (node_->now() - phase_start_time_).seconds();

  {
    geometry_msgs::msg::TransformStamped robot_tf;
    if (tryLookupTf(robot_tf)) {
      bool backup_commitment_met = true;
      if (phase_ == EscapePhase::ANGLED_BACKUP) {
        constexpr double kMinBackupCommitFraction = 0.9;
        const double backup_dist_so_far = distanceTraveledSincePhaseStart(robot_tf);
        backup_commitment_met =
          backup_dist_so_far >= (kMinBackupCommitFraction * max_backup_dist_);
      }

      geometry_msgs::msg::PoseStamped goal;
      bool los_ok = false;

      if (backup_commitment_met &&
          static_cast<bool>(getInput("goal", goal)) &&
          lineOfSightClear(robot_tf, goal.pose.position))
      {
        // Require the rover to actually be roughly facing the direction it's
        // about to hand control to MPPI in. Checking raw line-of-sight to the
        // (often distant) final goal alone let this succeed mid-turn, at
        // whatever heading the backup maneuver happened to be at that tick --
        // MPPI would then take over pointed the wrong way and have to spin
        // in place to correct, which looked aimless/purposeless.
        const double robot_yaw = tf2::getYaw(robot_tf.transform.rotation);
        const double dx = goal.pose.position.x - robot_tf.transform.translation.x;
        const double dy = goal.pose.position.y - robot_tf.transform.translation.y;
        double angle_to_goal = std::atan2(dy, dx);
        double heading_err = angle_to_goal - robot_yaw;
        while (heading_err >  M_PI) heading_err -= 2.0 * M_PI;
        while (heading_err < -M_PI) heading_err += 2.0 * M_PI;

        constexpr double kMaxHandoffHeadingErr = 25.0 * M_PI / 180.0;
        los_ok = std::fabs(heading_err) <= kMaxHandoffHeadingErr;
      }

      los_clear_streak_ = los_ok ? (los_clear_streak_ + 1) : 0;

      if (los_clear_streak_ >= los_confirm_ticks_) {
        publishStop();
        RCLCPP_INFO(node_->get_logger(),
          "AngledBackup: line-of-sight + heading to goal confirmed, handing control to MPPI");
        return BT::NodeStatus::SUCCESS;
      }
    }
  }

  if (phase_ == EscapePhase::FORWARD_ALONG_PATH) {
    geometry_msgs::msg::TransformStamped robot_tf;
    bool have_tf = tryLookupTf(robot_tf);
    double robot_yaw = 0.0;

    if (have_tf) {
      geometry_msgs::msg::Point steer_target = pickSteeringTarget(robot_tf, false);
      robot_yaw = tf2::getYaw(robot_tf.transform.rotation);
      double dx = steer_target.x - robot_tf.transform.translation.x;
      double dy = steer_target.y - robot_tf.transform.translation.y;
      double angle_to_goal = std::atan2(dy, dx);

      double relative_angle = angle_to_goal - robot_yaw;
      while (relative_angle >  M_PI) relative_angle -= 2.0 * M_PI;
      while (relative_angle < -M_PI) relative_angle += 2.0 * M_PI;

      relative_angle = applyVTurnOffset(relative_angle, false);

      const double effective_ld = std::min(lookahead_dist_, std::max(std::hypot(dx, dy), 0.05));
      const double target_wz = computePurePursuitWz(relative_angle, effective_ld, forward_speed_);
      const double now_s = node_->now().seconds();
      const double dt = have_last_cmd_time_ ? (now_s - last_cmd_time_.seconds()) : 0.0;
      wz_cmd_ = slewLimit(target_wz, dt);
      last_cmd_time_ = node_->now();
      have_last_cmd_time_ = true;
    }

    constexpr double kForwardConeRad = 25.0 * M_PI / 180.0;
    const double obstacle_range = distanceToObstacleAhead(kForwardConeRad);
    const double stop_at_range = rear_half_length_ + stop_distance_;
    const bool obstacle_within_stop_distance =
      std::isfinite(obstacle_range) && obstacle_range <= stop_at_range;

    bool hard_swept_unsafe =
      !predictedPathIsSafeDebounced(forward_speed_, wz_cmd_, forward_unsafe_streak_, los_confirm_ticks_);

    double effective_forward_speed = forward_speed_;
    if (hard_swept_unsafe) {
      effective_forward_speed = creepSpeedIfBlocked(forward_speed_, wz_cmd_);
      if (effective_forward_speed > 1e-6) {
        hard_swept_unsafe = false;
        forward_unsafe_streak_ = 0;
      }
    }

    if (continue_on_soft_margin_breach_) {
      const double soft_fb_limit   = rear_half_length_ + safety_margin_;
      const double soft_side_limit = side_half_width_  + safety_margin_;
      if (!sweptPathClear(forward_speed_, wz_cmd_, soft_fb_limit, soft_side_limit) &&
          !hard_swept_unsafe)
      {
        RCLCPP_DEBUG(node_->get_logger(),
          "AngledBackup: soft safety_margin grazed, continuing (hard stop_distance clear)");
      }
    }

    const bool phase_committed = phase_elapsed >= min_phase_time_;

    bool wide_arc_in_progress = false;
    if (have_tf) {
      geometry_msgs::msg::Point wide_arc_target = pickSteeringTarget(robot_tf, false);
      const double dxw = wide_arc_target.x - robot_tf.transform.translation.x;
      const double dyw = wide_arc_target.y - robot_tf.transform.translation.y;
      double raw_angle = std::atan2(dyw, dxw) - robot_yaw;
      while (raw_angle >  M_PI) raw_angle -= 2.0 * M_PI;
      while (raw_angle < -M_PI) raw_angle += 2.0 * M_PI;
      constexpr double kWideArcThresholdRad = 45.0 * M_PI / 180.0;
      wide_arc_in_progress = std::fabs(raw_angle) >= kWideArcThresholdRad;
    }

    const bool obstacle_ahead =
      obstacle_within_stop_distance ||
      (hard_swept_unsafe && phase_committed && !wide_arc_in_progress);

    const double forward_dist_traveled =
      have_tf ? distanceTraveledSincePhaseStart(robot_tf) : (forward_speed_ * phase_elapsed);
    const bool runaway_cap_reached = phase_committed && forward_dist_traveled >= max_forward_dist_;

    if (obstacle_ahead || runaway_cap_reached) {
      publishStop();

      double backup_wz = 0.0;
      if (have_tf) {
        geometry_msgs::msg::Point steer_target = pickSteeringTarget(robot_tf, true);
        double dx = steer_target.x - robot_tf.transform.translation.x;
        double dy = steer_target.y - robot_tf.transform.translation.y;
        double angle_to_goal = std::atan2(dy, dx);

        double relative_angle = angle_to_goal - robot_yaw;
        while (relative_angle >  M_PI) relative_angle -= 2.0 * M_PI;
        while (relative_angle < -M_PI) relative_angle += 2.0 * M_PI;

        relative_angle = applyVTurnOffset(relative_angle, true);

        const double effective_ld = std::min(lookahead_dist_, std::max(std::hypot(dx, dy), 0.05));
        const double target_wz = computePurePursuitWz(relative_angle, effective_ld, backup_speed_);
        backup_wz = target_wz;
        wz_cmd_ = backup_wz;
        have_last_cmd_time_ = false;

        phase_start_x_ = robot_tf.transform.translation.x;
        phase_start_y_ = robot_tf.transform.translation.y;
        have_phase_start_pose_ = true;

        const char * reason =
          obstacle_within_stop_distance ? "real obstacle reached (stop_distance)" :
          hard_swept_unsafe ? "swept-path hard-margin collision predicted" :
          "max_forward_dist reached (no obstacle seen -- possible sensor dropout)";
        RCLCPP_INFO(node_->get_logger(),
          "AngledBackup: %s after %.2fm forward -> committing to ANGLED_BACKUP, wz=%.3f rad/s",
          reason, forward_dist_traveled, backup_wz);
      } else {
        wz_cmd_ = 0.0;
        have_phase_start_pose_ = false;
      }

      phase_ = EscapePhase::ANGLED_BACKUP;
      phase_start_time_ = node_->now();
      los_clear_streak_ = 0;
      backup_unsafe_streak_ =
        predictedPathIsSafe(-backup_speed_, wz_cmd_) ? 0 : los_confirm_ticks_;
      last_cmd_time_ = node_->now();
      have_last_cmd_time_ = true;
      return BT::NodeStatus::RUNNING;
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x  = effective_forward_speed;
    cmd.angular.z = wz_cmd_ * (effective_forward_speed / std::max(forward_speed_, 1e-6));
    cmd_vel_pub_->publish(cmd);
    last_cmd_time_ = node_->now();
    have_last_cmd_time_ = true;
    return BT::NodeStatus::RUNNING;
  }

  geometry_msgs::msg::TransformStamped backup_robot_tf;
  bool have_backup_tf = tryLookupTf(backup_robot_tf);
  if (have_backup_tf) {
    geometry_msgs::msg::Point steer_target = pickSteeringTarget(backup_robot_tf, true);
    double robot_yaw = tf2::getYaw(backup_robot_tf.transform.rotation);
    double dx = steer_target.x - backup_robot_tf.transform.translation.x;
    double dy = steer_target.y - backup_robot_tf.transform.translation.y;
    double angle_to_goal = std::atan2(dy, dx);

    double relative_angle = angle_to_goal - robot_yaw;
    while (relative_angle >  M_PI) relative_angle -= 2.0 * M_PI;
    while (relative_angle < -M_PI) relative_angle += 2.0 * M_PI;

    relative_angle = applyVTurnOffset(relative_angle, true);

    const double effective_ld = std::min(lookahead_dist_, std::max(std::hypot(dx, dy), 0.05));
    const double target_wz = computePurePursuitWz(relative_angle, effective_ld, backup_speed_);
    const double now_s = node_->now().seconds();
    const double dt = have_last_cmd_time_ ? (now_s - last_cmd_time_.seconds()) : 0.0;
    wz_cmd_ = slewLimit(target_wz, dt);
    last_cmd_time_ = node_->now();
    have_last_cmd_time_ = true;
  }

  bool backup_safe =
    predictedPathIsSafeDebounced(-backup_speed_, wz_cmd_, backup_unsafe_streak_, 1);

  double effective_backup_speed = backup_speed_;

  if (!backup_safe) {
    effective_backup_speed = creepSpeedIfBlocked(backup_speed_, wz_cmd_);
    if (effective_backup_speed > 1e-6) {
      backup_safe = true;
      backup_unsafe_streak_ = 0;
    }
  }

  if (!backup_safe) {
    publishStop();
    RCLCPP_INFO(node_->get_logger(),
      "AngledBackup: predicted obstacle behind, stopped before contact");
    return BT::NodeStatus::SUCCESS;
  }

  const double backup_dist_traveled =
    have_backup_tf ? distanceTraveledSincePhaseStart(backup_robot_tf)
                    : (backup_speed_ * phase_elapsed);

  if (backup_dist_traveled >= max_backup_dist_) {
    publishStop();
    RCLCPP_INFO(node_->get_logger(),
      "AngledBackup: reached max backup distance (%.2fm) without clear line-of-sight",
      backup_dist_traveled);
    return BT::NodeStatus::SUCCESS;
  }

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x  = -effective_backup_speed;
  cmd.angular.z =  wz_cmd_ * (effective_backup_speed / std::max(backup_speed_, 1e-6));
  cmd_vel_pub_->publish(cmd);

  return BT::NodeStatus::RUNNING;
}

void AngledBackupAction::onHalted()
{
  publishStop();
}

}  // namespace nav2_bt_nodes

extern "C" void BT_RegisterNodesFromPlugin(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<nav2_bt_nodes::AngledBackupAction>("AngledBackup");
  factory.registerNodeType<nav2_bt_nodes::MissionElapsedGate>("MissionElapsedGate");
  factory.registerNodeType<nav2_bt_nodes::ControllerActuallyFailed>("ControllerActuallyFailed");
  factory.registerNodeType<nav2_bt_nodes::NetProgressStalled>("NetProgressStalled");
}