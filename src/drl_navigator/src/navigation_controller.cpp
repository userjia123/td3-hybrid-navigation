#include "drl_navigator/navigation_controller.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
template <typename T>
T clampValue(const T value, const T lower, const T upper)
{
  return std::max(lower, std::min(value, upper));
}
}  // namespace

namespace drl_navigator
{

NavigationController::NavigationController()
  : nh_(),
    private_nh_("~"),
    tf_listener_(new tf::TransformListener()),
    has_costmap_(false),
    has_global_path_(false),
    path_updated_(false),
    goal_reached_(false),
    target_index_(0),
    temp_index_(0),
    first_obstacle_index_(0),
    current_state_(IDLE),
    obstacle_hit_count_(0)
{
  std::string costmap_topic;
  std::string path_topic;
  std::string goal_topic;
  std::string velocity_topic;
  std::string drl_service;
  double state_machine_frequency;

  private_nh_.param<std::string>("costmap_topic", costmap_topic,
                                 "/global_planner/costmap/costmap");
  private_nh_.param<std::string>("path_topic", path_topic,
                                 "/global_planner/planner/plan");
  private_nh_.param<std::string>("goal_topic", goal_topic,
                                 "/move_base_simple/goal");
  private_nh_.param<std::string>("velocity_topic", velocity_topic, "/cmd_vel");
  private_nh_.param<std::string>("drl_service", drl_service, "DRLforSpeed");
  private_nh_.param<std::string>("base_frame", base_frame_, "base_footprint");
  private_nh_.param<std::string>("map_frame", map_frame_, "map");

  private_nh_.param("obstacle_threshold", obstacle_threshold_, 70);
  private_nh_.param("safe_cost_threshold", safe_cost_threshold_, 25);
  private_nh_.param("obstacle_enter_cycles", obstacle_enter_cycles_, 3);
  private_nh_.param("obstacle_check_distance", obstacle_check_distance_, 1.2);
  private_nh_.param("rejoin_clearance", rejoin_clearance_, 0.4);
  private_nh_.param("drl_activation_distance", drl_activation_distance_, 0.3);
  private_nh_.param("goal_tolerance", goal_tolerance_, 0.05);
  private_nh_.param("pose_adjust_tolerance", pose_adjust_tolerance_, 0.10);
  private_nh_.param("lookahead_distance", lookahead_distance_, 0.50);
  private_nh_.param("max_linear_speed", max_linear_speed_, 0.40);
  private_nh_.param("max_angular_speed", max_angular_speed_, 0.60);
  private_nh_.param("linear_gain", linear_gain_, 0.30);
  private_nh_.param("angular_gain", angular_gain_, 0.80);
  private_nh_.param("robot_half_width", robot_half_width_, 0.22);
  private_nh_.param("unknown_is_obstacle", unknown_is_obstacle_, true);
  private_nh_.param("rejoin_guard", rejoin_guard_, false);
  private_nh_.param("state_machine_frequency", state_machine_frequency, 10.0);

  obstacle_enter_cycles_ = std::max(1, obstacle_enter_cycles_);
  state_machine_frequency = std::max(1.0, state_machine_frequency);

  costmap_sub_ = nh_.subscribe(costmap_topic, 1,
                               &NavigationController::costmapCallback, this);
  path_sub_ = nh_.subscribe(path_topic, 1,
                            &NavigationController::globalPathCallback, this);
  goal_sub_ = nh_.subscribe(goal_topic, 1,
                            &NavigationController::goalCallback, this);
  velocity_pub_ = nh_.advertise<geometry_msgs::Twist>(velocity_topic, 1);
  // The Python Actor may finish loading after this node starts. Resolve its
  // connection on each request so a late start or restart can recover.
  client_ = nh_.serviceClient<drl_navigator::srvmsgs>(drl_service, false);
  state_machine_timer_ = nh_.createTimer(
      ros::Duration(1.0 / state_machine_frequency),
      &NavigationController::stateMachineLoop, this);

  ROS_INFO_STREAM("Navigation controller ready: path=" << path_topic
                  << ", costmap=" << costmap_topic
                  << ", base_frame=" << base_frame_);
}

NavigationController::~NavigationController()
{
  publishVelocity(0.0, 0.0);
  delete tf_listener_;
}

void NavigationController::costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{
  boost::mutex::scoped_lock lock(data_mutex_);
  global_costmap_ = *msg;
  has_costmap_ = !global_costmap_.data.empty();
}

void NavigationController::globalPathCallback(const nav_msgs::Path::ConstPtr& msg)
{
  boost::mutex::scoped_lock lock(data_mutex_);
  global_path_ = *msg;
  has_global_path_ = !global_path_.poses.empty();
  path_updated_ = has_global_path_;
  goal_reached_ = false;
  obstacle_hit_count_ = 0;

  if (!has_global_path_)
  {
    target_index_ = 0;
    publishVelocity(0.0, 0.0);
    ROS_WARN_THROTTLE(2.0, "Received an empty global path");
  }
}

void NavigationController::goalCallback(
    const geometry_msgs::PoseStamped::ConstPtr& /*msg*/)
{
  boost::mutex::scoped_lock lock(data_mutex_);
  has_global_path_ = false;
  path_updated_ = false;
  goal_reached_ = false;
  obstacle_hit_count_ = 0;
  target_index_ = 0;
  temp_index_ = 0;
  transitionTo(IDLE);
  publishVelocity(0.0, 0.0);
}

void NavigationController::stateMachineLoop(const ros::TimerEvent& /*event*/)
{
  boost::mutex::scoped_lock lock(data_mutex_);

  switch (current_state_)
  {
    case IDLE:
      handleIdleState();
      break;
    case NAVIGATING:
      handleNavigatingState();
      break;
    case OBSTACLE:
      handleObstacleState();
      break;
    case WAIT_FOR_CLEAR:
      handleWaitForClear();
      break;
    case POSE_ADJUSTMENT:
      handlePoseAdjustmentState();
      break;
    case GOAL_REACHED:
      handleGoalReachedState();
      break;
    default:
      transitionTo(IDLE);
      break;
  }
}

void NavigationController::handleIdleState()
{
  publishVelocity(0.0, 0.0);
  if (has_costmap_ && has_global_path_ && !global_path_.poses.empty())
  {
    transitionTo(NAVIGATING);
  }
}

void NavigationController::handleNavigatingState()
{
  if (!has_global_path_ || global_path_.poses.empty())
  {
    publishVelocity(0.0, 0.0);
    transitionTo(IDLE);
    return;
  }

  // Obstacle checks start at measured progress, not at the steering target.
  if (!updateClosestPathIndex())
  {
    publishVelocity(0.0, 0.0);
    return;
  }
  path_updated_ = false;

  geometry_msgs::PoseStamped final_pose_base;
  if (!transformPathPoseToBase(global_path_.poses.size() - 1, final_pose_base))
  {
    publishVelocity(0.0, 0.0);
    return;
  }

  const double goal_distance = std::hypot(final_pose_base.pose.position.x,
                                          final_pose_base.pose.position.y);
  if (goal_distance <= goal_tolerance_)
  {
    transitionTo(POSE_ADJUSTMENT);
    publishVelocity(0.0, 0.0);
    return;
  }

  if (checkObstacleAhead())
  {
    ++obstacle_hit_count_;
    if (obstacle_hit_count_ >= obstacle_enter_cycles_)
    {
      if (findSafePath())
      {
        transitionTo(OBSTACLE);
        publishVelocity(0.0, 0.0);
        return;
      }
      if (rejoin_guard_)
      {
        publishVelocity(0.0, 0.0);
        return;
      }
    }
  }
  else
  {
    obstacle_hit_count_ = 0;
  }

  geometry_msgs::PoseStamped target_base;
  if (!transformPathPoseToBase(lookaheadIndex(), target_base))
  {
    publishVelocity(0.0, 0.0);
    return;
  }

  const double x = target_base.pose.position.x;
  const double y = target_base.pose.position.y;
  const double distance = std::hypot(x, y);
  const double heading_error = std::atan2(y, x);

  if (x <= 0.0 || std::fabs(heading_error) > 1.0)
  {
    const double angular = clampValue(angular_gain_ * heading_error,
                                      -max_angular_speed_, max_angular_speed_);
    publishVelocity(0.0, angular);
    return;
  }

  const double curvature = 2.0 * y / std::max(0.01, distance * distance);
  double linear = max_linear_speed_ / (1.0 + 1.5 * std::fabs(curvature));
  linear = std::min(linear, linear_gain_ * goal_distance);
  linear = clampValue(linear, 0.05, max_linear_speed_);
  const double angular = clampValue(linear * curvature,
                                    -max_angular_speed_, max_angular_speed_);
  publishVelocity(linear, angular);
}

void NavigationController::handleObstacleState()
{
  if (!has_global_path_ || global_path_.poses.empty() ||
      temp_index_ >= global_path_.poses.size())
  {
    publishVelocity(0.0, 0.0);
    transitionTo(IDLE);
    return;
  }

  geometry_msgs::PoseStamped target_base;
  if (!transformPathPoseToBase(temp_index_, target_base))
  {
    publishVelocity(0.0, 0.0);
    return;
  }

  const double x = target_base.pose.position.x;
  const double y = target_base.pose.position.y;
  if (std::hypot(x, y) <= drl_activation_distance_)
  {
    target_index_ = temp_index_;
    obstacle_hit_count_ = 0;
    transitionTo(NAVIGATING);
    publishVelocity(0.0, 0.0);
    return;
  }

  // Optional simulation experiment. If the policy turns too far away from
  // the rejoin point, hold position until the original corridor clears.
  if (rejoin_guard_ && std::fabs(std::atan2(y, x)) > 1.0)
  {
    publishVelocity(0.0, 0.0);
    last_checked_grid_ = global_costmap_.header.stamp;
    clear_grids_ = 0;
    transitionTo(WAIT_FOR_CLEAR);
    return;
  }

  if (!client_.exists())
  {
    ROS_WARN_THROTTLE(2.0, "DRL velocity service is unavailable");
    publishVelocity(0.0, 0.0);
    return;
  }

  drl_navigator::srvmsgs service;
  service.request.goal_x = x;
  service.request.goal_y = y;
  if (!client_.call(service))
  {
    ROS_WARN_THROTTLE(2.0, "DRL velocity service call failed");
    publishVelocity(0.0, 0.0);
    return;
  }

  if (service.response.vx == -1.0 && service.response.wz == -1.0)
  {
    target_index_ = temp_index_;
    obstacle_hit_count_ = 0;
    transitionTo(NAVIGATING);
    publishVelocity(0.0, 0.0);
    return;
  }

  if (service.response.vx == -2.0 && service.response.wz == -2.0)
  {
    publishVelocity(-0.05, 0.0);
    return;
  }

  publishVelocity(clampValue(service.response.vx, -max_linear_speed_,
                             max_linear_speed_),
                  clampValue(service.response.wz, -max_angular_speed_,
                             max_angular_speed_));
}

void NavigationController::handleWaitForClear()
{
  publishVelocity(0.0, 0.0);
  if (!has_global_path_ || path_updated_)
  {
    transitionTo(IDLE);
    return;
  }
  if (!has_costmap_ || global_costmap_.header.stamp <= last_checked_grid_)
  {
    return;
  }
  last_checked_grid_ = global_costmap_.header.stamp;
  // Count distinct grid updates, not controller timer ticks.
  if (!updateClosestPathIndex() || checkObstacleAhead() || !connectorClear())
  {
    clear_grids_ = 0;
    return;
  }
  if (++clear_grids_ >= 2)
  {
    obstacle_hit_count_ = 0;
    transitionTo(NAVIGATING);
  }
}

void NavigationController::handlePoseAdjustmentState()
{
  if (!has_global_path_ || global_path_.poses.empty())
  {
    transitionTo(IDLE);
    publishVelocity(0.0, 0.0);
    return;
  }

  geometry_msgs::PoseStamped final_pose_base;
  if (!transformPathPoseToBase(global_path_.poses.size() - 1, final_pose_base))
  {
    publishVelocity(0.0, 0.0);
    return;
  }

  const double target_yaw = tf::getYaw(final_pose_base.pose.orientation);
  if (std::fabs(target_yaw) <= pose_adjust_tolerance_)
  {
    goal_reached_ = true;
    transitionTo(GOAL_REACHED);
    publishVelocity(0.0, 0.0);
    return;
  }

  publishVelocity(0.0, clampValue(angular_gain_ * target_yaw,
                                  -max_angular_speed_, max_angular_speed_));
}

void NavigationController::handleGoalReachedState()
{
  publishVelocity(0.0, 0.0);
  ROS_INFO_THROTTLE(5.0, "Navigation goal reached");
}

void NavigationController::transitionTo(const states new_state)
{
  if (current_state_ == new_state)
  {
    return;
  }

  ROS_INFO("Navigation state: %d -> %d", static_cast<int>(current_state_),
           static_cast<int>(new_state));
  current_state_ = new_state;
}

bool NavigationController::updateClosestPathIndex()
{
  // Search the whole plan once. Then follow the current branch so a crossing
  // or a hairpin cannot jump the obstacle window to a later part of the plan.
  const std::size_t begin = path_updated_ ? 0 : target_index_;
  double closest_distance = std::numeric_limits<double>::max();
  std::size_t closest_index = begin;
  double along_path = 0.0;
  for (std::size_t i = begin; i < global_path_.poses.size(); ++i)
  {
    if (!path_updated_ && i > begin)
    {
      const auto& prev = global_path_.poses[i - 1].pose.position;
      const auto& point = global_path_.poses[i].pose.position;
      along_path += std::hypot(point.x - prev.x, point.y - prev.y);
    }
    geometry_msgs::PoseStamped pose_base;
    if (!transformPathPoseToBase(i, pose_base))
    {
      return false;
    }
    const double distance = std::hypot(pose_base.pose.position.x,
                                       pose_base.pose.position.y);
    if (distance < closest_distance)
    {
      closest_distance = distance;
      closest_index = i;
    }
    if (!path_updated_ && along_path >= lookahead_distance_)
    {
      break;
    }
  }
  target_index_ = closest_index;
  return closest_index < global_path_.poses.size();
}

bool NavigationController::transformPathPoseToBase(
    const std::size_t index, geometry_msgs::PoseStamped& pose_base) const
{
  if (index >= global_path_.poses.size())
  {
    return false;
  }

  geometry_msgs::PoseStamped source = global_path_.poses[index];
  if (source.header.frame_id.empty())
  {
    source.header.frame_id = global_path_.header.frame_id.empty()
                                 ? map_frame_
                                 : global_path_.header.frame_id;
  }
  source.header.stamp = ros::Time(0);

  try
  {
    tf_listener_->transformPose(base_frame_, source, pose_base);
    return true;
  }
  catch (const tf::TransformException& error)
  {
    ROS_WARN_THROTTLE(2.0, "Path transform failed: %s", error.what());
    return false;
  }
}

std::size_t NavigationController::lookaheadIndex() const
{
  std::size_t index = target_index_;
  double distance = 0.0;
  while (index + 1 < global_path_.poses.size() && distance < lookahead_distance_)
  {
    const auto& a = global_path_.poses[index].pose.position;
    const auto& b = global_path_.poses[index + 1].pose.position;
    distance += std::hypot(b.x - a.x, b.y - a.y);
    ++index;
  }
  return index;
}

bool NavigationController::connectorClear() const
{
  // The standalone planner publishes an axis-aligned grid and path in map.
  tf::StampedTransform base;
  try
  {
    tf_listener_->lookupTransform(map_frame_, base_frame_, ros::Time(0), base);
  }
  catch (const tf::TransformException&)
  {
    return false;
  }
  const double x = base.getOrigin().x(), y = base.getOrigin().y();
  const auto& goal = global_path_.poses[lookaheadIndex()].pose.position;
  const double dx = goal.x - x, dy = goal.y - y;
  const double length = std::hypot(dx, dy);
  const double step = global_costmap_.info.resolution * 0.5;
  if (step <= 0.0 || length > obstacle_check_distance_)
  {
    return false;
  }
  const int steps = std::max(1, static_cast<int>(std::ceil(length / step)));
  for (int i = 0; i <= steps; ++i)
  {
    int cost = 0;
    if (!mapCost(x + dx * i / steps, y + dy * i / steps, cost) || !isSafeCost(cost))
    {
      return false;
    }
  }
  return true;
}

bool NavigationController::checkObstacleAhead()
{
  if (!has_costmap_ || global_path_.poses.empty())
  {
    return false;
  }

  double traversed = 0.0;
  const std::size_t begin = std::min(target_index_, global_path_.poses.size() - 1);
  for (std::size_t i = begin; i < global_path_.poses.size(); ++i)
  {
    if (i > begin)
    {
      const geometry_msgs::Point& previous = global_path_.poses[i - 1].pose.position;
      const geometry_msgs::Point& current = global_path_.poses[i].pose.position;
      traversed += std::hypot(current.x - previous.x, current.y - previous.y);
      if (traversed > obstacle_check_distance_)
      {
        break;
      }
    }

    int cost = 0;
    if (!pathPointCost(i, cost) || isObstacleCost(cost))
    {
      first_obstacle_index_ = i;
      return true;
    }
  }
  return false;
}

bool NavigationController::findSafePath()
{
  if (first_obstacle_index_ >= global_path_.poses.size())
  {
    return false;
  }

  bool obstacle_seen = false;
  double safe_distance = 0.0;
  for (std::size_t i = first_obstacle_index_; i < global_path_.poses.size(); ++i)
  {
    int cost = 0;
    const bool inside_map = pathPointCost(i, cost);
    const bool obstacle = !inside_map || isObstacleCost(cost);

    if (obstacle)
    {
      obstacle_seen = true;
      safe_distance = 0.0;
      continue;
    }

    if (!obstacle_seen || !isSafeCost(cost))
    {
      safe_distance = 0.0;
      continue;
    }

    if (i > first_obstacle_index_)
    {
      const geometry_msgs::Point& previous = global_path_.poses[i - 1].pose.position;
      const geometry_msgs::Point& current = global_path_.poses[i].pose.position;
      safe_distance += std::hypot(current.x - previous.x, current.y - previous.y);
    }

    if (safe_distance >= rejoin_clearance_)
    {
      temp_index_ = i;
      return true;
    }
  }

  ROS_WARN_THROTTLE(2.0, "No safe rejoin point found after obstacle");
  return false;
}

bool NavigationController::pathPointCost(const std::size_t index, int& cost) const
{
  if (index >= global_path_.poses.size())
  {
    return false;
  }
  const auto& point = global_path_.poses[index].pose.position;
  return mapCost(point.x, point.y, cost);
}

bool NavigationController::mapCost(double x, double y, int& cost) const
{
  if (!has_costmap_ || global_costmap_.info.resolution <= 0.0 ||
      global_costmap_.info.width == 0 || global_costmap_.info.height == 0)
  {
    return false;
  }

  const double origin_x = global_costmap_.info.origin.position.x;
  const double origin_y = global_costmap_.info.origin.position.y;
  const double resolution = global_costmap_.info.resolution;
  const int map_x = static_cast<int>(std::floor((x - origin_x) / resolution));
  const int map_y = static_cast<int>(std::floor((y - origin_y) / resolution));

  if (map_x < 0 || map_y < 0 ||
      map_x >= static_cast<int>(global_costmap_.info.width) ||
      map_y >= static_cast<int>(global_costmap_.info.height))
  {
    return false;
  }

  const std::size_t data_index =
      static_cast<std::size_t>(map_y) * global_costmap_.info.width +
      static_cast<std::size_t>(map_x);
  if (data_index >= global_costmap_.data.size())
  {
    return false;
  }
  cost = static_cast<int>(global_costmap_.data[data_index]);
  return true;
}

bool NavigationController::isObstacleCost(const int cost) const
{
  return cost < 0 ? unknown_is_obstacle_ : cost >= obstacle_threshold_;
}

bool NavigationController::isSafeCost(const int cost) const
{
  if (cost < 0)
  {
    return !unknown_is_obstacle_;
  }
  return cost <= safe_cost_threshold_;
}

void NavigationController::publishVelocity(const double linear,
                                           const double angular)
{
  geometry_msgs::Twist command;
  command.linear.x = linear;
  command.angular.z = angular;
  velocity_pub_.publish(command);
}

}  // namespace drl_navigator
