#ifndef DRL_NAVIGATOR_NAVIGATION_CONTROLLER_H
#define DRL_NAVIGATOR_NAVIGATION_CONTROLLER_H

#include <boost/thread/mutex.hpp>
#include <cstddef>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <string>
#include <tf/transform_datatypes.h>
#include <tf/transform_listener.h>

#include "drl_navigator/srvmsgs.h"

namespace drl_navigator
{

class NavigationController
{
public:
  enum states
  {
    IDLE,
    NAVIGATING,
    OBSTACLE,
    POSE_ADJUSTMENT,
    GOAL_REACHED,
    WAIT_FOR_CLEAR
  };

  NavigationController();
  ~NavigationController();

  void costmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg);
  void globalPathCallback(const nav_msgs::Path::ConstPtr& msg);
  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void stateMachineLoop(const ros::TimerEvent& event);

private:
  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber costmap_sub_;
  ros::Subscriber path_sub_;
  ros::Subscriber goal_sub_;
  ros::Publisher velocity_pub_;
  ros::ServiceClient client_;
  tf::TransformListener* tf_listener_;

  nav_msgs::OccupancyGrid global_costmap_;
  nav_msgs::Path global_path_;
  bool has_costmap_;
  bool has_global_path_;
  bool path_updated_;
  bool goal_reached_;
  std::size_t target_index_;
  std::size_t temp_index_;
  std::size_t first_obstacle_index_;

  states current_state_;
  ros::Timer state_machine_timer_;
  boost::mutex data_mutex_;

  std::string base_frame_;
  std::string map_frame_;
  int obstacle_threshold_;
  int safe_cost_threshold_;
  int obstacle_enter_cycles_;
  int obstacle_hit_count_;
  double obstacle_check_distance_;
  double rejoin_clearance_;
  double drl_activation_distance_;
  double goal_tolerance_;
  double pose_adjust_tolerance_;
  double lookahead_distance_;
  double max_linear_speed_;
  double max_angular_speed_;
  double linear_gain_;
  double angular_gain_;
  double robot_half_width_;
  bool unknown_is_obstacle_;
  bool rejoin_guard_;
  ros::Time last_checked_grid_;
  int clear_grids_ = 0;

  void handleIdleState();
  void handleNavigatingState();
  void handleObstacleState();
  void handleWaitForClear();
  void handlePoseAdjustmentState();
  void handleGoalReachedState();
  void transitionTo(states new_state);

  bool updateClosestPathIndex();
  std::size_t lookaheadIndex() const;
  bool connectorClear() const;
  bool mapCost(double x, double y, int& cost) const;
  bool transformPathPoseToBase(std::size_t index,
                               geometry_msgs::PoseStamped& pose_base) const;
  bool checkObstacleAhead();
  bool findSafePath();
  bool pathPointCost(std::size_t index, int& cost) const;
  bool isObstacleCost(int cost) const;
  bool isSafeCost(int cost) const;
  void publishVelocity(double linear, double angular);
};

}  // namespace drl_navigator

#endif  // DRL_NAVIGATOR_NAVIGATION_CONTROLLER_H
