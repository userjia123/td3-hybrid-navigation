#ifndef DRL_NAVIGATOR_H_
#define DRL_NAVIGATOR_H_

#include <ros/ros.h>
#include <nav_core/base_local_planner.h>

namespace drl_navigator
{
    class DrlNavigator : public nav_core::BaseLocalPlanner
    {
        public:
            DrlNavigator();
            ~DrlNavigator();

            void initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* costmap_ros);
            bool setPlan(const std::vector<geometry_msgs::PoseStamped>& plan);
            bool computeVelocityCommands(geometry_msgs::Twist& cmd_vel);
            bool isGoalReached();
    };
}

#endif // DRL_NAVIGATOR_H_
