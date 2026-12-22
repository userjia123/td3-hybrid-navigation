
#define DRL


#ifdef DRL
    // DRL模式的代码
#include "drl_navigator/drl_navigator.h"
#include <pluginlib/class_list_macros.h>
#include <tf/tf.h>
#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>
#include <algorithm>
#include "drl_navigator/srvmsgs.h"

PLUGINLIB_EXPORT_CLASS(drl_navigator::DrlNavigator, nav_core::BaseLocalPlanner)

namespace drl_navigator
{
    DrlNavigator::DrlNavigator()
    {
        setlocale(LC_ALL,"");
    }


    DrlNavigator::~DrlNavigator()
    {}


    tf::TransformListener* tf_listener_;
    costmap_2d::Costmap2DROS* costmap_ros_;
    ros::ServiceClient client;


    void DrlNavigator::initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* costmap_ros)
    {
        ROS_INFO("Initializing the TD3 local planner");
        tf_listener_ = new tf::TransformListener();
        costmap_ros_ = costmap_ros;
        // 局部避障客户端
        ros::NodeHandle nh_;
        client = nh_.serviceClient<drl_navigator::srvmsgs>("DRLforSpeed");
        ros::service::waitForService("DRLforSpeed");
    }


    std::vector<geometry_msgs::PoseStamped> global_plan_;
    int target_index_;
    bool pose_adjusting_;
    bool goal_reached_;


    bool DrlNavigator::setPlan(const std::vector<geometry_msgs::PoseStamped>& plan)
    {
        target_index_ = 0;
        global_plan_ = plan;
        pose_adjusting_ = false;
        goal_reached_ = false;
        return true;
    }


    int temp_index = 0;


    bool DrlNavigator::computeVelocityCommands(geometry_msgs::Twist& cmd_vel)
    {
        cmd_vel = geometry_msgs::Twist();
        if (costmap_ros_ == nullptr || global_plan_.empty())
        {
            ROS_WARN_THROTTLE(2.0, "DRL local planner has no valid costmap or plan");
            return false;
        }

        target_index_ = std::max(0, std::min(target_index_,
                                  static_cast<int>(global_plan_.size()) - 1));

        // 获取代价地图的数据
        costmap_2d::Costmap2D* costmap = costmap_ros_->getCostmap();
        unsigned char* map_data = costmap->getCharMap();
        unsigned int size_x = costmap->getSizeInCellsX();

        const int check_end = std::min(target_index_ + 40,
                                       static_cast<int>(global_plan_.size()));
        for(int i = target_index_; i < check_end; i++)
        {
            geometry_msgs::PoseStamped pose_odom;
            geometry_msgs::PoseStamped source_pose = global_plan_[i];
            source_pose.header.stamp = ros::Time(0);
            try
            {
                tf_listener_->transformPose(costmap_ros_->getGlobalFrameID(),
                                            source_pose, pose_odom);
            }
            catch (const tf::TransformException& error)
            {
                ROS_WARN_THROTTLE(2.0, "DRL planner transform failed: %s", error.what());
                return false;
            }
            double odom_x = pose_odom.pose.position.x;
            double odom_y = pose_odom.pose.position.y;

            // 检测障碍物
            unsigned int x = 0;
            unsigned int y = 0;
            if (!costmap->worldToMap(odom_x, odom_y, x, y))
            {
                ROS_WARN_THROTTLE(2.0, "Global plan leaves the local costmap");
                continue;
            }
            const unsigned int map_index = y * size_x + x;
            unsigned char cost = map_data[map_index];
            if (cost >= 240)
            {
                ROS_WARN("检测到障碍物！");
                // 计算障碍物之外的导航点（临时导航点）
                bool safe_point_found = false;
                for(std::size_t j = static_cast<std::size_t>(i);
                    j < global_plan_.size(); ++j)
                {
                    geometry_msgs::PoseStamped pose_odom_;
                    geometry_msgs::PoseStamped safe_source = global_plan_[j];
                    safe_source.header.stamp = ros::Time(0);
                    try
                    {
                        tf_listener_->transformPose(costmap_ros_->getGlobalFrameID(),
                                                    safe_source, pose_odom_);
                    }
                    catch (const tf::TransformException& error)
                    {
                        ROS_WARN_THROTTLE(2.0, "Safe-point transform failed: %s", error.what());
                        return false;
                    }
                    double odom_x_ = pose_odom_.pose.position.x;
                    double odom_y_ = pose_odom_.pose.position.y;

                    unsigned int x_ = 0;
                    unsigned int y_ = 0;
                    if (!costmap->worldToMap(odom_x_, odom_y_, x_, y_))
                    {
                        continue;
                    }
                    const unsigned int map_index_ = y_ * size_x + x_;
                    unsigned char cost_ = map_data[map_index_];
                    if (cost_ <= 10)
                    {
                        temp_index = static_cast<int>(j);
                        safe_point_found = true;
                        break;
                    }
                }

                if (!safe_point_found)
                {
                    ROS_WARN_THROTTLE(2.0, "No safe path point after obstacle");
                    return false;
                }

                // 计算机器人与临时导航点之间的距离
                geometry_msgs::PoseStamped pose_base;
                geometry_msgs::PoseStamped temp_source = global_plan_[temp_index];
                temp_source.header.stamp = ros::Time(0);
                try
                {
                    tf_listener_->transformPose(costmap_ros_->getBaseFrameID(),
                                                temp_source, pose_base);
                }
                catch (const tf::TransformException& error)
                {
                    ROS_WARN_THROTTLE(2.0, "Temporary target transform failed: %s", error.what());
                    return false;
                }
                double dx = pose_base.pose.position.x;
                double dy = pose_base.pose.position.y;
                double dis = std::sqrt(dx*dx + dy*dy);
                // 距离太远，发送请求
                if (dis > 0.3)
                {
                    drl_navigator::srvmsgs req;
                    req.request.goal_x = global_plan_[temp_index].pose.position.x;
                    req.request.goal_y = global_plan_[temp_index].pose.position.y;
                    bool flag = client.call(req);
                    if (flag)
                    {
                        ROS_INFO("交由强化学习控制，临时目标点（%.2f, %.2f)", req.request.goal_x, req.request.goal_y);
                        if (req.response.vx == -1 && req.response.wz == -1)
                        {
                            cmd_vel.linear.x = 0;
                            cmd_vel.angular.z = 0;
                            return true;
                        }
                        cmd_vel.linear.x = req.response.vx;
                        cmd_vel.angular.z = req.response.wz;
                        return true;
                    }
                    else
                    {
                        ROS_ERROR("强化学习控制失败，重新进行全局规划");
                        return false;
                    }
                }
                // 距离接近，视为已经成功避障，更新target_index_
                else
                {
                    target_index_ = temp_index;
                    ROS_INFO("交由MPC控制");
                }
            }
        }

        // 判断是否到达目标点
        int final_index = global_plan_.size()-1;
        geometry_msgs::PoseStamped pose_final;
        global_plan_[final_index].header.stamp = ros::Time(0);
        tf_listener_->transformPose("base_link",global_plan_[final_index],pose_final);
        if(pose_adjusting_ == false)
        {
            double dx = pose_final.pose.position.x;
            double dy = pose_final.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);
            if(dist < 0.05)
                pose_adjusting_ = true;
        }
        if(pose_adjusting_ == true)
        {
            double final_yaw = tf::getYaw(pose_final.pose.orientation);
            ROS_WARN("调整最终姿态，final_yaw = %.2f",final_yaw);
            cmd_vel.linear.x = pose_final.pose.position.x * 1.5;
            cmd_vel.angular.z = final_yaw * 0.5;
            if(abs(final_yaw) < 0.1)
            {
                goal_reached_ = true;
                ROS_WARN("到达终点！");
                cmd_vel.linear.x = 0;
                cmd_vel.angular.z = 0;
            }
            return true;
        }

        // 选择预瞄点
        geometry_msgs::PoseStamped target_pose;
        double ang = 0.0;
        for(int i = target_index_; i < global_plan_.size(); i++)
        {
            // 将预瞄点转换到机器人坐标系
            geometry_msgs::PoseStamped pose_base;
            global_plan_[i].header.stamp = ros::Time(0);
            tf_listener_ -> transformPose("base_link", global_plan_[i], pose_base);
            double dx = pose_base.pose.position.x;
            double dy = pose_base.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);
            ang = atan2(dy, dx);

            // 更新target_index_
            if (dist > 0.5)
            {
                target_pose = pose_base;
                target_index_ = i;
                ROS_WARN("选择第 %d 个路径点作为临时目标，距离=%.2f，角度=%.2f", target_index_, dist, ang);
                break;
            }
            if(i == global_plan_.size() - 1) target_pose = pose_base;
        }

        // 速度控制
        double wz = ang * 0.5;
        double vx = 0.0;
        // 偏航太大时线速度为0
        if (target_pose.pose.position.x > 0 && abs(ang) < 1) vx = target_pose.pose.position.x * 0.5;
        // 限制速度大小
        if (vx > 0.2) vx = 0.2;
        if (wz > 0.2) wz = 0.2;
        else if(wz < -0.2) wz = -0.2;
        cmd_vel.linear.x = vx;
        cmd_vel.angular.z = wz;
        return true;
    }


    bool DrlNavigator::isGoalReached()
    {
        return goal_reached_;
    }
}

#else
    // 改进传统模式的代码（寻找安全点等）


#include "drl_navigator/drl_navigator.h"
#include <pluginlib/class_list_macros.h>
#include <tf/tf.h>
#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>

// 添加条件编译：只有定义了USE_DRL宏时才包含DRL服务消息头文件
#ifdef USE_DRL
#include "drl_navigator/srvmsgs.h"
#endif

PLUGINLIB_EXPORT_CLASS(drl_navigator::DrlNavigator, nav_core::BaseLocalPlanner)

namespace drl_navigator
{
    DrlNavigator::DrlNavigator()
    {
        setlocale(LC_ALL,"");
    }


    DrlNavigator::~DrlNavigator()
    {}


    tf::TransformListener* tf_listener_;
    costmap_2d::Costmap2DROS* costmap_ros_;

    // 添加条件编译：只有定义了USE_DRL宏时才声明服务客户端
#ifdef USE_DRL
    ros::ServiceClient client;
    int temp_index = 0;
#endif


    void DrlNavigator::initialize(std::string name, tf2_ros::Buffer* tf, costmap_2d::Costmap2DROS* costmap_ros)
    {
        ROS_INFO("Initializing the TD3 local planner");
        tf_listener_ = new tf::TransformListener();
        costmap_ros_ = costmap_ros;

        // 添加条件编译：只有定义了USE_DRL宏时才初始化服务客户端
#ifdef USE_DRL
        // 局部避障客户端
        ros::NodeHandle nh_;
        client = nh_.serviceClient<drl_navigator::srvmsgs>("DRLforSpeed");
        ros::service::waitForService("DRLforSpeed");
#endif
    }


    std::vector<geometry_msgs::PoseStamped> global_plan_;
    int target_index_;
    bool pose_adjusting_;
    bool goal_reached_;


    bool DrlNavigator::setPlan(const std::vector<geometry_msgs::PoseStamped>& plan)
    {
        target_index_ = 0;
        global_plan_ = plan;
        pose_adjusting_ = false;
        goal_reached_ = false;
        return true;
    }


    bool DrlNavigator::computeVelocityCommands(geometry_msgs::Twist& cmd_vel)
    {
        // 获取代价地图的数据
        costmap_2d::Costmap2D* costmap = costmap_ros_->getCostmap();
        unsigned char* map_data = costmap->getCharMap();
        unsigned int size_x = costmap->getSizeInCellsX();
        unsigned int size_y = costmap->getSizeInCellsY();

        // 添加条件编译：只有定义了USE_DRL宏时才执行DRL相关逻辑
#ifdef USE_DRL
        for(int i = target_index_; i < target_index_ + 40 && i < global_plan_.size(); i++)
        {
            geometry_msgs::PoseStamped pose_odom;
            global_plan_[i].header.stamp = ros::Time(0);
            tf_listener_ -> transformPose("odom", global_plan_[i], pose_odom);
            double odom_x = pose_odom.pose.position.x;
            double odom_y = pose_odom.pose.position.y;

            double origin_x = costmap->getOriginX();
            double origin_y = costmap->getOriginY();
            double local_x = odom_x - origin_x;
            double local_y = odom_y - origin_y;
            int x = local_x / costmap->getResolution();
            int y = local_y / costmap->getResolution();

            // 确保坐标在地图范围内
            if (x >= 0 && x < (int)size_x && y >= 0 && y < (int)size_y) {
                // 检测障碍物
                int map_index = y * size_x + x;
                unsigned char cost = map_data[map_index];
                if (cost >= 240)
                {
                    ROS_WARN("检测到障碍物！");
                    // 计算障碍物之外的导航点（临时导航点）
                    for(int j = i; j < global_plan_.size(); j++)
                    {
                        geometry_msgs::PoseStamped pose_odom_;
                        global_plan_[j].header.stamp = ros::Time(0);
                        tf_listener_ -> transformPose("odom", global_plan_[j], pose_odom_);
                        double odom_x_ = pose_odom_.pose.position.x;
                        double odom_y_ = pose_odom_.pose.position.y;

                        double origin_x_ = costmap->getOriginX();
                        double origin_y_ = costmap->getOriginY();
                        double local_x_ = odom_x_ - origin_x_;
                        double local_y_ = odom_y_ - origin_y_;
                        int x_ = local_x_ / costmap->getResolution();
                        int y_ = local_y_ / costmap->getResolution();

                        // 确保坐标在地图范围内
                        if (x_ >= 0 && x_ < (int)size_x && y_ >= 0 && y_ < (int)size_y) {
                            int map_index_ = y_ * size_x + x_;
                            unsigned char cost_ = map_data[map_index_];
                            if (cost_ <= 10 || j == global_plan_.size() - 1)
                            {
                                temp_index = j;
                                break;
                            }
                        }
                    }

                    // 计算机器人与临时导航点之间的距离
                    geometry_msgs::PoseStamped pose_base;
                    tf_listener_ -> transformPose("base_link", global_plan_[temp_index], pose_base);
                    double dx = pose_base.pose.position.x;
                    double dy = pose_base.pose.position.y;
                    double dis = std::sqrt(dx*dx + dy*dy);
                    // 距离太远，发送请求
                    if (dis > 0.3)
                    {
                        drl_navigator::srvmsgs req;
                        req.request.goal_x = global_plan_[temp_index].pose.position.x;
                        req.request.goal_y = global_plan_[temp_index].pose.position.y;
                        bool flag = client.call(req);
                        if (flag)
                        {
                            ROS_INFO("交由强化学习控制，临时目标点（%.2f, %.2f)", req.request.goal_x, req.request.goal_y);
                            if (req.response.vx == -1 && req.response.wz == -1)
                            {
                                cmd_vel.linear.x = 0;
                                cmd_vel.angular.z = 0;
                                return true;
                            }
                            cmd_vel.linear.x = req.response.vx;
                            cmd_vel.angular.z = req.response.wz;
                            return true;
                        }
                        else
                        {
                            ROS_ERROR("强化学习控制失败，重新进行全局规划");
                            return false;
                        }
                    }
                    // 距离接近，视为已经成功避障，更新target_index_
                    else
                    {
                        target_index_ = temp_index;
                        ROS_INFO("交由MPC控制");
                    }
                }
            }
        }
#else
        // 当没有定义USE_DRL时，使用传统避障逻辑
        bool obstacle_detected = false;
        int safe_index = target_index_;

        for(int i = target_index_; i < target_index_ + 40 && i < global_plan_.size(); i++)
        {
            geometry_msgs::PoseStamped pose_odom;
            global_plan_[i].header.stamp = ros::Time(0);
            tf_listener_ -> transformPose("odom", global_plan_[i], pose_odom);
            double odom_x = pose_odom.pose.position.x;
            double odom_y = pose_odom.pose.position.y;

            double origin_x = costmap->getOriginX();
            double origin_y = costmap->getOriginY();
            double local_x = odom_x - origin_x;
            double local_y = odom_y - origin_y;
            int x = local_x / costmap->getResolution();
            int y = local_y / costmap->getResolution();

            // 确保坐标在地图范围内
            if (x >= 0 && x < (int)size_x && y >= 0 && y < (int)size_y) {
                // 检测障碍物
                int map_index = y * size_x + x;
                unsigned char cost = map_data[map_index];
                if (cost >= 240)
                {
                    ROS_WARN("检测到障碍物！位置: (%.2f, %.2f)", odom_x, odom_y);
                    obstacle_detected = true;

                    // 寻找安全点 - 向后查找直到找到低代价区域
                    for(int j = i + 1; j < global_plan_.size(); j++)
                    {
                        geometry_msgs::PoseStamped pose_odom_;
                        global_plan_[j].header.stamp = ros::Time(0);
                        tf_listener_ -> transformPose("odom", global_plan_[j], pose_odom_);
                        double odom_x_ = pose_odom_.pose.position.x;
                        double odom_y_ = pose_odom_.pose.position.y;

                        double origin_x_ = costmap->getOriginX();
                        double origin_y_ = costmap->getOriginY();
                        double local_x_ = odom_x_ - origin_x_;
                        double local_y_ = odom_y_ - origin_y_;
                        int x_ = local_x_ / costmap->getResolution();
                        int y_ = local_y_ / costmap->getResolution();

                        // 确保坐标在地图范围内
                        if (x_ >= 0 && x_ < (int)size_x && y_ >= 0 && y_ < (int)size_y) {
                            int map_index_ = y_ * size_x + x_;
                            unsigned char cost_ = map_data[map_index_];
                            if (cost_ <= 50)  // 找到相对安全的点
                            {
                                safe_index = j;
                                break;
                            }
                        }
                    }

                    // 如果找到了安全点，更新目标索引
                    if (safe_index > target_index_) {
                        target_index_ = safe_index;
                        ROS_INFO("已更新目标点到安全位置: %d", target_index_);
                    }
                    else {
                        // 没有找到安全点，执行简单的避障行为
                        ROS_WARN("无法找到安全路径，执行简单避障");
                        cmd_vel.linear.x = 0.0;
                        cmd_vel.angular.z = 0.3;  // 向左旋转
                        return true;
                    }
                    break;  // 处理完障碍物后跳出循环
                }
            }
        }
#endif

        // 判断是否到达目标点
        int final_index = global_plan_.size()-1;
        geometry_msgs::PoseStamped pose_final;
        global_plan_[final_index].header.stamp = ros::Time(0);
        tf_listener_->transformPose("base_link",global_plan_[final_index],pose_final);
        if(pose_adjusting_ == false)
        {
            double dx = pose_final.pose.position.x;
            double dy = pose_final.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);
            if(dist < 0.05)
                pose_adjusting_ = true;
        }
        if(pose_adjusting_ == true)
        {
            double final_yaw = tf::getYaw(pose_final.pose.orientation);
            ROS_WARN("调整最终姿态，final_yaw = %.2f",final_yaw);
            cmd_vel.linear.x = pose_final.pose.position.x * 1.5;
            cmd_vel.angular.z = final_yaw * 0.5;
            if(abs(final_yaw) < 0.1)
            {
                goal_reached_ = true;
                ROS_WARN("到达终点！");
                cmd_vel.linear.x = 0;
                cmd_vel.angular.z = 0;
            }
            return true;
        }

        // 选择预瞄点
        geometry_msgs::PoseStamped target_pose;
        double ang = 0.0;
        bool target_found = false;
        for(int i = target_index_; i < global_plan_.size(); i++)
        {
            // 将预瞄点转换到机器人坐标系
            geometry_msgs::PoseStamped pose_base;
            global_plan_[i].header.stamp = ros::Time(0);
            tf_listener_ -> transformPose("base_link", global_plan_[i], pose_base);
            double dx = pose_base.pose.position.x;
            double dy = pose_base.pose.position.y;
            double dist = std::sqrt(dx*dx + dy*dy);
            ang = atan2(dy, dx);

            // 更新target_index_
            if (dist > 0.5)
            {
                target_pose = pose_base;
                target_index_ = i;
                ROS_WARN("选择第 %d 个路径点作为临时目标，距离=%.2f，角度=%.2f", target_index_, dist, ang);
                target_found = true;
                break;
            }
            if(i == global_plan_.size() - 1) {
                target_pose = pose_base;
                target_found = true;
            }
        }

        if (!target_found) {
            // 如果没有找到合适的预瞄点，使用最后一个点
            target_index_ = global_plan_.size() - 1;
            tf_listener_->transformPose("base_link", global_plan_[target_index_], target_pose);
            double dx = target_pose.pose.position.x;
            double dy = target_pose.pose.position.y;
            ang = atan2(dy, dx);
        }

        // 速度控制
        double wz = ang * 0.5;
        double vx = 0.0;
        // 偏航太大时线速度为0
        if (target_pose.pose.position.x > 0 && abs(ang) < 1) vx = target_pose.pose.position.x * 0.5;
        // 限制速度大小
        if (vx > 0.2) vx = 0.2;
        if (wz > 0.2) wz = 0.2;
        else if(wz < -0.2) wz = -0.2;
        cmd_vel.linear.x = vx;
        cmd_vel.angular.z = wz;
        return true;
    }


    bool DrlNavigator::isGoalReached()
    {
        return goal_reached_;
    }
}

#endif
