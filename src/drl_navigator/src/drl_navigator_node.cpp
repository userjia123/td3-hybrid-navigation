#include "drl_navigator/navigation_controller.h"
#include <ros/ros.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "drl_navigator");
    drl_navigator::NavigationController controller;
    ros::spin();
    return 0;
}
