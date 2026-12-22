cmake_minimum_required(VERSION 2.8.3)
project(task_executor)

# Find catkin
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  move_base_msgs
  actionlib_msgs
  task_msgs
)

# Catkin package definition
catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs move_base_msgs actionlib_msgs task_msgs
)

# Install Python scripts
catkin_install_python(PROGRAMS
  src/task_executor_node.py
  src/task_manager.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

# Install config files
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
