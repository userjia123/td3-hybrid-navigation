cmake_minimum_required(VERSION 2.8.3)
project(task_msgs)

# Find catkin and required components
find_package(catkin REQUIRED COMPONENTS
  message_generation
  std_msgs
  geometry_msgs
)

# Generate messages
add_message_files(
  FILES
  TaskPoint.msg
  TaskCommand.msg
  TaskStatus.msg
)

# Generate added messages and services
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

# Catkin package definition
catkin_package(
  CATKIN_DEPENDS message_runtime std_msgs geometry_msgs
)

# Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
)
