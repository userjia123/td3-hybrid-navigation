cmake_minimum_required(VERSION 3.0.2)
project(td3_pioneer3dx)

find_package(catkin REQUIRED)
catkin_package()

install(DIRECTORY launch meshes xacro
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md LICENSE-MIT LICENSE-Velodyne
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
