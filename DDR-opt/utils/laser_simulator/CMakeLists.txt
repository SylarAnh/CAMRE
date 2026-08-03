cmake_minimum_required(VERSION 3.5)
project(laser_simulator)
SET(CMAKE_BUILD_TYPE Release) 
SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -use_fast_math")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  pcl_ros
  sensor_msgs
  geometry_msgs
  nav_msgs
  carstatemsgs
)

catkin_package(
  DEPENDS Eigen
  CATKIN_DEPENDS roscpp pcl_ros carstatemsgs
)

find_package(PCL REQUIRED)

include_directories(
  SYSTEM 
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(
  laser_sim_node
  src/laser_sim_node.cpp
)

target_link_libraries( 
  laser_sim_node
  ${catkin_LIBRARIES}
)

add_executable(
  transmit_odom_node
  src/transmit_odom.cpp
)

target_link_libraries( 
  transmit_odom_node
  ${catkin_LIBRARIES}
)



# 确保依赖的消息/服务头在本包编译前已生成，避免并行编译竞态
add_dependencies(laser_sim_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(transmit_odom_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
