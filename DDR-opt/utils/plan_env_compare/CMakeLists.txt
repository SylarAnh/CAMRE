
cmake_minimum_required(VERSION 3.5)
project(plan_env_compare)

set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(catkin REQUIRED COMPONENTS
  carstatemsgs
  gazebo_ros
  roscpp
  rospy
  std_msgs
  gazebo_msgs
  pcl_ros
)

find_package(cmake_modules REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES plan_env_compare
  CATKIN_DEPENDS carstatemsgs gazebo_ros roscpp rospy std_msgs
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS} 
  ${PCL_INCLUDE_DIRS}
)

add_library( plan_env_compare 
  src/sdf_map.cpp 
  src/raycast.cpp
)

target_link_libraries(plan_env_compare 
  ${catkin_LIBRARIES} 
  ${PCL_LIBRARIES}
)

add_executable(exam_node 
  src/sdf_map_exam_node.cpp
)

target_link_libraries(exam_node
  plan_env_compare
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# 确保依赖的消息头（carstatemsgs 等）在本包编译前已生成，避免并行编译竞态
add_dependencies(plan_env_compare ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(exam_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})



