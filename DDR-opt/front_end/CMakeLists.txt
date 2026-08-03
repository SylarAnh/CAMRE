cmake_minimum_required(VERSION 3.5)
project(front_end)


set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  roscpp
  sensor_msgs
  std_msgs
  visualization_msgs
  plan_env_compare
)

find_package(cmake_modules REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES front_end
 CATKIN_DEPENDS cv_bridge geometry_msgs roscpp sensor_msgs std_msgs visualization_msgs plan_env_compare
#  DEPENDS system_lib
)

add_library( front_end 
  src/jps_planner/graph_search.cpp
  src/jps_planner/jps_planner.cpp
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS} 
  ${PCL_INCLUDE_DIRS}
)


# 确保依赖的消息头（carstatemsgs 等）在本包编译前已生成，避免并行编译竞态
add_dependencies(front_end ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
