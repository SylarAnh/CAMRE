cmake_minimum_required(VERSION 3.5)
project(simulator)

set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


find_package(catkin REQUIRED COMPONENTS
  carstatemsgs
  geometry_msgs
  roscpp
  std_msgs
  visualization_msgs
)

find_package(cmake_modules REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES simulator
 CATKIN_DEPENDS carstatemsgs geometry_msgs roscpp std_msgs visualization_msgs
)

find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
include_directories("/usr/include/eigen3")

add_executable(simulator src/simulator.cpp)

target_link_libraries(simulator
  ${catkin_LIBRARIES}
)

add_executable(global_map_node
  src/global_map.cpp
)

target_link_libraries( 
  global_map_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)


# 确保依赖的消息/服务头在本包编译前已生成，避免并行编译竞态
add_dependencies(simulator ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(global_map_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
