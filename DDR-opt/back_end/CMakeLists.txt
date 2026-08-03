cmake_minimum_required(VERSION 3.5)
project(back_end)

set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(catkin REQUIRED COMPONENTS
  front_end
  geometry_msgs
  plan_env_compare
  roscpp
  sensor_msgs
  std_msgs
  visualization_msgs
)

find_package(cmake_modules REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES back_end
 CATKIN_DEPENDS front_end geometry_msgs plan_env_compare roscpp sensor_msgs std_msgs visualization_msgs
#  DEPENDS system_lib
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  include
)


add_library( back_end 
  src/optimizer.cpp 
  src/star_convex_handle.cpp
)

# add_executable(global_planning src/global_planning.cpp)

# target_link_libraries(global_planning
#   ${OMPL_LIBRARIES}
#   ${catkin_LIBRARIES}
# )

# 确保依赖的消息头（carstatemsgs 等）在本包编译前已生成，避免并行编译竞态
add_dependencies(back_end ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
