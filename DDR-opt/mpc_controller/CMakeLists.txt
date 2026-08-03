cmake_minimum_required(VERSION 3.5)
project(mpc_controller)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++17 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(catkin REQUIRED COMPONENTS
  carstatemsgs
  nav_msgs
  roscpp
  std_msgs
  visualization_msgs
  back_end
)

find_package(OsqpEigen REQUIRED)
find_package(cmake_modules REQUIRED)
find_package(PCL REQUIRED)

include_directories(/usr/local/include/osqp)

# add_message_files(FILES
#   Polynome.msg
# )

# generate_messages(DEPENDENCIES
# 	std_msgs
#   geometry_msgs
# )

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES mpc_controller
 CATKIN_DEPENDS carstatemsgs message_generation nav_msgs roscpp std_msgs visualization_msgs back_end 
 DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS} 
  ${PCL_INCLUDE_DIRS}
)


add_executable(mpc
  src/mpc_node.cpp
  src/mpc.cpp
)

add_library(mpc_controller 
  src/mpc_node.cpp
  src/mpc.cpp 
)

target_link_libraries(mpc
  OsqpEigen::OsqpEigen
  ${catkin_LIBRARIES}
  libosqp.so
  libOsqpEigen.so
  # libqdldl.so
)

target_link_libraries(mpc_controller
  OsqpEigen::OsqpEigen
  ${catkin_LIBRARIES}
  libosqp.so
  libOsqpEigen.so
)

# 确保依赖的消息头（carstatemsgs 等）在本包编译前已生成，避免并行编译竞态
add_dependencies(mpc ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(mpc_controller ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
