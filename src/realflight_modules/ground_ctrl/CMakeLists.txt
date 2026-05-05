cmake_minimum_required(VERSION 2.8.3)
project(ground_ctrl)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++11")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  mavros_msgs
  std_msgs
)

find_package(Boost REQUIRED COMPONENTS system)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

add_executable(ground_ctrl_node
  src/ground_ctrl_node.cpp
  src/rc_monitor.cpp
)
target_link_libraries(ground_ctrl_node
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
)

add_executable(twist_stamped_to_twist_node src/twist_stamped_to_twist_node.cpp)
target_link_libraries(twist_stamped_to_twist_node
  ${catkin_LIBRARIES}
)
