cmake_minimum_required(VERSION 2.8.3)
project(tabv_path_searching)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  tabv_plan_env
  cv_bridge
  tabv_traj_utils
)


catkin_package(
 INCLUDE_DIRS include
 LIBRARIES tabv_path_searching
 CATKIN_DEPENDS tabv_plan_env tabv_traj_utils 
#  DEPENDS system_lib
)

include_directories( 
    SYSTEM 
    include 
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
    ${PCL_INCLUDE_DIRS}
)

set(CMAKE_CXX_FLAGS "-std=c++14 ${CMAKE_CXX_FLAGS} -O3 -Wall")

add_library( tabv_path_searching 
    src/kinodynamic_astar.cpp 
    src/astar.cpp
    )

target_link_libraries( tabv_path_searching
    ${catkin_LIBRARIES} 
    )  
  
