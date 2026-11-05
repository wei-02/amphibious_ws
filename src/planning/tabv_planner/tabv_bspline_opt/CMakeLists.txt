cmake_minimum_required(VERSION 2.8.3)
project(tabv_bspline_opt)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

find_package(NLopt REQUIRED)
set(NLopt_INCLUDE_DIRS ${NLOPT_INCLUDE_DIR})

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  cv_bridge
#   nlopt
  tabv_plan_env
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES tabv_bspline_opt
 CATKIN_DEPENDS tabv_plan_env
#  DEPENDS system_lib
)

include_directories( 
    SYSTEM 
    include 
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
    ${PCL_INCLUDE_DIRS}
    ${NLOPT_INCLUDE_DIR}
)


set(CMAKE_CXX_FLAGS "-std=c++14 ${CMAKE_CXX_FLAGS} -O3 -Wall")

add_library( tabv_bspline_opt 
    src/bspline_optimizer.cpp 
    )
target_link_libraries( tabv_bspline_opt
    ${catkin_LIBRARIES} 
    ${NLOPT_LIBRARIES}
    # /usr/local/lib/libnlopt.so
    )  

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(tabv_curvature_test tests/test_curvature_penalty.cpp)
endif()
