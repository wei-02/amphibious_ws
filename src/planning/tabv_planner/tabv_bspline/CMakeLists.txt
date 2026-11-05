cmake_minimum_required(VERSION 2.8.3)
project(tabv_bspline)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  cv_bridge
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES tabv_bspline
 CATKIN_DEPENDS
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

add_library( tabv_bspline 
    src/non_uniform_bspline.cpp 
    )
target_link_libraries( tabv_bspline
    ${catkin_LIBRARIES} 
    )  

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(tabv_exact_start_test tests/test_exact_start.cpp)
  if(TARGET tabv_exact_start_test)
    target_link_libraries(tabv_exact_start_test tabv_bspline ${catkin_LIBRARIES})
  endif()
endif()
