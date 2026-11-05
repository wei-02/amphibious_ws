cmake_minimum_required(VERSION 3.0.2)
project(amphibious_description)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  nav_msgs
  roscpp
  std_msgs
)
find_package(gazebo REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES amphibious_ground_drive
  CATKIN_DEPENDS geometry_msgs mavros_msgs nav_msgs roscpp std_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(amphibious_ground_drive SHARED src/ground_drive.cpp)
target_compile_features(amphibious_ground_drive PRIVATE cxx_std_14)
target_link_libraries(amphibious_ground_drive ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  add_executable(parking_policy_test tests/parking_policy_test.cpp)
  target_compile_features(parking_policy_test PRIVATE cxx_std_14)
  add_test(NAME amphibious_parking_policy COMMAND parking_policy_test)
endif()

install(TARGETS amphibious_ground_drive
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
catkin_install_python(PROGRAMS
  scripts/px4_sitl.py
  scripts/render_model.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY
  config
  launch
  meshes
  models
  rviz
  urdf
  worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
