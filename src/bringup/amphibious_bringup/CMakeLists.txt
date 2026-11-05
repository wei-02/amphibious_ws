cmake_minimum_required(VERSION 3.0.2)
project(amphibious_bringup)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/sensor_frames.py scripts/check_sensors.py scripts/planning_goal.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
