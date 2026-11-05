cmake_minimum_required(VERSION 3.0.2)
project(amphibious_control)
find_package(catkin REQUIRED COMPONENTS geometry_msgs nav_msgs roscpp std_msgs tabv_plan_manage visualization_msgs)
catkin_python_setup()
catkin_package(INCLUDE_DIRS include LIBRARIES amphibious_hybrid_trajectory
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp std_msgs tabv_plan_manage visualization_msgs)
include_directories(include ${catkin_INCLUDE_DIRS})

add_library(amphibious_hybrid_trajectory src/hybrid_trajectory.cpp)
target_link_libraries(amphibious_hybrid_trajectory ${catkin_LIBRARIES})
add_dependencies(amphibious_hybrid_trajectory ${catkin_EXPORTED_TARGETS})

add_executable(tabv_hybrid_shadow_node src/tabv_hybrid_shadow_node.cpp)
target_link_libraries(tabv_hybrid_shadow_node amphibious_hybrid_trajectory ${catkin_LIBRARIES})
add_dependencies(tabv_hybrid_shadow_node ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_hybrid_trajectory test/test_hybrid_trajectory.cpp)
  if(TARGET test_hybrid_trajectory)
    target_link_libraries(test_hybrid_trajectory amphibious_hybrid_trajectory ${catkin_LIBRARIES})
  endif()
endif()

catkin_install_python(PROGRAMS scripts/multirotor_communication.py scripts/multirotor_keyboard_control.py scripts/ego_flight.py scripts/tabv_sim_localization.py
  scripts/ground_control.py scripts/mode_manager.py scripts/ground_keyboard.py
  scripts/ground_navigation.py scripts/segmented_mission.py scripts/tabv_ground.py scripts/tabv_fixed_mission.py scripts/tabv_sim_vision.py scripts/tabv_hybrid_executor.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(TARGETS amphibious_hybrid_trajectory tabv_hybrid_shadow_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
