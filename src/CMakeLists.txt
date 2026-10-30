cmake_minimum_required(VERSION 2.8.3)

project(amphibious_description)

find_package(catkin REQUIRED)

catkin_package()

install(PROGRAMS scripts/build_xtdrone_sdf.py scripts/install_xtdrone_model.py scripts/check_xtdrone_model.py
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)

find_package(roslaunch)

foreach(dir config launch meshes urdf xtdrone)
	install(DIRECTORY ${dir}/
		DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
endforeach(dir)
