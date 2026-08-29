cmake_minimum_required(VERSION 3.0.2)
project(competition_floor_state_machine)

find_package(catkin REQUIRED COMPONENTS
  building_generator_interfaces
  rospy
  std_msgs
)

catkin_package(CATKIN_DEPENDS building_generator_interfaces rospy std_msgs)

catkin_install_python(PROGRAMS
  scripts/floor_state_machine.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
