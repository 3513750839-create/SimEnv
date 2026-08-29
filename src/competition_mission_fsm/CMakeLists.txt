cmake_minimum_required(VERSION 3.0.2)
project(competition_mission_fsm)

find_package(catkin REQUIRED COMPONENTS
  building_generator_interfaces
  geometry_msgs
  nav_msgs
  rospy
  std_msgs
  std_srvs
)

catkin_package(
  CATKIN_DEPENDS
    building_generator_interfaces
    geometry_msgs
    nav_msgs
    rospy
    std_msgs
    std_srvs
)

catkin_install_python(PROGRAMS
  scripts/top_level_navigation_fsm.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
