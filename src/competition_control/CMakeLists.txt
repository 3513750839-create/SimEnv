cmake_minimum_required(VERSION 3.0.2)
project(competition_control)

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion)

find_package(catkin REQUIRED COMPONENTS
  competition_slam
  geometry_msgs
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  unitree_legged_msgs
  visualization_msgs
)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES competition_control_math competition_control_terrain
  CATKIN_DEPENDS competition_slam geometry_msgs nav_msgs roscpp sensor_msgs
                 std_msgs tf2 tf2_geometry_msgs tf2_ros unitree_legged_msgs
                 visualization_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

add_library(competition_control_math
  src/a1_kinematics.cpp
  src/centroidal_mpc.cpp
  src/grf_qp.cpp
)
target_link_libraries(competition_control_math ${catkin_LIBRARIES})

add_library(competition_control_terrain src/terrain_model.cpp)
target_link_libraries(competition_control_terrain ${catkin_LIBRARIES})

add_executable(terrain_qp_controller_node src/terrain_qp_controller_node.cpp)
target_link_libraries(terrain_qp_controller_node
  competition_control_math competition_control_terrain ${catkin_LIBRARIES})
add_dependencies(terrain_qp_controller_node ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(control_math_test test/control_math_test.cpp)
  if(TARGET control_math_test)
    target_link_libraries(control_math_test competition_control_math)
  endif()
  catkin_add_gtest(terrain_model_test test/terrain_model_test.cpp)
  if(TARGET terrain_model_test)
    target_link_libraries(terrain_model_test competition_control_terrain)
  endif()
endif()

install(TARGETS competition_control_math competition_control_terrain
                  terrain_qp_controller_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

catkin_install_python(PROGRAMS
  scripts/joy_to_cmd_vel.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
