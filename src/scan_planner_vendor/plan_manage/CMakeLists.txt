cmake_minimum_required(VERSION 2.8.3)
project(scan_planner)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf
  plan_env
  path_searching
  bspline_opt
  traj_utils
  message_generation
  cv_bridge
  visualization_msgs
)

# Generate messages in the 'msg' folder
add_message_files(
  FILES
  Bspline.msg
  DataDisp.msg
  )
  
# Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
 INCLUDE_DIRS include
 LIBRARIES scan_planner
 CATKIN_DEPENDS plan_env path_searching bspline_opt traj_utils message_runtime
#  DEPENDS system_lib
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)


add_executable(scan_planner_node
  src/scan_planner_node.cpp 
  src/scan_replan_fsm.cpp
  src/planner_manager.cpp
  )
target_link_libraries(scan_planner_node 
  ${catkin_LIBRARIES}
  )
add_dependencies(scan_planner_node ${${PROJECT_NAME}_EXPORTED_TARGETS})

add_executable(closed_loop_controller src/closed_loop_controller.cpp)
target_link_libraries(closed_loop_controller ${catkin_LIBRARIES})
add_dependencies(closed_loop_controller ${${PROJECT_NAME}_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(scan_speed_planning_utils_test
    test/speed_planning_utils_test.cpp)
  catkin_add_gtest(scan_planar_bspline_test
    test/planar_bspline_test.cpp)
  if(TARGET scan_planar_bspline_test)
    target_link_libraries(scan_planar_bspline_test traj_utils ${catkin_LIBRARIES})
  endif()
endif()

# A1 integration intentionally builds only the planner and its generic
# trajectory follower.  The upstream Go2 simulator, gait visualizer and
# open-loop odometry generator must never publish robot state in SimEnv.
