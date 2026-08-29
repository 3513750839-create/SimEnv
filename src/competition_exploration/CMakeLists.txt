cmake_minimum_required(VERSION 3.0.2)
project(competition_exploration)

add_compile_options(-std=c++17 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  competition_topology
  geometry_msgs
  message_generation
  move_base_msgs
  nav_msgs
  roscpp
  std_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_message_files(
  FILES
  ExplorationRegionState.msg
  GoalProposal.msg
  RegionExplorationStats.msg
  ViewpointCandidate.msg
  ViewpointCandidateArray.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS actionlib competition_topology geometry_msgs message_runtime move_base_msgs nav_msgs roscpp std_msgs std_srvs
                 tf2 tf2_geometry_msgs tf2_ros visualization_msgs
  DEPENDS OpenCV
)

include_directories(${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

add_executable(frontier_explorer_node src/frontier_explorer_node.cpp)
add_dependencies(frontier_explorer_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(frontier_explorer_node ${catkin_LIBRARIES})

add_executable(exploration_region_fsm_node
  src/exploration_region_fsm_node.cpp)
add_dependencies(exploration_region_fsm_node
                 ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(exploration_region_fsm_node ${catkin_LIBRARIES})

add_executable(common_segmented_boundary_node
  src/common_segmented_boundary_node.cpp)
add_dependencies(common_segmented_boundary_node
                 ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(common_segmented_boundary_node
                      ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

add_executable(path_utility_evaluator_node
  src/path_utility_evaluator_node.cpp)
add_dependencies(path_utility_evaluator_node
                 ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(path_utility_evaluator_node ${catkin_LIBRARIES})

add_executable(exploration_goal_dispatcher_node
  src/exploration_goal_dispatcher_node.cpp)
add_dependencies(exploration_goal_dispatcher_node
                 ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(exploration_goal_dispatcher_node ${catkin_LIBRARIES})

add_executable(explore_lite_move_base_adapter_node
  src/explore_lite_move_base_adapter_node.cpp)
add_dependencies(explore_lite_move_base_adapter_node
                 ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(explore_lite_move_base_adapter_node ${catkin_LIBRARIES})

add_executable(explore_lite_map_filter_node
  src/explore_lite_map_filter_node.cpp)
add_dependencies(explore_lite_map_filter_node
                 ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(explore_lite_map_filter_node ${catkin_LIBRARIES})

install(TARGETS frontier_explorer_node exploration_region_fsm_node
                common_segmented_boundary_node
                path_utility_evaluator_node
                exploration_goal_dispatcher_node
                explore_lite_move_base_adapter_node
                explore_lite_map_filter_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
