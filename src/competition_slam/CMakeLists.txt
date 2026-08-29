cmake_minimum_required(VERSION 3.0.2)
project(competition_slam)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  costmap_2d
  filters
  livox_ros_driver
  nav_msgs
  roscpp
  rosgraph_msgs
  rospy
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  pluginlib
  robot_body_filter
  unitree_guide
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    geometry_msgs
    costmap_2d
    filters
    livox_ros_driver
    nav_msgs
    roscpp
    rosgraph_msgs
    rospy
    sensor_msgs
    std_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
    pluginlib
    robot_body_filter
    unitree_guide
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(competition_slam_bridge
  src/livox_message_bridge.cpp
)
target_link_libraries(competition_slam_bridge ${catkin_LIBRARIES})
add_dependencies(competition_slam_bridge ${catkin_EXPORTED_TARGETS})

add_executable(livox_message_bridge_node
  src/livox_message_bridge_node.cpp
)
target_link_libraries(livox_message_bridge_node
  competition_slam_bridge
  ${catkin_LIBRARIES}
)
add_dependencies(livox_message_bridge_node ${catkin_EXPORTED_TARGETS})

add_library(competition_slam_odometry_adapter
  src/odometry_frame_adapter.cpp
)
target_link_libraries(competition_slam_odometry_adapter ${catkin_LIBRARIES})
add_dependencies(competition_slam_odometry_adapter ${catkin_EXPORTED_TARGETS})

add_library(competition_slam_truth_pose_mapping
  src/gazebo_truth_pose_mapping.cpp
)
target_link_libraries(competition_slam_truth_pose_mapping ${catkin_LIBRARIES})
add_dependencies(competition_slam_truth_pose_mapping ${catkin_EXPORTED_TARGETS})

add_executable(gazebo_truth_pose_mapping_node
  src/gazebo_truth_pose_mapping_node.cpp
)
target_link_libraries(gazebo_truth_pose_mapping_node
  competition_slam_truth_pose_mapping
  ${catkin_LIBRARIES}
)
add_dependencies(gazebo_truth_pose_mapping_node ${catkin_EXPORTED_TARGETS})

add_executable(odometry_frame_adapter_node
  src/odometry_frame_adapter_node.cpp
)
target_link_libraries(odometry_frame_adapter_node
  competition_slam_odometry_adapter
  ${catkin_LIBRARIES}
)
add_dependencies(odometry_frame_adapter_node ${catkin_EXPORTED_TARGETS})

add_executable(odometry_path_node
  src/odometry_path_node.cpp
)
target_link_libraries(odometry_path_node ${catkin_LIBRARIES})
add_dependencies(odometry_path_node ${catkin_EXPORTED_TARGETS})

add_library(competition_slam_voxel_map
  src/imu_angular_speed_window.cpp
  src/mapping_keyframe_selector.cpp
  src/voxel_map_accumulator.cpp
)
target_link_libraries(competition_slam_voxel_map ${catkin_LIBRARIES})
add_dependencies(competition_slam_voxel_map ${catkin_EXPORTED_TARGETS})

add_executable(voxel_map_accumulator_node
  src/voxel_map_accumulator_node.cpp
)
target_link_libraries(voxel_map_accumulator_node
  competition_slam_voxel_map
  ${catkin_LIBRARIES}
)
add_dependencies(voxel_map_accumulator_node ${catkin_EXPORTED_TARGETS})

add_library(competition_slam_local_elevation
  src/local_elevation_grid.cpp
)
target_link_libraries(competition_slam_local_elevation ${catkin_LIBRARIES})
add_dependencies(competition_slam_local_elevation ${catkin_EXPORTED_TARGETS})

add_library(competition_slam_scan_occupancy
  src/scan_occupancy_grid.cpp
)
target_link_libraries(competition_slam_scan_occupancy ${catkin_LIBRARIES})
add_dependencies(competition_slam_scan_occupancy ${catkin_EXPORTED_TARGETS})

add_executable(floor_scan_frame_node
  src/floor_scan_frame_node.cpp
)
target_link_libraries(floor_scan_frame_node ${catkin_LIBRARIES})
add_dependencies(floor_scan_frame_node ${catkin_EXPORTED_TARGETS})

add_executable(robot_body_filter_node
  src/robot_body_filter_node.cpp
)
target_link_libraries(robot_body_filter_node ${catkin_LIBRARIES})
add_dependencies(robot_body_filter_node ${catkin_EXPORTED_TARGETS})

add_executable(scan_occupancy_map_node
  src/scan_occupancy_map_node.cpp
)
target_link_libraries(scan_occupancy_map_node
  competition_slam_scan_occupancy
  ${catkin_LIBRARIES}
)
add_dependencies(scan_occupancy_map_node ${catkin_EXPORTED_TARGETS})

add_executable(elevation_edge_detector_node
  src/elevation_edge_detector_node.cpp
)
target_link_libraries(elevation_edge_detector_node ${catkin_LIBRARIES})
add_dependencies(elevation_edge_detector_node ${catkin_EXPORTED_TARGETS})

add_library(competition_slam_elevation_edge_layer
  src/elevation_edge_layer.cpp
)
target_link_libraries(competition_slam_elevation_edge_layer
  ${catkin_LIBRARIES}
)
add_dependencies(competition_slam_elevation_edge_layer
  ${catkin_EXPORTED_TARGETS}
)
install(FILES elevation_edge_layer_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

add_executable(costmap_input_filter_node
  src/costmap_input_filter_node.cpp
)
target_link_libraries(costmap_input_filter_node ${catkin_LIBRARIES})
add_dependencies(costmap_input_filter_node ${catkin_EXPORTED_TARGETS})

add_executable(local_elevation_map_node
  src/local_elevation_map_node.cpp
)
target_link_libraries(local_elevation_map_node
  competition_slam_local_elevation
  ${catkin_LIBRARIES}
)
add_dependencies(local_elevation_map_node ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/controller_autopilot_test.py)
  catkin_add_nosetests(test/fast_lio_config_test.py)
  catkin_add_nosetests(test/mapping_launch_test.py)
  catkin_add_nosetests(test/auto_slam_integration_test.py)
  catkin_add_nosetests(test/global_costmap_config_test.py)
  catkin_add_nosetests(test/open_main_entrance_test.py)
  catkin_add_nosetests(test/rviz_config_test.py)
  catkin_add_nosetests(test/rviz_launcher_test.py)
  catkin_add_nosetests(test/stable_stand_gate_test.py)

  catkin_add_gtest(scan_occupancy_grid_test
    test/scan_occupancy_grid_test.cpp
  )
  if(TARGET scan_occupancy_grid_test)
    target_link_libraries(scan_occupancy_grid_test
      competition_slam_scan_occupancy
      ${catkin_LIBRARIES}
    )
    add_dependencies(scan_occupancy_grid_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(livox_message_bridge_test
    test/livox_message_bridge_test.cpp
  )
  if(TARGET livox_message_bridge_test)
    target_link_libraries(livox_message_bridge_test
      competition_slam_bridge
      ${catkin_LIBRARIES}
    )
    add_dependencies(livox_message_bridge_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(odometry_frame_adapter_test
    test/odometry_frame_adapter_test.cpp
  )
  if(TARGET odometry_frame_adapter_test)
    target_link_libraries(odometry_frame_adapter_test
      competition_slam_odometry_adapter
      ${catkin_LIBRARIES}
    )
    add_dependencies(odometry_frame_adapter_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(gazebo_truth_pose_mapping_test
    test/gazebo_truth_pose_mapping_test.cpp
  )
  if(TARGET gazebo_truth_pose_mapping_test)
    target_link_libraries(gazebo_truth_pose_mapping_test
      competition_slam_truth_pose_mapping
      ${catkin_LIBRARIES}
    )
    add_dependencies(gazebo_truth_pose_mapping_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(voxel_map_accumulator_test
    test/voxel_map_accumulator_test.cpp
  )
  if(TARGET voxel_map_accumulator_test)
    target_link_libraries(voxel_map_accumulator_test
      competition_slam_voxel_map
      ${catkin_LIBRARIES}
    )
    add_dependencies(voxel_map_accumulator_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(mapping_keyframe_selector_test
    test/mapping_keyframe_selector_test.cpp
  )
  if(TARGET mapping_keyframe_selector_test)
    target_link_libraries(mapping_keyframe_selector_test
      competition_slam_voxel_map
      ${catkin_LIBRARIES}
    )
    add_dependencies(mapping_keyframe_selector_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(imu_angular_speed_window_test
    test/imu_angular_speed_window_test.cpp
  )
  if(TARGET imu_angular_speed_window_test)
    target_link_libraries(imu_angular_speed_window_test
      competition_slam_voxel_map
      ${catkin_LIBRARIES}
    )
    add_dependencies(imu_angular_speed_window_test ${catkin_EXPORTED_TARGETS})
  endif()

  catkin_add_gtest(local_elevation_grid_test
    test/local_elevation_grid_test.cpp
  )
  if(TARGET local_elevation_grid_test)
    target_link_libraries(local_elevation_grid_test
      competition_slam_local_elevation
      ${catkin_LIBRARIES}
    )
    add_dependencies(local_elevation_grid_test ${catkin_EXPORTED_TARGETS})
  endif()

endif()

install(TARGETS
  competition_slam_bridge
  competition_slam_odometry_adapter
  competition_slam_truth_pose_mapping
  gazebo_truth_pose_mapping_node
  competition_slam_voxel_map
  competition_slam_local_elevation
  competition_slam_scan_occupancy
  livox_message_bridge_node
  odometry_frame_adapter_node
  odometry_path_node
  voxel_map_accumulator_node
  local_elevation_map_node
  floor_scan_frame_node
  scan_occupancy_map_node
  costmap_input_filter_node
  elevation_edge_detector_node
  competition_slam_elevation_edge_layer
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(PROGRAMS
  scripts/check_dependencies.sh
  scripts/open_main_entrance.sh
  scripts/start_rviz.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/controller_autopilot.py
  scripts/start_mapping_when_stable.py
  scripts/costmap_display_z_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
