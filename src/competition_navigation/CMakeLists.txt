cmake_minimum_required(VERSION 3.0.2)
project(competition_navigation)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  costmap_2d
  geometry_msgs
  message_filters
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS
    costmap_2d
    geometry_msgs
    message_filters
    nav_msgs
    roscpp
    rospy
    sensor_msgs
    std_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
    visualization_msgs
)

catkin_install_python(PROGRAMS
  scripts/scan_speed_probe.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(cost_aware_astar_node
  src/cost_aware_astar_node.cpp
)
target_link_libraries(cost_aware_astar_node ${catkin_LIBRARIES})
add_dependencies(cost_aware_astar_node ${catkin_EXPORTED_TARGETS})

add_executable(costmap_path_smoother_node
  src/costmap_path_smoother_node.cpp
)
target_link_libraries(costmap_path_smoother_node ${catkin_LIBRARIES})
add_dependencies(costmap_path_smoother_node ${catkin_EXPORTED_TARGETS})

add_executable(global_path_manager_node
  src/global_path_manager_node.cpp
)
target_link_libraries(global_path_manager_node ${catkin_LIBRARIES})
add_dependencies(global_path_manager_node ${catkin_EXPORTED_TARGETS})

add_executable(map_to_odom_adapter_node
  src/map_to_odom_adapter_node.cpp
)
target_link_libraries(map_to_odom_adapter_node ${catkin_LIBRARIES})
add_dependencies(map_to_odom_adapter_node ${catkin_EXPORTED_TARGETS})

add_executable(scan_sensor_adapter_node
  src/scan_sensor_adapter_node.cpp
)
target_link_libraries(scan_sensor_adapter_node ${catkin_LIBRARIES})
add_dependencies(scan_sensor_adapter_node ${catkin_EXPORTED_TARGETS})

add_executable(scan_cmd_vel_relay_node
  src/scan_cmd_vel_relay_node.cpp
)
target_link_libraries(scan_cmd_vel_relay_node ${catkin_LIBRARIES})
add_dependencies(scan_cmd_vel_relay_node ${catkin_EXPORTED_TARGETS})

add_executable(navigation_recovery_node
  src/navigation_recovery_node.cpp
)
target_link_libraries(navigation_recovery_node ${catkin_LIBRARIES})
add_dependencies(navigation_recovery_node ${catkin_EXPORTED_TARGETS})

install(TARGETS cost_aware_astar_node costmap_path_smoother_node
  global_path_manager_node map_to_odom_adapter_node
  scan_sensor_adapter_node scan_cmd_vel_relay_node
  navigation_recovery_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
