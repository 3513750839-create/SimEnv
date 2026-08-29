cmake_minimum_required(VERSION 3.0.2)
project(competition_topology)

add_compile_options(-std=c++17 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  roscpp
  std_msgs
  visualization_msgs
)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_message_files(
  FILES
  RegionEdge.msg
  RegionGraph.msg
  RegionLabelMap.msg
  RegionNode.msg
  TopologyPortal.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  nav_msgs
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES competition_topology_map
  CATKIN_DEPENDS geometry_msgs message_runtime nav_msgs roscpp std_msgs visualization_msgs
  DEPENDS OpenCV
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(competition_topology_map src/topology_map.cpp)
add_dependencies(competition_topology_map ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(competition_topology_map ${OpenCV_LIBRARIES})

add_executable(topology_map_node src/topology_map_node.cpp)
add_dependencies(topology_map_node ${${PROJECT_NAME}_EXPORTED_TARGETS}
                 ${catkin_EXPORTED_TARGETS})
target_link_libraries(topology_map_node
  competition_topology_map
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(topology_map_test test/topology_map_test.cpp)
  if(TARGET topology_map_test)
    target_link_libraries(topology_map_test
      competition_topology_map
      ${OpenCV_LIBRARIES}
    )
  endif()
endif()

install(TARGETS competition_topology_map topology_map_node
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
