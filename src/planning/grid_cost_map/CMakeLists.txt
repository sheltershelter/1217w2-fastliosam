cmake_minimum_required(VERSION 3.8)
project(grid_cost_map)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
set(LEGACY_GRID_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/grid_map_runtime/opt/ros/humble")
list(APPEND CMAKE_PREFIX_PATH "${LEGACY_GRID_PREFIX}")
find_package(grid_map_ros REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(filters REQUIRED)
find_package(pluginlib REQUIRED)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env/legacy_grid_map.dsv.in")
include_directories(${common_INCLUDE_DIRS})
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(legacy_median_fill SHARED src/median_fill_filter.cpp src/terrain_filters.cpp)
ament_target_dependencies(legacy_median_fill grid_map_core filters pluginlib)
pluginlib_export_plugin_description_file(filters legacy_plugins.xml)
install(TARGETS legacy_median_fill DESTINATION lib)

add_executable(build_cost_map
  node/build_cost_map_node.cpp
  src/build_cost_map_core.cpp
  src/temporal_ground_prior.cpp
  src/obstacle_memory.cpp
  src/rear_history_review.cpp
  src/global_obstacle_candidates.cpp)

ament_target_dependencies(build_cost_map
  common
  grid_map_ros grid_map_core grid_map_msgs filters
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions)

target_link_libraries(build_cost_map
  legacy_median_fill
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES})

set_target_properties(build_cost_map PROPERTIES
  INSTALL_RPATH "$ORIGIN/..;${LEGACY_GRID_PREFIX}/lib")

install(TARGETS build_cost_map
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_rear_history test/rear_history.cpp src/rear_history_review.cpp src/obstacle_memory.cpp)
  ament_target_dependencies(test_rear_history tf2)
  add_test(NAME rear_history COMMAND test_rear_history)
  add_executable(test_startup_history test/startup_history.cpp)
  add_test(NAME startup_history COMMAND test_startup_history)
  add_executable(test_obstacle_memory test/obstacle_memory.cpp src/obstacle_memory.cpp)
  add_test(NAME obstacle_memory COMMAND test_obstacle_memory)
  add_executable(test_temporal_obstacle_review test/temporal_obstacle_review.cpp)
  add_test(NAME temporal_obstacle_review COMMAND test_temporal_obstacle_review)
  add_executable(test_front_obstacle_layer test/front_obstacle_layer.cpp)
  add_test(NAME front_obstacle_layer COMMAND test_front_obstacle_layer)
  add_executable(test_local_terrain_geometry test/local_terrain_geometry.cpp)
  ament_target_dependencies(test_local_terrain_geometry grid_map_core)
  add_test(NAME local_terrain_geometry COMMAND test_local_terrain_geometry)
endif()

ament_package()
