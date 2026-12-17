cmake_minimum_required(VERSION 3.8)
project(local_planning)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(global_planning REQUIRED)
include_directories(${common_INCLUDE_DIRS})
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${grid_map_ros_INCLUDE_DIRS} # Eigen grid_map plugin headers for all local targets.
)

add_library(frenet_lattice STATIC src/frenet_lattice.cpp)
target_link_libraries(frenet_lattice PUBLIC global_planning::global_planning_curves ${OpenCV_LIBRARIES})

set(LATTICE_SOURCES
  src/pub_lattice.cpp
  src/core_lattice.cpp
  src/fallback_lattice.cpp
  src/start_turn.cpp
  src/terrain_trajectory.cpp
  src/sub_lattice.cpp)
add_executable(local_planning src/main_lattice.cpp ${LATTICE_SOURCES})

set(LATTICE_DEPENDENCIES
  common
  rclcpp
  nav_msgs
  sensor_msgs
  std_msgs
  geometry_msgs
  grid_map_ros
  tf2
  tf2_ros
  tf2_geometry_msgs)

set(LATTICE_LIBRARIES frenet_lattice global_planning::global_planning_dubins ${OpenCV_LIBRARIES})
ament_target_dependencies(local_planning ${LATTICE_DEPENDENCIES})
target_link_libraries(local_planning ${LATTICE_LIBRARIES})

install(TARGETS local_planning
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_terrain_speed test/terrain_speed.cpp)
  add_test(NAME terrain_speed COMMAND test_terrain_speed)
  add_executable(curve_replay EXCLUDE_FROM_ALL test/curve_replay.cpp ${LATTICE_SOURCES})
  ament_target_dependencies(curve_replay ${LATTICE_DEPENDENCIES})
  target_link_libraries(curve_replay ${LATTICE_LIBRARIES})
  add_executable(test_frenet_lattice test/frenet_lattice.cpp)
  target_link_libraries(test_frenet_lattice frenet_lattice)
  add_test(NAME frenet_lattice COMMAND test_frenet_lattice)
  add_executable(test_terrain_slope test/terrain_slope.cpp)
  add_test(NAME terrain_slope COMMAND test_terrain_slope)
  add_executable(test_scout_hardware test/scout_hardware.cpp)
  add_test(NAME scout_hardware COMMAND test_scout_hardware)
endif()

ament_package()
