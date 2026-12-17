cmake_minimum_required(VERSION 3.8)
project(global_planning)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
include_directories(${common_INCLUDE_DIRS})
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
# Prefer an installed solver; the pinned workspace prefix supports machines without root access.
list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/legacy_solver")
find_package(OsqpEigen 0.8 REQUIRED)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${grid_map_ros_INCLUDE_DIRS}
)

add_library(tools SHARED src/tools/math.cpp)
add_library(map SHARED src/map/distance_map.cpp)
add_library(global_planning_dubins_objects OBJECT src/curve/dubins.cpp)
set_target_properties(global_planning_dubins_objects PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(global_planning_dubins STATIC $<TARGET_OBJECTS:global_planning_dubins_objects>)
target_include_directories(global_planning_dubins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
add_library(global_planning_curves_objects OBJECT src/curve/cubic_spline.cpp)
set_target_properties(global_planning_curves_objects PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(global_planning_curves STATIC $<TARGET_OBJECTS:global_planning_curves_objects>)
target_include_directories(global_planning_curves PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
add_library(curve SHARED
  $<TARGET_OBJECTS:global_planning_dubins_objects>
  src/curve/bezier.cpp
  src/curve/bspline.cpp
  $<TARGET_OBJECTS:global_planning_curves_objects>
  src/curve/polynomial.cpp)
add_library(path SHARED
  src/path/utils.cpp
  src/path/reference_path.cpp
  src/path/simplification.cpp)
add_library(smoothers SHARED
  src/smoothers/discrete_point_smoother.cpp
  src/smoothers/piecewise_jerk_smoother.cpp)
add_library(planners SHARED
  src/planners/TSHAstar.cpp
  src/planners/astar.cpp
  src/planners/rrt.cpp
  src/planners/rrtstar.cpp
  src/planners/genetic_algorithm.cpp)

target_link_libraries(curve PUBLIC tools ${OpenCV_LIBRARIES})
target_link_libraries(path PUBLIC tools curve ${OpenCV_LIBRARIES})
target_link_libraries(smoothers PUBLIC tools curve path ${OpenCV_LIBRARIES} OsqpEigen::OsqpEigen)
target_link_libraries(map PUBLIC ${OpenCV_LIBRARIES})
target_link_libraries(planners PUBLIC map curve path smoothers ${OpenCV_LIBRARIES})

add_executable(global_planning
  node/global_planning_node.cpp
  src/global_planning.cpp
  src/live_obstacle_replan.cpp)

ament_target_dependencies(global_planning
  common
  rclcpp
  nav_msgs
  geometry_msgs
  grid_map_ros
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs)
target_link_libraries(global_planning planners ${OpenCV_LIBRARIES})

# The executable and its private libraries are installed together below.
set_target_properties(tools map curve path smoothers planners global_planning
  PROPERTIES INSTALL_RPATH "$ORIGIN;${CMAKE_CURRENT_SOURCE_DIR}/../../../deps/legacy_solver/lib")

install(TARGETS
  tools
  map
  curve
  path
  smoothers
  planners
  global_planning
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(TARGETS global_planning_dubins EXPORT export_global_planning_dubins
  ARCHIVE DESTINATION lib)

install(DIRECTORY
  launch
  map
  rviz
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
install(TARGETS global_planning_curves EXPORT export_global_planning_curves ARCHIVE DESTINATION lib)
ament_export_targets(export_global_planning_dubins export_global_planning_curves)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_corridors test/test_corridors.cpp)
  target_compile_definitions(test_corridors PRIVATE FIELD_MAP="${CMAKE_CURRENT_SOURCE_DIR}/test/field1608.yml.gz")
  target_link_libraries(test_corridors planners)
  ament_add_gtest(test_distance_map test/test_distance_map.cpp)
  ament_add_gtest(test_replan_hold_policy test/test_replan_hold_policy.cpp)
  target_link_libraries(test_distance_map map ${OpenCV_LIBRARIES})
endif()

ament_package()
