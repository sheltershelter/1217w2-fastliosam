cmake_minimum_required(VERSION 3.8)
project(ndt_localizer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration search)
find_package(yaml-cpp REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(map_loader
  src/map_loader.cpp)

ament_target_dependencies(map_loader
  ament_index_cpp
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions)

target_link_libraries(map_loader
  ${PCL_LIBRARIES}
  yaml-cpp)

add_executable(ndt_localizer_core
  src/ndt_localizer_core.cpp)

# PCL NDT performs most of its registration work in templates instantiated in
# this translation unit. The default empty CMake build type otherwise compiles
# the hot path without optimization and can make each alignment take seconds.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ndt_localizer_core PRIVATE -O3)
endif()

ament_target_dependencies(ndt_localizer_core
  ament_index_cpp
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  pcl_conversions)

target_link_libraries(ndt_localizer_core
  ${PCL_LIBRARIES}
  yaml-cpp)

install(TARGETS
  map_loader
  ndt_localizer_core
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  include
  config
  launch
  map
  DESTINATION share/${PROJECT_NAME})

ament_package()
