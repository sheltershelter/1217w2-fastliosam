cmake_minimum_required(VERSION 3.8)
project(tracking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(Eigen3 REQUIRED)
include_directories(${common_INCLUDE_DIRS})
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

add_executable(main_path_follow
  src/main_path_follow.cpp
  src/core_path_follow.cpp
  src/pub_path_follow.cpp
  src/sub_path_follow.cpp
)

target_link_libraries(main_path_follow Eigen3::Eigen)

ament_target_dependencies(main_path_follow
  common
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS main_path_follow
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_skid_steer_shaper test/skid_steer_shaper.cpp)
  add_test(NAME skid_steer_shaper COMMAND test_skid_steer_shaper)
endif()

ament_package()
