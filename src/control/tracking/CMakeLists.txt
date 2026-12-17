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

add_library(path_follow_core STATIC
  src/core_path_follow.cpp
  src/pub_path_follow.cpp
  src/sub_path_follow.cpp
)

target_link_libraries(path_follow_core Eigen3::Eigen)

ament_target_dependencies(path_follow_core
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

add_executable(main_path_follow src/main_path_follow.cpp)
target_link_libraries(main_path_follow path_follow_core)

install(TARGETS main_path_follow
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_curve_control test/curve_control.cpp)
  target_link_libraries(test_curve_control path_follow_core)
  set(trial_config "${CMAKE_CURRENT_SOURCE_DIR}/../../common/config")
  add_test(NAME curve_control COMMAND test_curve_control --ros-args
    --params-file "${trial_config}/scout_mini_continuous_trial.yaml"
    --params-file "${trial_config}/scout_mini_curvature_trial.yaml"
    -r /cmd_vel:=/offline_curve/cmd -r /brake:=/offline_curve/brake
    -r /local_planning/curve_profiled_path:=/offline_curve/profile --log-level error)
  set_tests_properties(curve_control PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=197;ROS_LOCALHOST_ONLY=1")
  add_executable(test_skid_steer_shaper test/skid_steer_shaper.cpp)
  add_test(NAME skid_steer_shaper COMMAND test_skid_steer_shaper)
endif()

ament_package()
