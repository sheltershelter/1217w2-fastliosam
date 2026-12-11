cmake_minimum_required(VERSION 3.8)
project(lidar_preprocess)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../compat)
add_definitions(${PCL_DEFINITIONS})

set(ROS2_DEPS
  rclcpp message_filters sensor_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs tf2_eigen pcl_conversions)

add_executable(lidar_preprocess
  node/preprocess_node.cpp
  src/preprocess_core.cpp
  src/scan_ground_filter.cpp
  src/read_yaml.cpp)
ament_target_dependencies(lidar_preprocess ${ROS2_DEPS})
target_link_libraries(lidar_preprocess ${PCL_LIBRARIES} yaml-cpp Threads::Threads)

add_executable(dynamic_filter
  node/dynamic_filter_node.cpp
  src/dynamic_filter_core.cpp)
ament_target_dependencies(dynamic_filter ${ROS2_DEPS})
target_link_libraries(dynamic_filter ${PCL_LIBRARIES})

install(TARGETS lidar_preprocess dynamic_filter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include config rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE.scan_ground_filter DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_ground_dynamic_filter
    test/ground_dynamic_filter.cpp
    src/scan_ground_filter.cpp)
  ament_target_dependencies(test_ground_dynamic_filter ${ROS2_DEPS})
  target_link_libraries(test_ground_dynamic_filter ${PCL_LIBRARIES})
  add_test(NAME ground_dynamic_filter COMMAND test_ground_dynamic_filter)
endif()

ament_package()
