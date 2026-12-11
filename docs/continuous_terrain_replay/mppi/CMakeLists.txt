cmake_minimum_required(VERSION 3.16)
project(terrain_mppi_replay)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_path(XTENSOR_INCLUDE_DIR xtensor/xtensor.hpp REQUIRED)
find_path(XTL_INCLUDE_DIR xtl/xsequence.hpp REQUIRED)

add_library(terrain_mppi_plugins SHARED terrain_plugins.cpp)
target_include_directories(terrain_mppi_plugins PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../src/common/include"
  ${XTENSOR_INCLUDE_DIR} ${XTL_INCLUDE_DIR})
ament_target_dependencies(terrain_mppi_plugins rclcpp nav2_costmap_2d nav2_mppi_controller nav_msgs pluginlib)
target_link_libraries(terrain_mppi_plugins ${OpenCV_LIBS})
target_include_directories(terrain_mppi_plugins PRIVATE ${OpenCV_INCLUDE_DIRS})
pluginlib_export_plugin_description_file(nav2_costmap_2d terrain_layer.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller terrain_critic.xml)

add_executable(mppi_step mppi_step.cpp)
target_include_directories(mppi_step PRIVATE ${XTENSOR_INCLUDE_DIR} ${XTL_INCLUDE_DIR})
ament_target_dependencies(mppi_step rclcpp rclcpp_lifecycle nav2_costmap_2d nav2_mppi_controller
  nav_msgs geometry_msgs tf2_ros)

install(TARGETS terrain_mppi_plugins LIBRARY DESTINATION lib)
install(TARGETS mppi_step DESTINATION lib/${PROJECT_NAME})
install(FILES mppi.yaml DESTINATION share/${PROJECT_NAME})
ament_package()
