cmake_minimum_required(VERSION 3.8)
project(common)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(can_unpack REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MapCalibration.srv"
  "msg/NavigationFallback.msg"
  "msg/GlobalTerrainCost.msg"
  "msg/SpeedLimitedPath.msg"
  "msg/SpeedProfiledPath.msg"
  "msg/CurveProfiledPath.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs
)

rosidl_get_typesupport_target(common_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(imu_calibration src/imu_calibration.cpp)
ament_target_dependencies(imu_calibration
  ament_index_cpp
  can_unpack
  rclcpp
  sensor_msgs
)
target_link_libraries(imu_calibration yaml-cpp)

add_executable(map_calibration src/map_calibration.cpp)
target_include_directories(map_calibration PRIVATE
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
)
ament_target_dependencies(map_calibration
  ament_index_cpp
  can_unpack
  geometry_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  pcl_conversions
)
target_link_libraries(map_calibration ${PCL_LIBRARIES} yaml-cpp ${common_typesupport_target})
add_dependencies(map_calibration ${PROJECT_NAME}__rosidl_generator_cpp)

add_executable(generate_csv_for_plot src/generate_csv_for_plot.cpp)
ament_target_dependencies(generate_csv_for_plot
  ament_index_cpp
  geometry_msgs
  nav_msgs
  rclcpp
)

install(TARGETS
  imu_calibration
  map_calibration
  generate_csv_for_plot
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch map rviz urdf scripts config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_export_dependencies(rclcpp std_msgs)
ament_package()
