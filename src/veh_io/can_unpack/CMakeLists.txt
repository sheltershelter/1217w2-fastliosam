cmake_minimum_required(VERSION 3.8)
project(veh_io_can_unpack)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(can_unpack REQUIRED)
find_package(Threads REQUIRED)

include_directories(include)

set(PACKAGE_DEPENDENCIES
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  can_unpack
)

add_executable(can_unpack
  node/can_unpack.cpp
  src/socket_can.cpp
  src/can0_unpack.cpp
  src/can1_unpack.cpp
  src/imu_gnss_can_manager.cpp
  src/chassis_can_manager.cpp
)
ament_target_dependencies(can_unpack ${PACKAGE_DEPENDENCIES})
target_link_libraries(can_unpack Threads::Threads)

add_executable(imu_gnss_process
  src/imu_gnss_process.cpp
)
ament_target_dependencies(imu_gnss_process ${PACKAGE_DEPENDENCIES})
target_link_libraries(imu_gnss_process Threads::Threads)

install(TARGETS
  can_unpack
  imu_gnss_process
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
