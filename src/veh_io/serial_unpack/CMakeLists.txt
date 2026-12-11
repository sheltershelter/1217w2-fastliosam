cmake_minimum_required(VERSION 3.8)
project(serial_unpack)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(Threads REQUIRED)

include_directories(include)

add_executable(serial_unpack
  node/serial_unpack.cpp
  src/inclinometer_serial_manager.cpp
)
ament_target_dependencies(serial_unpack
  rclcpp
  sensor_msgs
  tf2
)
target_link_libraries(serial_unpack Threads::Threads)

install(TARGETS
  serial_unpack
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
