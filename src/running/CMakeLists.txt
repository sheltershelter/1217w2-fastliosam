cmake_minimum_required(VERSION 3.8)
project(running)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/gnss_map_keypoint_recorder.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
