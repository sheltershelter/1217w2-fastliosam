cmake_minimum_required(VERSION 3.8)
project(lego_loam)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(cloud_msgs REQUIRED)
find_package(GTSAM QUIET)
find_package(PCL REQUIRED QUIET)
find_package(OpenCV REQUIRED QUIET)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/../../compat
  ${cloud_msgs_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../cloud_msgs/include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIRS}
)

link_directories(
  ${OpenCV_LIBRARY_DIRS}
  ${PCL_LIBRARY_DIRS}
  ${GTSAM_LIBRARY_DIRS}
)

add_executable(imageProjection src/imageProjection.cpp)
ament_target_dependencies(imageProjection
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  cv_bridge
  image_transport
  pcl_conversions
  cloud_msgs
)
target_link_libraries(imageProjection ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

add_executable(featureAssociation src/featureAssociation.cpp)
ament_target_dependencies(featureAssociation
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  cv_bridge
  image_transport
  pcl_conversions
  cloud_msgs
)
target_link_libraries(featureAssociation ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

if(GTSAM_FOUND)
  add_executable(mapOptmization src/mapOptmization.cpp)
  ament_target_dependencies(mapOptmization
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    nav_msgs
    tf2
    tf2_ros
    tf2_eigen
    tf2_geometry_msgs
    cv_bridge
    image_transport
    pcl_conversions
    cloud_msgs
  )
  target_link_libraries(mapOptmization ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} gtsam)
  # Keep the installed node on the same GTSAM library used during compilation.
  set_property(TARGET mapOptmization APPEND PROPERTY
    INSTALL_RPATH "$<TARGET_FILE_DIR:gtsam>")
else()
  message(WARNING "GTSAM was not found; building a diagnostic mapOptmization node. Install libgtsam-dev or set GTSAM_DIR to enable graph optimization.")
  add_executable(mapOptmization src/mapOptmization_unavailable.cpp)
  ament_target_dependencies(mapOptmization rclcpp)
endif()

add_executable(transformFusion src/transformFusion.cpp)
ament_target_dependencies(transformFusion
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  cv_bridge
  image_transport
  pcl_conversions
  cloud_msgs
)
target_link_libraries(transformFusion ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

install(TARGETS
  imageProjection
  featureAssociation
  mapOptmization
  transformFusion
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
