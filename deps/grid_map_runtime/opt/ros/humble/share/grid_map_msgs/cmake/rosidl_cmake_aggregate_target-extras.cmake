# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target grid_map_msgs::grid_map_msgs
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${grid_map_msgs_TARGETS}.
if(grid_map_msgs_TARGETS AND NOT TARGET grid_map_msgs::grid_map_msgs)
  add_library(grid_map_msgs::grid_map_msgs INTERFACE IMPORTED)
  set_target_properties(grid_map_msgs::grid_map_msgs PROPERTIES
    INTERFACE_LINK_LIBRARIES "${grid_map_msgs_TARGETS}")
endif()
