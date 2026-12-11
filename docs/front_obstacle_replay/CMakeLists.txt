cmake_minimum_required(VERSION 3.16)
project(front_obstacle_replay)
set(CMAKE_CXX_STANDARD 17)
set(SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../../src")
set(PLANNER "${SOURCE}/planning/local_planning")
set(TRACKER "${SOURCE}/control/tracking")

add_library(replay_detector SHARED detector.cpp)
target_include_directories(replay_detector PRIVATE "${SOURCE}/planning/grid_cost_map/include")

find_package(ament_cmake REQUIRED)
find_package(common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

set(TRACKER_SOURCES step_control.cpp "${TRACKER}/src/core_path_follow.cpp"
  "${TRACKER}/src/pub_path_follow.cpp" "${TRACKER}/src/sub_path_follow.cpp")
# Both packages define a global PathNode with a different layout. Keep their
# offline types distinct while building both sets of production sources.
set_source_files_properties(${TRACKER_SOURCES} PROPERTIES COMPILE_DEFINITIONS "PathNode=ReplayTrackingPathNode")

add_executable(replay_step step.cpp
  "${PLANNER}/src/pub_lattice.cpp" "${PLANNER}/src/core_lattice.cpp"
  "${PLANNER}/src/sub_lattice.cpp" "${PLANNER}/src/fallback_lattice.cpp"
  "${PLANNER}/src/start_turn.cpp" "${PLANNER}/src/terrain_trajectory.cpp"
  ${TRACKER_SOURCES} "${SOURCE}/planning/global_planning/src/curve/dubins.cpp")
target_include_directories(replay_step PRIVATE "${PLANNER}/include" "${TRACKER}/include"
  "${SOURCE}/common/include" "${SOURCE}/planning/global_planning/include" ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(replay_step common rclcpp nav_msgs sensor_msgs std_msgs geometry_msgs
  grid_map_ros tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(replay_step Eigen3::Eigen ${OpenCV_LIBRARIES})

include(CTest)
set(SCOUT_TERRAIN_TEST_OVERLAY "" CACHE PATH "Isolated colcon install prefix for terrain ROS tests")
set(SCOUT_TERRAIN_TEST_FIXTURE "" CACHE FILEPATH "Archived M2 profile for delayed terrain acceptance")
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(TERRAIN_TESTS "${CMAKE_CURRENT_SOURCE_DIR}/../continuous_terrain_replay")
  set(TRIAL_PROFILE "${SOURCE}/common/config/scout_mini_continuous_trial.yaml")
  function(scout_replay_test name script)
    add_test(NAME ${name} COMMAND ${Python3_EXECUTABLE} "${TERRAIN_TESTS}/${script}.py" ${ARGN}
      --out "${CMAKE_CURRENT_BINARY_DIR}/tests/${name}")
    # Isolate ROS discovery from the field stack and other tests on the host.
    set_tests_properties(${name} PROPERTIES RUN_SERIAL TRUE TIMEOUT 90
      ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=192")
  endfunction()
  foreach(case dropout recovery)
    scout_replay_test(terrain_${case} recovery_gate --binary $<TARGET_FILE:replay_step>
      --params "${TRIAL_PROFILE}" --case ${case})
  endforeach()
  if(SCOUT_TERRAIN_TEST_OVERLAY)
    foreach(case prior queue replan)
      scout_replay_test(terrain_${case} verify_remediation --params "${TRIAL_PROFILE}"
        --overlay "${SCOUT_TERRAIN_TEST_OVERLAY}" --case ${case})
    endforeach()
    scout_replay_test(terrain_replan99 verify_remediation --params "${TRIAL_PROFILE}"
      --overlay "${SCOUT_TERRAIN_TEST_OVERLAY}" --case replan --hard-cost 99)
  endif()
  if(SCOUT_TERRAIN_TEST_FIXTURE)
    scout_replay_test(terrain_trajectory trajectory_gate --binary $<TARGET_FILE:replay_step>
      --params "${SCOUT_TERRAIN_TEST_FIXTURE}")
  endif()
endif()
