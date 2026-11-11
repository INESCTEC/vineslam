cmake_minimum_required(VERSION 3.8)
project(vineslam_ros)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Compiler-specific options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find required packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(vineslam_core REQUIRED)
find_package(PCL REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(ZLIB REQUIRED)

# Include directories
include_directories(include)

# Declare dependencies
set(dependencies
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  interactive_markers
  nav_msgs
  diagnostic_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  Boost
  OpenCV
  Eigen3
)

# ------------ vineslam_lidar_odometry ------------  #

# Create standalone executable
add_executable(vineslam_lidar_odometry_node
  src/vineslam_lidar_odometry.cpp
)

# Link dependencies for executable
target_link_libraries(vineslam_lidar_odometry_node
  vineslam_core::vineslam_core
  stdc++fs
)

# Apply ament dependencies for executable
ament_target_dependencies(vineslam_lidar_odometry_node ${dependencies})

install(TARGETS vineslam_lidar_odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

# ------------ vineslam_feature_extractor ------------  #

# Create standalone executable
add_executable(vineslam_feature_extractor_node
  src/vineslam_feature_extractor.cpp
)

# Link dependencies for executable
target_link_libraries(vineslam_feature_extractor_node
  vineslam_core::vineslam_core
  stdc++fs
)

# Apply ament dependencies for executable
ament_target_dependencies(vineslam_feature_extractor_node ${dependencies})

install(TARGETS vineslam_feature_extractor_node
  DESTINATION lib/${PROJECT_NAME}
)

# ------------ vineslam_localization ------------  #

# Create standalone executable
add_executable(vineslam_localization_node
  src/vineslam_utilities.cpp
  src/vineslam_localization.cpp
)

# Link dependencies for executable
target_link_libraries(vineslam_localization_node
  vineslam_core::vineslam_core
  ${PCL_LIBRARIES}
  stdc++fs
)

# Apply ament dependencies for executable
ament_target_dependencies(vineslam_localization_node ${dependencies})
# Pose graph back-end (mapping.backend), only when vineslam_core was built with GTSAM
if(TARGET vineslam_core::vineslam_backend)
  target_link_libraries(vineslam_localization_node vineslam_core::vineslam_backend)
  message(STATUS "vineslam_localization_node: pose graph back-end enabled")
endif()

install(TARGETS vineslam_localization_node
  DESTINATION lib/${PROJECT_NAME}
)

# ------------ vineslam_monitor ------------  #

# On-robot monitor: CPU / RAM, sensor rates, processing times and localization health in rotated files
add_library(vineslam_monitor_lib STATIC
  src/monitor/system_probe.cpp
  src/monitor/window_writer.cpp
  src/monitor/tilt_bias.cpp
)
target_include_directories(vineslam_monitor_lib PUBLIC include)
target_link_libraries(vineslam_monitor_lib ZLIB::ZLIB stdc++fs)

add_executable(vineslam_monitor_node src/vineslam_monitor.cpp)
target_link_libraries(vineslam_monitor_node vineslam_monitor_lib nlohmann_json::nlohmann_json)
ament_target_dependencies(vineslam_monitor_node rclcpp std_msgs geometry_msgs diagnostic_msgs rcl_interfaces)
install(TARGETS vineslam_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

# ------------ export_map_2d (tool) ------------  #

# 2D map (map_2d/: map.yaml + map.pgm) of a saved map, as the SLAM writes it when it saves the map
add_executable(export_map_2d tools/export_map_2d.cpp)
target_link_libraries(export_map_2d vineslam_core::vineslam_core)
install(TARGETS export_map_2d
  DESTINATION lib/${PROJECT_NAME}
)

# ------------ golden_replay (tool) ------------  #

# Deterministic replay of a bag through both nodes, callbacks called directly (no executor). Built from
# the node sources without their main() (VINESLAM_NO_MAIN).
find_package(rosbag2_cpp QUIET)
if(rosbag2_cpp_FOUND)
  add_executable(golden_replay
    tools/golden_replay.cpp
    src/vineslam_feature_extractor.cpp
    src/vineslam_utilities.cpp
    src/vineslam_localization.cpp
  )
  target_compile_definitions(golden_replay PRIVATE VINESLAM_NO_MAIN)
  target_link_libraries(golden_replay
    vineslam_core::vineslam_core
    ${PCL_LIBRARIES}
    stdc++fs
  )
  ament_target_dependencies(golden_replay ${dependencies} rosbag2_cpp)
  if(TARGET vineslam_core::vineslam_backend)
    target_link_libraries(golden_replay vineslam_core::vineslam_backend)
  endif()
  install(TARGETS golden_replay
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "rosbag2_cpp not found: golden_replay not built")
endif()

# ------------------------------------------------------- #

# Install headers
install(DIRECTORY include/
  DESTINATION include/
)

# Install launch and config files (if any)
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
  OPTIONAL
)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_monitor test/test_monitor.cpp)
  target_link_libraries(test_monitor vineslam_monitor_lib)
endif()

# Generate package
ament_package()
