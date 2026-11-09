cmake_minimum_required(VERSION 3.8)
project(vineslam_core)

# Default to C++17 (upgraded from C++14 for better modern C++ support)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Compiler-specific options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# General packages
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)
find_package(OpenCV REQUIRED)

# Include directories
include_directories(include)

# Collect all C++ source files
set(VINESLAM_CORE_SOURCES
  # Algorithms - Filters
  src/algorithms/filters/convex_hull.cpp
  src/algorithms/filters/ransac.cpp
  
  # Algorithms - LiDAR Processing
  src/algorithms/lidar_processing/range_projector.cpp
  src/algorithms/lidar_processing/ground_detector.cpp
  src/algorithms/lidar_processing/plane_segmentor.cpp
  src/algorithms/lidar_processing/feature_extractor.cpp
  src/algorithms/lidar_processing/lidar_processor.cpp
  src/algorithms/lidar_processing/deskewer.cpp
  src/algorithms/lidar_processing/point_time.cpp

  # Algorithms - LiDAR Odometry
  # missing ICP
  
  # Algorithms - Localization
  src/algorithms/localization/attitude_estimator.cpp
  src/algorithms/localization/map_interface.cpp
  src/algorithms/localization/particle.cpp
  src/algorithms/localization/particle_filter.cpp
  src/algorithms/localization/motion_models/odometry_motion_model_2d.cpp
  src/algorithms/localization/motion_models/odometry_motion_model_3d.cpp
  src/algorithms/localization/measurement_models/measurement_model_base.cpp
  src/algorithms/localization/measurement_models/gnss_measurement_model.cpp
  src/algorithms/localization/measurement_models/lidar_measurement_model.cpp
  src/algorithms/localization/measurement_models/correspondence_builder.cpp
  src/algorithms/localization/pose_refiner.cpp
  src/algorithms/lidar_processing/ring_geometry.cpp
  src/algorithms/lidar_processing/voxel_filter.cpp
  src/algorithms/mapping/kd_tree.cpp
  src/algorithms/mapping/keyframe_local_map.cpp
  src/algorithms/mapping/keyframe_cloud_store.cpp
  src/algorithms/mapping/node_keyframe_map.cpp
  src/algorithms/mapping/map_2d.cpp
  src/algorithms/mapping/icp.cpp
  src/algorithms/localization/scan_to_map_optimizer.cpp
  src/algorithms/localization/localization_health.cpp
  src/algorithms/localization/feature_scan_assembler.cpp
  src/algorithms/localization/motion_buffer.cpp
  src/algorithms/localization/resampling/low_variance_resampling.cpp
  
  # Algorithms - Mapping
  src/algorithms/mapping/feature_mapper.cpp
  src/algorithms/mapping/keyframes.cpp

  # Data Structures - Features
  src/data_structures/features/feature.cpp
  
  # Data Structures - Geometry
  src/data_structures/geometry/point.cpp
  src/data_structures/geometry/pose.cpp
  src/data_structures/geometry/tf.cpp
  src/data_structures/geometry/vec.cpp
  
  # Data Structures - Maps
  src/data_structures/maps/occupancy_map.cpp
  src/data_structures/maps/topological_map.cpp
  src/data_structures/maps/terrain_map.cpp
  
  # Serialization
  src/serialization/occupancy_map_parser.cpp
  src/serialization/occupancy_map_writer.cpp
  src/serialization/topological_map_parser.cpp
  src/serialization/topological_map_writer.cpp
  src/serialization/map_2d_writer.cpp
  
  # Utilities
  src/utils/geodetic.cpp
  src/utils/timer.cpp
)

# Create main library
add_library(${PROJECT_NAME} ${VINESLAM_CORE_SOURCES})

# Set target properties
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# Link dependencies - using plain syntax to avoid conflicts with ament
target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  ${OpenCV_LIBS}
  Boost::system
  Boost::filesystem
)

# Set target properties for main library
set_target_properties(${PROJECT_NAME} PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON
)

# Optional pose graph back-end (Fase 2): only with GTSAM, for the mapping (SLAM) builds. The
# robots' localization-only build does not need it.
option(VINESLAM_WITH_GTSAM "Build the GTSAM pose graph back-end (vineslam_backend) if GTSAM is found" ON)
set(VINESLAM_BACKEND_BUILT OFF)
if(VINESLAM_WITH_GTSAM)
  find_package(GTSAM QUIET)
  if(GTSAM_FOUND)
    add_library(vineslam_backend src/backend/pose_graph.cpp)
    target_include_directories(vineslam_backend PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
    )
    target_link_libraries(vineslam_backend PUBLIC ${PROJECT_NAME} gtsam)
    target_compile_definitions(vineslam_backend PUBLIC VINESLAM_WITH_GTSAM)
    set_target_properties(vineslam_backend PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
    install(TARGETS vineslam_backend
      EXPORT export_${PROJECT_NAME}
      ARCHIVE DESTINATION lib
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION bin
    )
    set(VINESLAM_BACKEND_BUILT ON)
    message(STATUS "vineslam_backend: GTSAM ${GTSAM_VERSION} found, pose graph back-end built")
  else()
    message(STATUS "vineslam_backend: GTSAM not found, pose graph back-end not built")
  endif()
endif()

# Export targets and dependencies
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
if(VINESLAM_BACKEND_BUILT)
  ament_export_dependencies(GTSAM)
endif()
ament_export_dependencies(
  ament_cmake
  Eigen3
  Boost
  OpenCV
)

# Apply ament dependencies
ament_target_dependencies(${PROJECT_NAME}
  ament_cmake
  Eigen3
  Boost
  OpenCV
)

# Install targets
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Install headers
install(DIRECTORY include/
  DESTINATION include/
)

# Testing support
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Add linting tests
  ament_lint_auto_find_test_dependencies()
  
  # Unit tests
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_low_variance_resampling
    test/test_low_variance_resampling.cpp
  )
  target_link_libraries(test_low_variance_resampling ${PROJECT_NAME})
  ament_add_gtest(test_attitude_estimator
    test/test_attitude_estimator.cpp
  )
  target_link_libraries(test_attitude_estimator ${PROJECT_NAME})
  ament_add_gtest(test_motion_model_attitude
    test/test_motion_model_attitude.cpp
  )
  target_link_libraries(test_motion_model_attitude ${PROJECT_NAME})
  ament_add_gtest(test_topological_map_release
    test/test_topological_map_release.cpp
  )
  target_link_libraries(test_topological_map_release ${PROJECT_NAME})
  ament_add_gtest(test_ground_detector
    test/test_ground_detector.cpp
  )
  target_link_libraries(test_ground_detector ${PROJECT_NAME})
  ament_add_gtest(test_point_time
    test/test_point_time.cpp
  )
  target_link_libraries(test_point_time ${PROJECT_NAME})
  ament_add_gtest(test_deskewer
    test/test_deskewer.cpp
  )
  target_link_libraries(test_deskewer ${PROJECT_NAME})
  ament_add_gtest(test_topological_map_query
    test/test_topological_map_query.cpp
  )
  target_link_libraries(test_topological_map_query ${PROJECT_NAME})
  ament_add_gtest(test_correspondence_builder
    test/test_correspondence_builder.cpp
  )
  target_link_libraries(test_correspondence_builder ${PROJECT_NAME})
  ament_add_gtest(test_point_to_plane_likelihood
    test/test_point_to_plane_likelihood.cpp
  )
  target_link_libraries(test_point_to_plane_likelihood ${PROJECT_NAME})
  ament_add_gtest(test_pf_robustness
    test/test_pf_robustness.cpp
  )
  target_link_libraries(test_pf_robustness ${PROJECT_NAME})
  ament_add_gtest(test_pose_refiner
    test/test_pose_refiner.cpp
  )
  target_link_libraries(test_pose_refiner ${PROJECT_NAME})
  ament_add_gtest(test_feature_scan_assembler
    test/test_feature_scan_assembler.cpp
  )
  target_link_libraries(test_feature_scan_assembler ${PROJECT_NAME})
  ament_add_gtest(test_motion_buffer
    test/test_motion_buffer.cpp
  )
  target_link_libraries(test_motion_buffer ${PROJECT_NAME})
  ament_add_gtest(test_keyframes
    test/test_keyframes.cpp
  )
  target_link_libraries(test_keyframes ${PROJECT_NAME})
  ament_add_gtest(test_ring_geometry
    test/test_ring_geometry.cpp
  )
  target_link_libraries(test_ring_geometry ${PROJECT_NAME})
  ament_add_gtest(test_voxel_filter
    test/test_voxel_filter.cpp
  )
  target_link_libraries(test_voxel_filter ${PROJECT_NAME})
  ament_add_gtest(test_scan_to_map
    test/test_scan_to_map.cpp
  )
  target_link_libraries(test_scan_to_map ${PROJECT_NAME})
  ament_add_gtest(test_localization_health
    test/test_localization_health.cpp
  )
  target_link_libraries(test_localization_health ${PROJECT_NAME})
  ament_add_gtest(test_dense_feature_sets
    test/test_dense_feature_sets.cpp
  )
  target_link_libraries(test_dense_feature_sets ${PROJECT_NAME})
  ament_add_gtest(test_topological_map_parser
    test/test_topological_map_parser.cpp
  )
  target_link_libraries(test_topological_map_parser ${PROJECT_NAME})
  ament_add_gtest(test_look_up_table
    test/test_look_up_table.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_look_up_table ${PROJECT_NAME})
  ament_add_gtest(test_constant_memory
    test/test_constant_memory.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_constant_memory ${PROJECT_NAME})
  ament_add_gtest(test_keyframe_cloud_store
    test/test_keyframe_cloud_store.cpp
  )
  target_link_libraries(test_keyframe_cloud_store ${PROJECT_NAME})
  ament_add_gtest(test_determinism
    test/test_determinism.cpp
  )
  target_link_libraries(test_determinism ${PROJECT_NAME})
  ament_add_gtest(test_map_2d
    test/test_map_2d.cpp
  )
  target_link_libraries(test_map_2d ${PROJECT_NAME})
  if(VINESLAM_BACKEND_BUILT)
    ament_add_gtest(test_pose_graph
      test/test_pose_graph.cpp
    )
    target_link_libraries(test_pose_graph vineslam_backend)
  endif()
endif()

# Generate package
ament_package()
