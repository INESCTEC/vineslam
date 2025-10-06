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

# Check for CUDA support
include(CheckLanguage)
check_language(CUDA)

# General packages
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)
find_package(OpenCV REQUIRED)

# CUDA packages (optional)
set(USE_CUDA FALSE)
if(CMAKE_CUDA_COMPILER)
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)
  set(CMAKE_CUDA_STANDARD 17)
  set(CMAKE_CUDA_STANDARD_REQUIRED ON)
  set(USE_CUDA TRUE)
  add_definitions(-DUSE_CUDA)
  message(STATUS "CUDA support enabled")
else()
  message(STATUS "CUDA not found - building without GPU acceleration")
endif()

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

  # Algorithms - LiDAR Odometry
  src/algorithms/odometry/feature_matcher.cpp
  src/algorithms/odometry/scan_optimizer.cpp
  src/algorithms/odometry/transform_accumulator.cpp
  src/algorithms/odometry/lidar_odometry.cpp
  
  # Algorithms - Localization
  src/algorithms/localization/map_interface.cpp
  src/algorithms/localization/particle.cpp
  src/algorithms/localization/particle_filter.cpp
  src/algorithms/localization/motion_models/odometry_motion_model_2d.cpp
  src/algorithms/localization/motion_models/odometry_motion_model_3d.cpp
  src/algorithms/localization/measurement_models/measurement_model_base.cpp
  src/algorithms/localization/measurement_models/gnss_measurement_model.cpp
  src/algorithms/localization/measurement_models/imu_measurement_model.cpp
  src/algorithms/localization/measurement_models/lidar_measurement_model.cpp
  src/algorithms/localization/resampling/low_variance_resampling.cpp
  src/algorithms/localization/resampling/systematic_resampling.cpp
  
  # Algorithms - Mapping
  src/algorithms/mapping/feature_mapper.cpp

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
  
  # Utilities
  src/utils/geodetic.cpp
  src/utils/timer.cpp
)

# CUDA source files (optional)
set(VINESLAM_CUDA_SOURCES
  src/kernels/particle_filter.cu
  src/kernels/ransac.cu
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

# Add CUDA library if available
if(USE_CUDA)
  # Create CUDA library
  add_library(${PROJECT_NAME}_cuda STATIC ${VINESLAM_CUDA_SOURCES})
  
  # Set CUDA properties
  set_target_properties(${PROJECT_NAME}_cuda PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
    CUDA_ARCHITECTURES "50;60;61;70;75;80;86"
  )
  
  # Link CUDA library to main library - using plain syntax
  target_link_libraries(${PROJECT_NAME}
    ${PROJECT_NAME}_cuda
    CUDA::cudart
    CUDA::cublas
  )
  
  # Export CUDA library
  ament_export_targets(export_${PROJECT_NAME}_cuda HAS_LIBRARY_TARGET)
  
  # Install CUDA library
  install(TARGETS ${PROJECT_NAME}_cuda
    EXPORT export_${PROJECT_NAME}_cuda
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  
  # Add GPU-specific source if CUDA available
  target_sources(${PROJECT_NAME} PRIVATE
    src/algorithms/filters/ransac_gpu.cpp
  )
endif()

# Compiler definitions
target_compile_definitions(${PROJECT_NAME}
  PRIVATE
    $<$<BOOL:${USE_CUDA}>:USE_CUDA>
)

# Set target properties for main library
set_target_properties(${PROJECT_NAME} PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  POSITION_INDEPENDENT_CODE ON
)

# Export targets and dependencies
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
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
  
  # Add custom tests if needed
  # find_package(ament_cmake_gtest REQUIRED)
  # ament_add_gtest(${PROJECT_NAME}_test
  #   test/test_basic_functionality.cpp
  # )
  # target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})
endif()

# Generate package
ament_package()
