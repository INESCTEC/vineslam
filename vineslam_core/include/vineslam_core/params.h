/**
 * @file params.h
 * @brief Global parameters structure for VineSLAM system configuration
 */

#pragma once

#include <iostream>
#include <vector>

namespace vineslam_core
{

/**
 * @brief Complete configuration parameters for the VineSLAM system
 *
 * This structure holds all configuration parameters used across the SLAM system,
 * including ROS2 frame IDs, sensor configurations, algorithm parameters, and
 * mapping settings. Parameters are typically loaded from ROS2 parameter server
 * or configuration files.
 */
struct Parameters
{
  // -----------------------------------
  // ------ System settings
  // -----------------------------------

  /// @brief World/global coordinate frame ID (typically "map")
  std::string world_frame_id_{};

  /// @brief Robot base coordinate frame ID (typically "base_link")
  std::string base_frame_id_{};

  /// @brief Odometry coordinate frame ID (typically "odom")
  std::string odom_frame_id_{};

  /// @brief LiDAR sensor coordinate frame ID
  std::string lidar_frame_id_{};

  /// @brief IMU sensor coordinate frame ID
  std::string imu_frame_id_{};

  /// @brief GPS sensor coordinate frame ID
  std::string gps_frame_id_{};

  /// @brief IMU sensor coordinate frame ID
  std::string lidar_type_{};

  // -----------------------------------
  // ------ System flags
  // -----------------------------------

  /// @brief Enable LiDAR feature extraction and usage
  bool use_lidar_features_{};

  /// @brief Enable vertical plane detection and mapping
  bool use_vertical_planes_{};

  /// @brief Enable ground plane detection and usage
  bool use_ground_plane_{};

  /// @brief Enable GPS/GNSS sensor integration
  bool use_gps_{};

  /// @brief Use GPS altitude information
  bool use_gps_altitude_{};

  /// @brief Use GPS heading information
  bool use_gps_heading_{};

  /// @brief Enable IMU sensor integration
  bool use_imu_{};

  /// @brief Enable gyroscope data usage from IMU
  bool use_gyroscope_{};

  /// @brief ROS2 publishing verbosity level (0=minimal, 1=normal, 2=debug)
  uint16_t publish_level_{};

  /// @brief System initialization method (0=manual, 1=GPS, 2=automatic)
  uint16_t initialization_type_{};

  // -----------------------------------
  // ------ Map origin - datum
  // -----------------------------------

  /// @brief Map datum latitude in decimal degrees
  double map_datum_lat_{};

  /// @brief Map datum longitude in decimal degrees
  double map_datum_long_{};

  /// @brief Map datum altitude in meters
  double map_datum_alt_{};

  // -----------------------------------
  // ------ Heading offset (if we are using GNSS heading)
  // -----------------------------------

  /// @brief Heading offset to correct GPS heading (radians)
  double heading_offset_{};

  // -----------------------------------
  // ------ Roll/Pitch offset (if we are using IMU)
  // -----------------------------------

  /// @brief Roll offset to correct IMU orientation (radians)
  double imu_roll_offset_{};

  /// @brief Pitch offset to correct IMU orientation (radians)
  double imu_pitch_offset_{};

  // -----------------------------------
  // ------ Robot dimensions
  // -----------------------------------

  /// @brief Robot dimension along X-axis (meters)
  float robot_dim_x_;

  /// @brief Robot dimension along Y-axis (meters)
  float robot_dim_y_;

  /// @brief Robot dimension along Z-axis (meters)
  float robot_dim_z_;

  // -----------------------------------
  // ------ Multi-layer mapping parameters
  // -----------------------------------

  /// @brief Enable automatic topological map generation
  bool autogen_topological_map_{};

  /// @brief Grid map origin X coordinate (meters)
  float gridmap_origin_x_{};

  /// @brief Grid map origin Y coordinate (meters)
  float gridmap_origin_y_{};

  /// @brief Grid map origin Z coordinate (meters)
  float gridmap_origin_z_{};

  /// @brief Grid map width (meters)
  float gridmap_width_{};

  /// @brief Grid map length (meters)
  float gridmap_lenght_{};

  /// @brief Grid map height (meters)
  float gridmap_height_{};

  /// @brief Grid map resolution (meters per cell)
  float gridmap_resolution_{};

  /// @brief Topological map node dimension along X-axis (meters)
  float topological_map_dim_x_{};

  /// @brief Topological map node dimension along Y-axis (meters)
  float topological_map_dim_y_{};

  /// @brief Topological map square size (meters)
  float topological_map_dim_square_size_{};

  /// @brief Output folder path for generated maps
  std::string map_output_folder_;

  /// @brief Input file path for loading existing maps
  std::string map_input_file_{};

  /// @brief Input file path for elevation map data
  std::string elevation_map_input_file_{};

  /// @brief Input file path for topological map data
  std::string topological_map_input_file_{};

  /// @brief Folder path containing grid map files
  std::string grid_map_files_folder_{};

  /// @brief Folder path for topological map storage
  std::string topological_map_folder_{};

  // -----------------------------------
  // ------ Particle filter parameters
  // -----------------------------------

  /// @brief Number of particles in the particle filter
  int number_particles_{};

  /// @brief Standard deviation for X position noise (meters)
  float sigma_xx_{};

  /// @brief Standard deviation for Y position noise (meters)
  float sigma_yy_{};

  /// @brief Standard deviation for Z position noise (meters)
  float sigma_zz_{};

  /// @brief Standard deviation for roll angle noise (radians)
  float sigma_RR_{};

  /// @brief Standard deviation for pitch angle noise (radians)
  float sigma_PP_{};

  /// @brief Standard deviation for yaw angle noise (radians)
  float sigma_YY_{};

  // -----------------------------------
  // ------ METHODS
  // -----------------------------------

  /**
   * @brief Default constructor
   */
  Parameters() = default;

  /**
   * @brief Copy constructor: every member (the implicit one, declared because of operator=)
   */
  Parameters(const Parameters&) = default;

  /**
   * @brief Assignment operator
   * @param p Parameters to assign from
   * @return Reference to this Parameters object
   * @note Current implementation is incomplete and should be properly implemented
   */
  Parameters& operator=(const Parameters& p)
  {
    if (this != &p)
    {
      // Copy all members
      world_frame_id_ = p.world_frame_id_;
      base_frame_id_ = p.base_frame_id_;
      odom_frame_id_ = p.odom_frame_id_;
      lidar_frame_id_ = p.lidar_frame_id_;
      imu_frame_id_ = p.imu_frame_id_;
      gps_frame_id_ = p.gps_frame_id_;
      lidar_type_ = p.lidar_type_;

      use_lidar_features_ = p.use_lidar_features_;
      use_vertical_planes_ = p.use_vertical_planes_;
      use_ground_plane_ = p.use_ground_plane_;
      use_gps_ = p.use_gps_;
      use_gps_altitude_ = p.use_gps_altitude_;
      use_gps_heading_ = p.use_gps_heading_;
      use_imu_ = p.use_imu_;
      use_gyroscope_ = p.use_gyroscope_;
      publish_level_ = p.publish_level_;
      initialization_type_ = p.initialization_type_;

      map_datum_lat_ = p.map_datum_lat_;
      map_datum_long_ = p.map_datum_long_;
      map_datum_alt_ = p.map_datum_alt_;

      heading_offset_ = p.heading_offset_;
      imu_roll_offset_ = p.imu_roll_offset_;
      imu_pitch_offset_ = p.imu_pitch_offset_;

      robot_dim_x_ = p.robot_dim_x_;
      robot_dim_y_ = p.robot_dim_y_;
      robot_dim_z_ = p.robot_dim_z_;

      autogen_topological_map_ = p.autogen_topological_map_;
      gridmap_origin_x_ = p.gridmap_origin_x_;
      gridmap_origin_y_ = p.gridmap_origin_y_;
      gridmap_origin_z_ = p.gridmap_origin_z_;
      gridmap_width_ = p.gridmap_width_;
      gridmap_lenght_ = p.gridmap_lenght_;
      gridmap_height_ = p.gridmap_height_;
      gridmap_resolution_ = p.gridmap_resolution_;
      topological_map_dim_x_ = p.topological_map_dim_x_;
      topological_map_dim_y_ = p.topological_map_dim_y_;
      topological_map_dim_square_size_ = p.topological_map_dim_square_size_;

      map_output_folder_ = p.map_output_folder_;
      map_input_file_ = p.map_input_file_;
      elevation_map_input_file_ = p.elevation_map_input_file_;
      topological_map_input_file_ = p.topological_map_input_file_;
      grid_map_files_folder_ = p.grid_map_files_folder_;
      topological_map_folder_ = p.topological_map_folder_;

      number_particles_ = p.number_particles_;
      sigma_xx_ = p.sigma_xx_;
      sigma_yy_ = p.sigma_yy_;
      sigma_zz_ = p.sigma_zz_;
      sigma_RR_ = p.sigma_RR_;
      sigma_PP_ = p.sigma_PP_;
      sigma_YY_ = p.sigma_YY_;
    }
    return *this;
  }
};

}  // namespace vineslam_core
