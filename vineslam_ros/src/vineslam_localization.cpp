#include <vineslam_ros/vineslam_localization.h>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <chrono>
#include <fstream>
#include <unistd.h>
#include <sstream>
#include <iomanip>

namespace vineslam_ros
{

namespace
{

Eigen::Isometry3f toIsometry(const vineslam_core::Pose& p)
{
  Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
  T.linear() = (Eigen::AngleAxisf(p.Y_, Eigen::Vector3f::UnitZ()) * Eigen::AngleAxisf(p.P_, Eigen::Vector3f::UnitY()) * Eigen::AngleAxisf(p.R_, Eigen::Vector3f::UnitX())).toRotationMatrix();
  T.translation() = Eigen::Vector3f(p.x_, p.y_, p.z_);
  return T;
}

vineslam_core::Pose fromIsometry(const Eigen::Isometry3f& T)
{
  std::array<float, 9> R;
  for (int r = 0; r < 3; ++r)
  {
    for (int c = 0; c < 3; ++c)
    {
      R[3 * r + c] = T.linear()(r, c);
    }
  }
  return vineslam_core::Pose(R, { T.translation().x(), T.translation().y(), T.translation().z() });
}

}  // namespace

// ============================================================================
// CONSTRUCTOR & INITIALIZATION
// ============================================================================

VineSLAMLocalization::VineSLAMLocalization(const rclcpp::NodeOptions& node_options) : rclcpp::Node("vineslam_localization", node_options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing VineSLAM Localization Component...");

  loadParameters();
  initializeTransforms();
  initializeCore();
  initializeRosInterface();

  if (!config_.enable_mapping_)
  {
    initializeLocalizationOnlyMode();
  }

  RCLCPP_INFO(this->get_logger(), "VineSLAM Localization Component initialized successfully");
  RCLCPP_INFO(this->get_logger(), "Waiting for odometry to initialize particle filter...");
}

void VineSLAMLocalization::loadParameters()
{
  // Frame IDs
  this->declare_parameter("world_frame_id", core_params_.world_frame_id_);
  this->get_parameter("world_frame_id", core_params_.world_frame_id_);

  this->declare_parameter("base_frame_id", core_params_.base_frame_id_);
  this->get_parameter("base_frame_id", core_params_.base_frame_id_);

  this->declare_parameter("imu_frame_id", core_params_.imu_frame_id_);
  this->get_parameter("imu_frame_id", core_params_.imu_frame_id_);

  this->declare_parameter("gps_frame_id", core_params_.gps_frame_id_);
  this->get_parameter("gps_frame_id", core_params_.gps_frame_id_);

  // Particle filter configuration
  this->declare_parameter("num_particles", static_cast<int>(pf_config_.num_particles_));
  this->get_parameter("num_particles", pf_config_.num_particles_);

  this->declare_parameter("min_translation_update", pf_config_.min_translation_update_);
  this->get_parameter("min_translation_update", pf_config_.min_translation_update_);

  this->declare_parameter("min_rotation_update", pf_config_.min_rotation_update_);
  this->get_parameter("min_rotation_update", pf_config_.min_rotation_update_);

  // Motion model noise parameters
  this->declare_parameter("motion_model.sigma_xx", pf_config_.motion_2d_config_.sigma_xx_);
  this->get_parameter("motion_model.sigma_xx", pf_config_.motion_2d_config_.sigma_xx_);

  this->declare_parameter("motion_model.sigma_yy", pf_config_.motion_2d_config_.sigma_yy_);
  this->get_parameter("motion_model.sigma_yy", pf_config_.motion_2d_config_.sigma_yy_);

  this->declare_parameter("motion_model.sigma_zz", pf_config_.motion_2d_config_.sigma_zz_);
  this->get_parameter("motion_model.sigma_zz", pf_config_.motion_2d_config_.sigma_zz_);

  this->declare_parameter("motion_model.sigma_xy", pf_config_.motion_2d_config_.sigma_xy_);
  this->get_parameter("motion_model.sigma_xy", pf_config_.motion_2d_config_.sigma_xy_);

  this->declare_parameter("motion_model.sigma_yaw_yaw", pf_config_.motion_2d_config_.sigma_yaw_yaw_);
  this->get_parameter("motion_model.sigma_yaw_yaw", pf_config_.motion_2d_config_.sigma_yaw_yaw_);

  this->declare_parameter("motion_model.sigma_yaw_trans", pf_config_.motion_2d_config_.sigma_yaw_trans_);
  this->get_parameter("motion_model.sigma_yaw_trans", pf_config_.motion_2d_config_.sigma_yaw_trans_);

  this->declare_parameter("motion_model.sigma_roll", pf_config_.motion_2d_config_.sigma_roll_);
  this->get_parameter("motion_model.sigma_roll", pf_config_.motion_2d_config_.sigma_roll_);

  this->declare_parameter("motion_model.sigma_pitch", pf_config_.motion_2d_config_.sigma_pitch_);
  this->get_parameter("motion_model.sigma_pitch", pf_config_.motion_2d_config_.sigma_pitch_);

  // Motion model type: "2d" (v2 behaviour) or "2d_imu_attitude" (roll/pitch set by the IMU attitude estimator)
  std::string motion_model_type = "2d";
  this->declare_parameter("motion_model.type", motion_model_type);
  this->get_parameter("motion_model.type", motion_model_type);
  if (motion_model_type == "2d_imu_attitude")
  {
    pf_config_.motion_model_type_ = vineslam_core::MotionModelType::ODOMETRY_2D_IMU_ATTITUDE;
  }
  else if (motion_model_type != "2d")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown motion_model.type '%s' (valid: '2d', '2d_imu_attitude'); using '2d'", motion_model_type.c_str());
  }
  RCLCPP_INFO(this->get_logger(), "motion_model.type: %s", pf_config_.motion_model_type_ == vineslam_core::MotionModelType::ODOMETRY_2D_IMU_ATTITUDE ? "2d_imu_attitude" : "2d");

  this->declare_parameter("motion_model.sigma_attitude", pf_config_.motion_2d_config_.sigma_attitude_);
  this->get_parameter("motion_model.sigma_attitude", pf_config_.motion_2d_config_.sigma_attitude_);

  this->declare_parameter("motion_model.sigma_z_per_m", pf_config_.motion_2d_config_.sigma_z_per_m_);
  this->get_parameter("motion_model.sigma_z_per_m", pf_config_.motion_2d_config_.sigma_z_per_m_);

  this->declare_parameter("motion_model.sigma_yaw_per_m", pf_config_.motion_2d_config_.sigma_yaw_per_m_);
  this->get_parameter("motion_model.sigma_yaw_per_m", pf_config_.motion_2d_config_.sigma_yaw_per_m_);

  // Resampling: v2 low variance after every update, or systematic only when the ESS is low (Fase 1 F1.4)
  std::string resampling = "low_variance";
  this->declare_parameter("resampling.type", resampling);
  this->get_parameter("resampling.type", resampling);
  if (resampling == "systematic")
  {
    pf_config_.resampling_type_ = vineslam_core::ResamplingType::SYSTEMATIC;
  }
  else if (resampling != "low_variance")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown resampling.type '%s' (expected 'low_variance' or 'systematic'), using 'low_variance'", resampling.c_str());
    resampling = "low_variance";
  }
  this->declare_parameter("resampling.ess_threshold", pf_config_.systematic_resampling_config_.eff_sample_size_threshold_);
  this->get_parameter("resampling.ess_threshold", pf_config_.systematic_resampling_config_.eff_sample_size_threshold_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_yaw_per_m: %f, resampling.type: %s (ESS threshold %.2f, systematic only)", pf_config_.motion_2d_config_.sigma_yaw_per_m_, resampling.c_str(),
              pf_config_.systematic_resampling_config_.eff_sample_size_threshold_);

  // GNSS configuration
  this->declare_parameter("gnss.datum_latitude", gnss_config_.datum_latitude_);
  this->get_parameter("gnss.datum_latitude", gnss_config_.datum_latitude_);

  this->declare_parameter("gnss.datum_longitude", gnss_config_.datum_longitude_);
  this->get_parameter("gnss.datum_longitude", gnss_config_.datum_longitude_);

  this->declare_parameter("gnss.datum_altitude", gnss_config_.datum_altitude_);
  this->get_parameter("gnss.datum_altitude", gnss_config_.datum_altitude_);

  this->declare_parameter("gnss.use_gnss", gnss_config_.use_gnss_);
  this->get_parameter("gnss.use_gnss", gnss_config_.use_gnss_);

  this->declare_parameter("gnss.use_heading", gnss_config_.use_heading_);
  this->get_parameter("gnss.use_heading", gnss_config_.use_heading_);
  this->declare_parameter("gnss.use_in_filter", gnss_use_in_filter_);
  this->get_parameter("gnss.use_in_filter", gnss_use_in_filter_);
  this->declare_parameter("gnss.init_heading_from_track", gnss_init_from_track_);
  this->get_parameter("gnss.init_heading_from_track", gnss_init_from_track_);
  this->declare_parameter("gnss.init_track_distance", gnss_init_track_distance_);
  this->get_parameter("gnss.init_track_distance", gnss_init_track_distance_);
  this->declare_parameter("gnss.init_track_max_deviation", gnss_init_track_max_deviation_);
  this->get_parameter("gnss.init_track_max_deviation", gnss_init_track_max_deviation_);
  RCLCPP_INFO(this->get_logger(), "gnss.use_in_filter: %s, gnss.init_heading_from_track: %s (%.1f m)", gnss_use_in_filter_ ? "true" : "false", gnss_init_from_track_ ? "true" : "false", gnss_init_track_distance_);

  this->declare_parameter("gnss.heading_offset", gnss_config_.heading_offset_);
  this->get_parameter("gnss.heading_offset", gnss_config_.heading_offset_);

  // Initialize geodetic converter
  geodetic_converter_ = std::make_unique<vineslam_core::Geodetic>(gnss_config_.datum_latitude_, gnss_config_.datum_longitude_, gnss_config_.datum_altitude_);

  // IMU configuration
  this->declare_parameter("imu.use_gyro", imu_config_.use_gyro_);
  this->get_parameter("imu.use_gyro", imu_config_.use_gyro_);

  this->declare_parameter("imu.use_imu", imu_config_.use_imu_);
  this->get_parameter("imu.use_imu", imu_config_.use_imu_);

  this->declare_parameter("imu.offset_pitch", imu_config_.offset_pitch_);
  this->get_parameter("imu.offset_pitch", imu_config_.offset_pitch_);

  this->declare_parameter("imu.attitude_tau", attitude_config_.time_constant_);
  this->get_parameter("imu.attitude_tau", attitude_config_.time_constant_);

  this->declare_parameter("imu.attitude_compensate_centripetal", attitude_compensate_centripetal_);
  this->get_parameter("imu.attitude_compensate_centripetal", attitude_compensate_centripetal_);

  this->declare_parameter("imu.max_gap", imu_max_gap_);
  this->get_parameter("imu.max_gap", imu_max_gap_);

  this->declare_parameter("imu.gyro_bias_estimation", attitude_config_.estimate_gyro_bias_);
  this->get_parameter("imu.gyro_bias_estimation", attitude_config_.estimate_gyro_bias_);

  this->declare_parameter("imu.gyro_bias_correction", gyro_bias_correction_);
  this->get_parameter("imu.gyro_bias_correction", gyro_bias_correction_);
  RCLCPP_INFO(this->get_logger(), "imu.gyro_bias_estimation: %s, imu.gyro_bias_correction (yaw): %s", attitude_config_.estimate_gyro_bias_ ? "true" : "false", gyro_bias_correction_ ? "true" : "false");
  if (gyro_bias_correction_ && !attitude_config_.estimate_gyro_bias_)
  {
    RCLCPP_WARN(this->get_logger(), "imu.gyro_bias_correction needs imu.gyro_bias_estimation: yaw rate will only be rotated to base_link, no bias removed");
  }

  attitude_estimator_ = vineslam_core::AttitudeEstimator(attitude_config_);

  // ========================================================================
  // LiDAR Measurement Model Configuration
  // ========================================================================
  this->declare_parameter("lidar.use_lidar", lidar_config_.use_lidar_);  // Reuse as enable flag
  this->get_parameter("lidar.use_lidar", lidar_config_.use_lidar_);

  this->declare_parameter("lidar.use_gpu", lidar_config_.use_gpu_);
  this->get_parameter("lidar.use_gpu", lidar_config_.use_gpu_);

  // Scan synchronisation: one complete scan per update, optionally moved to the update time
  this->declare_parameter("lidar.sync_features", sync_features_);
  this->get_parameter("lidar.sync_features", sync_features_);
  this->declare_parameter("lidar.align_to_update_time", align_to_update_time_);
  this->get_parameter("lidar.align_to_update_time", align_to_update_time_);
  this->declare_parameter("lidar.scan_time_offset", scan_time_offset_);
  this->get_parameter("lidar.scan_time_offset", scan_time_offset_);
  if (align_to_update_time_ && !sync_features_)
  {
    RCLCPP_ERROR(this->get_logger(), "lidar.align_to_update_time requires lidar.sync_features: alignment disabled");
    align_to_update_time_ = false;
  }
  RCLCPP_INFO(this->get_logger(), "lidar.sync_features: %s, lidar.align_to_update_time: %s (scan_time_offset %.3f s)", sync_features_ ? "true" : "false", align_to_update_time_ ? "true" : "false", scan_time_offset_);

  // Planar features: the flat planars (v2) or the less-flat planars after a voxel filter
  std::string planar_source = "flat";
  this->declare_parameter("lidar.planar_source", planar_source);
  this->get_parameter("lidar.planar_source", planar_source);
  this->declare_parameter("lidar.planar_voxel_size", planar_voxel_size_);
  this->get_parameter("lidar.planar_voxel_size", planar_voxel_size_);
  this->declare_parameter("lidar.planar_max_points", planar_max_points_);
  this->get_parameter("lidar.planar_max_points", planar_max_points_);
  if (planar_source == "less_flat")
  {
    planar_source_ = PlanarSource::LESS_FLAT;
    RCLCPP_INFO(this->get_logger(), "lidar.planar_source: less_flat (voxel %.2f m, at most %d points per scan, 0 = no cap)", planar_voxel_size_, planar_max_points_);
  }
  else if (planar_source != "flat")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown lidar.planar_source '%s' (expected 'flat' or 'less_flat'), using 'flat'", planar_source.c_str());
  }

  this->declare_parameter("lidar.search_radius_cells", lidar_config_.search_radius_cells_);
  this->get_parameter("lidar.search_radius_cells", lidar_config_.search_radius_cells_);
  RCLCPP_INFO(this->get_logger(), "lidar.search_radius_cells: %d", lidar_config_.search_radius_cells_);

  // LiDAR likelihood: v2 per-particle nearest point, or point-to-plane on shared correspondences (Fase 1 F1.3)
  std::string lidar_likelihood = "v2";
  this->declare_parameter("lidar.measurement_model", lidar_likelihood);
  this->get_parameter("lidar.measurement_model", lidar_likelihood);
  if (lidar_likelihood == "point_to_plane")
  {
    lidar_config_.likelihood_ = vineslam_core::LiDARLikelihood::POINT_TO_PLANE;
  }
  else if (lidar_likelihood != "v2")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown lidar.measurement_model '%s' (expected 'v2' or 'point_to_plane'), using 'v2'", lidar_likelihood.c_str());
    lidar_likelihood = "v2";
  }
  this->declare_parameter("lidar.point_to_plane.sigma", lidar_config_.robust_cost_.sigma_sensor_);
  this->get_parameter("lidar.point_to_plane.sigma", lidar_config_.robust_cost_.sigma_sensor_);
  this->declare_parameter("lidar.point_to_plane.kernel_scale", lidar_config_.robust_cost_.kernel_scale_);
  this->get_parameter("lidar.point_to_plane.kernel_scale", lidar_config_.robust_cost_.kernel_scale_);
  this->declare_parameter("lidar.point_to_plane.effective_features", lidar_config_.effective_features_);
  this->get_parameter("lidar.point_to_plane.effective_features", lidar_config_.effective_features_);
  this->declare_parameter("lidar.point_to_plane.use_corners", lidar_config_.robust_cost_.use_corners_);
  this->get_parameter("lidar.point_to_plane.use_corners", lidar_config_.robust_cost_.use_corners_);
  if (lidar_config_.likelihood_ == vineslam_core::LiDARLikelihood::POINT_TO_PLANE)
  {
    RCLCPP_INFO(this->get_logger(), "lidar.measurement_model: point_to_plane (sigma %.3f m, Cauchy scale %.1f sigma, effective features %.0f, corners %s)", lidar_config_.robust_cost_.sigma_sensor_, lidar_config_.robust_cost_.kernel_scale_,
                lidar_config_.effective_features_, lidar_config_.robust_cost_.use_corners_ ? "on" : "off");
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "lidar.measurement_model: v2");
  }

  // Plane/line correspondences at the mean predicted pose (Fase 1 F1.2; always built with point_to_plane)
  auto& corr = lidar_config_.correspondences_;
  this->declare_parameter("lidar.correspondences.diagnostics", lidar_config_.correspondence_diagnostics_);
  this->get_parameter("lidar.correspondences.diagnostics", lidar_config_.correspondence_diagnostics_);
  this->declare_parameter("lidar.correspondences.k_neighbours", corr.k_neighbours_);
  this->get_parameter("lidar.correspondences.k_neighbours", corr.k_neighbours_);
  this->declare_parameter("lidar.correspondences.min_neighbours", corr.min_neighbours_);
  this->get_parameter("lidar.correspondences.min_neighbours", corr.min_neighbours_);
  this->declare_parameter("lidar.correspondences.search_radius_cells", corr.search_radius_cells_);
  this->get_parameter("lidar.correspondences.search_radius_cells", corr.search_radius_cells_);
  this->declare_parameter("lidar.correspondences.max_neighbour_dist", corr.max_neighbour_dist_);
  this->get_parameter("lidar.correspondences.max_neighbour_dist", corr.max_neighbour_dist_);
  this->declare_parameter("lidar.correspondences.min_extent", corr.min_extent_);
  this->get_parameter("lidar.correspondences.min_extent", corr.min_extent_);
  this->declare_parameter("lidar.correspondences.max_plane_thickness", corr.max_plane_thickness_);
  this->get_parameter("lidar.correspondences.max_plane_thickness", corr.max_plane_thickness_);
  this->declare_parameter("lidar.correspondences.max_line_thickness", corr.max_line_thickness_);
  this->get_parameter("lidar.correspondences.max_line_thickness", corr.max_line_thickness_);
  this->declare_parameter("lidar.correspondences.max_thickness_ratio", corr.max_thickness_ratio_);
  this->get_parameter("lidar.correspondences.max_thickness_ratio", corr.max_thickness_ratio_);
  int association_check_samples = static_cast<int>(lidar_config_.association_check_samples_);
  this->declare_parameter("lidar.correspondences.association_check_samples", association_check_samples);
  this->get_parameter("lidar.correspondences.association_check_samples", association_check_samples);
  lidar_config_.association_check_samples_ = static_cast<size_t>(std::max(0, association_check_samples));
  if (lidar_config_.correspondence_diagnostics_)
  {
    RCLCPP_INFO(this->get_logger(), "lidar.correspondences: diagnostics on (k %d, radius %d cells, max thickness plane %.3f / line %.3f m, ratio %.2f, association check %zu samples)", corr.k_neighbours_, corr.search_radius_cells_,
                corr.max_plane_thickness_, corr.max_line_thickness_, corr.max_thickness_ratio_, lidar_config_.association_check_samples_);
  }

  // Gauss-Newton refinement of the estimate (Fase 1 F1.5): off (v2) or diagnostics only
  std::string refinement_mode = "off";
  this->declare_parameter("refinement.mode", refinement_mode);
  this->get_parameter("refinement.mode", refinement_mode);
  if (refinement_mode == "diagnostics")
  {
    refinement_mode_ = RefinementMode::DIAGNOSTICS;
  }
  else if (refinement_mode != "off")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown refinement.mode '%s' (expected 'off' or 'diagnostics'), using 'off'", refinement_mode.c_str());
  }
  this->declare_parameter("refinement.iterations", refiner_config_.iterations_);
  this->get_parameter("refinement.iterations", refiner_config_.iterations_);
  this->declare_parameter("refinement.max_correction_xy", refiner_config_.max_correction_xy_);
  this->get_parameter("refinement.max_correction_xy", refiner_config_.max_correction_xy_);
  this->declare_parameter("refinement.max_correction_yaw", refiner_config_.max_correction_yaw_);
  this->get_parameter("refinement.max_correction_yaw", refiner_config_.max_correction_yaw_);
  this->declare_parameter("refinement.degeneracy_max_std", refiner_config_.degeneracy_max_std_);
  this->get_parameter("refinement.degeneracy_max_std", refiner_config_.degeneracy_max_std_);
  refiner_config_.robust_cost_ = lidar_config_.robust_cost_;
  refiner_config_.effective_features_ = lidar_config_.effective_features_;

  // Keyframes (Fase 2 F2.1)
  double keyframe_min_distance = keyframe_config_.min_distance_, keyframe_min_rotation = keyframe_config_.min_rotation_, keyframe_min_cluster_mass = keyframe_config_.min_cluster_mass_;
  this->declare_parameter("mapping.keyframes.enabled", keyframes_enabled_);
  this->get_parameter("mapping.keyframes.enabled", keyframes_enabled_);
  this->declare_parameter("mapping.keyframes.min_distance", keyframe_min_distance);
  this->get_parameter("mapping.keyframes.min_distance", keyframe_min_distance);
  this->declare_parameter("mapping.keyframes.min_rotation", keyframe_min_rotation);
  this->get_parameter("mapping.keyframes.min_rotation", keyframe_min_rotation);
  this->declare_parameter("mapping.keyframes.min_cluster_mass", keyframe_min_cluster_mass);
  this->get_parameter("mapping.keyframes.min_cluster_mass", keyframe_min_cluster_mass);
  this->declare_parameter("mapping.map_from_keyframes", map_from_keyframes_);
  this->get_parameter("mapping.map_from_keyframes", map_from_keyframes_);
  keyframe_config_.min_distance_ = static_cast<float>(keyframe_min_distance);
  keyframe_config_.min_rotation_ = static_cast<float>(keyframe_min_rotation);
  keyframe_config_.min_cluster_mass_ = static_cast<float>(keyframe_min_cluster_mass);
  if (map_from_keyframes_ && !keyframes_enabled_)
  {
    RCLCPP_ERROR(this->get_logger(), "mapping.map_from_keyframes requires mapping.keyframes.enabled: mapping every scan");
    map_from_keyframes_ = false;
  }
  if (keyframes_enabled_)
  {
    keyframe_selector_ = std::make_unique<vineslam_core::KeyframeSelector>(keyframe_config_);
    keyframe_clusters_ = std::make_unique<vineslam_core::PoseRefiner>();
    RCLCPP_INFO(this->get_logger(), "mapping.keyframes: every %.2f m or %.3f rad, PF dominant cluster >= %.2f; map from keyframes: %s", keyframe_config_.min_distance_, keyframe_config_.min_rotation_, keyframe_config_.min_cluster_mass_,
                map_from_keyframes_ ? "true" : "false");
  }

  // LeGO-LOAM scan-to-map optimisation (v3 S1): off (v2) or diagnostics only
  std::string scan_to_map_mode = "off";
  this->declare_parameter("scan_to_map.mode", scan_to_map_mode);
  this->get_parameter("scan_to_map.mode", scan_to_map_mode);
  this->declare_parameter("scan_to_map.port_compat", scan_to_map_config_.lego_port_compat_);
  this->get_parameter("scan_to_map.port_compat", scan_to_map_config_.lego_port_compat_);
  int scan_to_map_keyframes = static_cast<int>(scan_to_map_map_config_.keyframes_);
  this->declare_parameter("scan_to_map.keyframes", scan_to_map_keyframes);
  this->get_parameter("scan_to_map.keyframes", scan_to_map_keyframes);
  scan_to_map_map_config_.keyframes_ = static_cast<size_t>(std::max(1, scan_to_map_keyframes));
  std::string scan_to_map_features = "vineslam";
  this->declare_parameter("scan_to_map.features", scan_to_map_features);
  this->get_parameter("scan_to_map.features", scan_to_map_features);
  if (scan_to_map_features == "lego")
  {
    if (!sync_features_)
    {
      RCLCPP_ERROR(this->get_logger(), "scan_to_map.features 'lego' requires lidar.sync_features (the sets are separate topics of the same scan): using 'vineslam'");
    }
    else
    {
      scan_to_map_features_ = ScanToMapFeatures::LEGO;
    }
  }
  else if (scan_to_map_features != "vineslam")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown scan_to_map.features '%s' (expected 'vineslam' or 'lego'), using 'vineslam'", scan_to_map_features.c_str());
  }
  this->declare_parameter("scan_to_map.gain", scan_to_map_gain_);
  this->get_parameter("scan_to_map.gain", scan_to_map_gain_);
  this->declare_parameter("scan_to_map.max_correction_xy", scan_to_map_max_correction_xy_);
  this->get_parameter("scan_to_map.max_correction_xy", scan_to_map_max_correction_xy_);
  this->declare_parameter("scan_to_map.max_correction_angle", scan_to_map_max_correction_angle_);
  this->get_parameter("scan_to_map.max_correction_angle", scan_to_map_max_correction_angle_);
  this->declare_parameter("scan_to_map.publish_map", scan_to_map_publish_map_);
  this->get_parameter("scan_to_map.publish_map", scan_to_map_publish_map_);
  std::string local_map = "recent";
  this->declare_parameter("scan_to_map.local_map", local_map);
  this->get_parameter("scan_to_map.local_map", local_map);
  this->declare_parameter("scan_to_map.local_radius", scan_to_map_local_radius_);
  this->get_parameter("scan_to_map.local_radius", scan_to_map_local_radius_);
  this->declare_parameter("scan_to_map.keyframe_voxel", scan_to_map_keyframe_voxel_);
  this->get_parameter("scan_to_map.keyframe_voxel", scan_to_map_keyframe_voxel_);
  if (local_map == "radius")
  {
    scan_to_map_local_map_ = LocalMapSelection::RADIUS;
  }
  else if (local_map != "recent")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown scan_to_map.local_map '%s' (expected 'recent' or 'radius'), using 'recent'", local_map.c_str());
  }
  if (scan_to_map_mode == "diagnostics" || scan_to_map_mode == "apply")
  {
    if (!keyframes_enabled_)
    {
      RCLCPP_ERROR(this->get_logger(), "scan_to_map.mode requires mapping.keyframes.enabled (its map is made of the keyframes): scan_to_map off");
    }
    else
    {
      scan_to_map_mode_ = scan_to_map_mode == "apply" ? ScanToMapMode::APPLY : ScanToMapMode::DIAGNOSTICS;
      scan_to_map_ = std::make_unique<vineslam_core::ScanToMapOptimizer>(scan_to_map_config_);
      scan_to_map_map_ = std::make_unique<vineslam_core::KeyframeLocalMap>(scan_to_map_map_config_);
      if (scan_to_map_features_ == ScanToMapFeatures::LEGO)
      {
        scan_assembler_.requireLegoSets(true);
      }
      if (scan_to_map_mode_ == ScanToMapMode::APPLY)
      {
        RCLCPP_INFO(this->get_logger(), "scan_to_map.mode: apply (the particles follow the optimised pose, gain %.2f; corrections above %.2f m / %.4f rad rejected)", scan_to_map_gain_, scan_to_map_max_correction_xy_,
                    scan_to_map_max_correction_angle_);
      }
      RCLCPP_INFO(this->get_logger(), "scan_to_map: LeGO-LOAM scan-to-map against the latest %zu keyframes, %s, %s features", scan_to_map_map_config_.keyframes_,
                  scan_to_map_config_.lego_port_compat_ ? "LeGO-LOAM-SR port behaviour" : "original LeGO-LOAM behaviour", scan_to_map_features_ == ScanToMapFeatures::LEGO ? "LeGO-LOAM" : "VineSLAM");
    }
  }
  else if (scan_to_map_mode != "off")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown scan_to_map.mode '%s' (expected 'off', 'diagnostics' or 'apply'), using 'off'", scan_to_map_mode.c_str());
  }

  // Pose graph back-end (Fase 2 F2.2)
  std::string backend = "none";
  this->declare_parameter("mapping.backend", backend);
  this->get_parameter("mapping.backend", backend);
  vineslam_core::PoseGraphConfig graph_config;
  {
    double v;
    auto param = [this](const std::string& name, float& value) {
      double d = value;
      this->declare_parameter(name, d);
      this->get_parameter(name, d);
      value = static_cast<float>(d);
    };
    param("mapping.backend.edge_sigma_xy", graph_config.edge_sigma_xy_);
    param("mapping.backend.edge_sigma_xy_per_m", graph_config.edge_sigma_xy_per_m_);
    param("mapping.backend.edge_sigma_z", graph_config.edge_sigma_z_);
    param("mapping.backend.edge_sigma_z_per_m", graph_config.edge_sigma_z_per_m_);
    param("mapping.backend.edge_sigma_tilt", graph_config.edge_sigma_tilt_);
    param("mapping.backend.edge_sigma_tilt_per_m", graph_config.edge_sigma_tilt_per_m_);
    param("mapping.backend.edge_sigma_yaw", graph_config.edge_sigma_yaw_);
    param("mapping.backend.edge_sigma_yaw_per_m", graph_config.edge_sigma_yaw_per_m_);
    param("mapping.backend.attitude_sigma", graph_config.attitude_sigma_);
    param("mapping.backend.gnss_huber_k", graph_config.gnss_huber_k_);
    (void)v;
  }
  std::vector<double> gnss_lever_arm{ 0.0, 0.0, 0.0 };
  this->declare_parameter("mapping.backend.gnss_lever_arm", gnss_lever_arm);
  this->get_parameter("mapping.backend.gnss_lever_arm", gnss_lever_arm);
  if (gnss_lever_arm.size() == 3)
  {
    graph_config.gnss_lever_arm_ = Eigen::Vector3f(static_cast<float>(gnss_lever_arm[0]), static_cast<float>(gnss_lever_arm[1]), static_cast<float>(gnss_lever_arm[2]));
  }
  else
  {
    RCLCPP_ERROR(this->get_logger(), "mapping.backend.gnss_lever_arm must have 3 values [x, y, z]: using zero");
  }
  this->declare_parameter("mapping.backend.gnss_sigma_xy", backend_gnss_sigma_xy_);
  this->get_parameter("mapping.backend.gnss_sigma_xy", backend_gnss_sigma_xy_);
  this->declare_parameter("mapping.backend.gnss_sigma_z", backend_gnss_sigma_z_);
  this->get_parameter("mapping.backend.gnss_sigma_z", backend_gnss_sigma_z_);
  this->declare_parameter("mapping.backend.gnss_sigma_xy_min", backend_gnss_sigma_xy_min_);
  this->get_parameter("mapping.backend.gnss_sigma_xy_min", backend_gnss_sigma_xy_min_);
  this->declare_parameter("mapping.backend.gnss_min_status", backend_gnss_min_status_);
  this->get_parameter("mapping.backend.gnss_min_status", backend_gnss_min_status_);
  this->declare_parameter("mapping.backend.gnss_max_age", backend_gnss_max_age_);
  this->get_parameter("mapping.backend.gnss_max_age", backend_gnss_max_age_);
  this->declare_parameter("mapping.rebuild_after_loop", rebuild_after_loop_);
  this->get_parameter("mapping.rebuild_after_loop", rebuild_after_loop_);
  this->declare_parameter("mapping.rebuild_on_export", rebuild_on_export_);
  this->get_parameter("mapping.rebuild_on_export", rebuild_on_export_);
  this->declare_parameter("mapping.backend.use_gnss", backend_use_gnss_);
  this->get_parameter("mapping.backend.use_gnss", backend_use_gnss_);
  // Loop closures (v3 S7)
  this->declare_parameter("loop.enabled", loop_enabled_);
  this->get_parameter("loop.enabled", loop_enabled_);
  this->declare_parameter("loop.search_radius", loop_search_radius_);
  this->get_parameter("loop.search_radius", loop_search_radius_);
  this->declare_parameter("loop.min_time_gap", loop_min_time_gap_);
  this->get_parameter("loop.min_time_gap", loop_min_time_gap_);
  this->declare_parameter("loop.history_keyframes", loop_history_keyframes_);
  this->get_parameter("loop.history_keyframes", loop_history_keyframes_);
  this->declare_parameter("loop.max_fitness", loop_max_fitness_);
  this->get_parameter("loop.max_fitness", loop_max_fitness_);
  this->declare_parameter("loop.reject_degenerate", loop_reject_degenerate_);
  this->get_parameter("loop.reject_degenerate", loop_reject_degenerate_);
  this->declare_parameter("loop.min_interval", loop_min_interval_);
  this->get_parameter("loop.min_interval", loop_min_interval_);
  this->declare_parameter("loop.sigma_rotation", loop_sigma_rotation_);
  this->get_parameter("loop.sigma_rotation", loop_sigma_rotation_);
  this->declare_parameter("loop.sigma_translation", loop_sigma_translation_);
  this->get_parameter("loop.sigma_translation", loop_sigma_translation_);
  this->declare_parameter("loop.refine", loop_refine_);
  this->get_parameter("loop.refine", loop_refine_);
  this->declare_parameter("loop.max_correction_base", loop_max_correction_base_);
  this->get_parameter("loop.max_correction_base", loop_max_correction_base_);
  this->declare_parameter("loop.max_correction_ratio", loop_max_correction_ratio_);
  this->get_parameter("loop.max_correction_ratio", loop_max_correction_ratio_);
  if (loop_enabled_)
  {
    RCLCPP_INFO(this->get_logger(), "loop.enabled: candidates within %.1f m and %.0f s older, submap +-%d keyframes, ICP fitness <= %.2f, degenerate registrations %s; requires mapping.backend shadow/pose_graph and scan_to_map", loop_search_radius_,
                loop_min_time_gap_, loop_history_keyframes_, loop_max_fitness_, loop_reject_degenerate_ ? "rejected" : "accepted");
  }
  this->declare_parameter("mapping.backend.max_correction_xy", backend_max_correction_xy_);
  this->get_parameter("mapping.backend.max_correction_xy", backend_max_correction_xy_);
  this->declare_parameter("mapping.backend.max_correction_yaw", backend_max_correction_yaw_);
  this->get_parameter("mapping.backend.max_correction_yaw", backend_max_correction_yaw_);
  if (backend == "shadow" || backend == "pose_graph")
  {
#ifdef VINESLAM_WITH_GTSAM
    if (!keyframes_enabled_)
    {
      RCLCPP_ERROR(this->get_logger(), "mapping.backend shadow requires mapping.keyframes.enabled: back-end disabled");
    }
    else
    {
      backend_shadow_ = true;
      backend_feedback_ = backend == "pose_graph";
      pose_graph_ = std::make_unique<vineslam_core::PoseGraph>(graph_config);
      if (backend_feedback_)
      {
        RCLCPP_INFO(this->get_logger(), "mapping.backend: pose_graph (the graph correction re-anchors the particles at every keyframe, at most %.2f m / %.4f rad per keyframe)", backend_max_correction_xy_, backend_max_correction_yaw_);
      }
      RCLCPP_INFO(this->get_logger(), "mapping.backend: shadow (pose graph optimised and published, not fed back); GNSS factors: sigma xy %.3f / z %.3f m when the fix has no covariance, min status %d", backend_gnss_sigma_xy_, backend_gnss_sigma_z_,
                  backend_gnss_min_status_);
    }
#else
    RCLCPP_ERROR(this->get_logger(), "mapping.backend shadow: built without GTSAM (vineslam_backend not available): back-end disabled");
#endif
  }
  else if (backend != "none")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown mapping.backend '%s' (expected 'none', 'shadow' or 'pose_graph'), using 'none'", backend.c_str());
  }

  // Ground observation (G1): z, roll and pitch from the ground planes
  std::string ground_observation = "off";
  this->declare_parameter("ground.observation", ground_observation);
  this->get_parameter("ground.observation", ground_observation);
  if (ground_observation == "z")
  {
    ground_observation_ = GroundObservation::Z;
  }
  else if (ground_observation == "z_roll_pitch")
  {
    ground_observation_ = GroundObservation::Z_ROLL_PITCH;
  }
  else if (ground_observation != "off")
  {
    RCLCPP_ERROR(this->get_logger(), "Unknown ground.observation '%s' (expected 'off', 'z' or 'z_roll_pitch'), using 'off'", ground_observation.c_str());
  }
  ground_config_.dofs_ = { false, false, true, true, true, false };
  ground_config_.robust_cost_ = lidar_config_.robust_cost_;
  ground_config_.effective_features_ = lidar_config_.effective_features_;
  double ground_max_normal_angle = 0.349;
  int ground_min_correspondences = static_cast<int>(ground_config_.min_used_);
  this->declare_parameter("ground.gain", ground_gain_);
  this->get_parameter("ground.gain", ground_gain_);
  this->declare_parameter("ground.iterations", ground_config_.iterations_);
  this->get_parameter("ground.iterations", ground_config_.iterations_);
  this->declare_parameter("ground.min_correspondences", ground_min_correspondences);
  this->get_parameter("ground.min_correspondences", ground_min_correspondences);
  this->declare_parameter("ground.max_correction_z", ground_config_.max_correction_z_);
  this->get_parameter("ground.max_correction_z", ground_config_.max_correction_z_);
  this->declare_parameter("ground.max_correction_tilt", ground_config_.max_correction_tilt_);
  this->get_parameter("ground.max_correction_tilt", ground_config_.max_correction_tilt_);
  this->declare_parameter("ground.max_normal_angle", ground_max_normal_angle);
  this->get_parameter("ground.max_normal_angle", ground_max_normal_angle);
  ground_config_.min_used_ = static_cast<size_t>(std::max(1, ground_min_correspondences));
  ground_config_.min_normal_z_ = static_cast<float>(std::cos(ground_max_normal_angle));
  ground_gain_ = std::clamp(ground_gain_, 0.0f, 1.0f);
  if (ground_observation_ != GroundObservation::OFF)
  {
    RCLCPP_INFO(this->get_logger(), "ground.observation: %s (gain %.2f, %d iterations, min %zu correspondences, max correction %.3f m / %.4f rad, normals within %.3f rad of vertical)", ground_observation.c_str(), ground_gain_,
                ground_config_.iterations_, ground_config_.min_used_, ground_config_.max_correction_z_, ground_config_.max_correction_tilt_, ground_max_normal_angle);
    if (ground_observation_ == GroundObservation::Z_ROLL_PITCH && pf_config_.motion_model_type_ == vineslam_core::MotionModelType::ODOMETRY_2D_IMU_ATTITUDE)
    {
      RCLCPP_WARN(this->get_logger(), "ground.observation z_roll_pitch with motion_model.type 2d_imu_attitude: roll/pitch are reset to the IMU attitude at every prediction, only z has a lasting effect");
    }
  }
  if (refinement_mode_ != RefinementMode::OFF)
  {
    RCLCPP_INFO(this->get_logger(), "refinement.mode: %s (%d iterations, max correction %.3f m / %.4f rad, degenerate above %.3f m)", refinement_mode.c_str(), refiner_config_.iterations_, refiner_config_.max_correction_xy_,
                refiner_config_.max_correction_yaw_, refiner_config_.degeneracy_max_std_);
  }

  // ========================================================================
  // TopologicalMap Parameters
  // ========================================================================
  this->declare_parameter("topological_map.folder", std::string(""));
  this->get_parameter("topological_map.folder", core_params_.topological_map_folder_);

  this->declare_parameter("topological_map.dimensions.x", 50.0);
  this->get_parameter("topological_map.dimensions.x", core_params_.topological_map_dim_x_);

  this->declare_parameter("topological_map.dimensions.y", 50.0);
  this->get_parameter("topological_map.dimensions.y", core_params_.topological_map_dim_y_);

  this->declare_parameter("topological_map.dimensions.square_size", 5.0);
  this->get_parameter("topological_map.dimensions.square_size", core_params_.topological_map_dim_square_size_);

  this->declare_parameter("grid_map.origin.z", 0.0);
  this->get_parameter("grid_map.origin.z", core_params_.gridmap_origin_z_);

  this->declare_parameter("grid_map.height", 10.0);
  this->get_parameter("grid_map.height", core_params_.gridmap_height_);

  this->declare_parameter("grid_map.resolution", 10.0);
  this->get_parameter("grid_map.resolution", core_params_.gridmap_resolution_);

  core_params_.topological_map_input_file_ = core_params_.topological_map_folder_ + "map.xml";
  core_params_.map_output_folder_ = core_params_.topological_map_folder_ + "output_map/";
  core_params_.grid_map_files_folder_ = core_params_.topological_map_folder_ + "nodes/";

  // ========================================================================
  // Feature Mapper Configuration (for online mapping)
  // ========================================================================
  this->declare_parameter("mapping.enable_mapping", false);
  this->get_parameter("mapping.enable_mapping", config_.enable_mapping_);

  // ========================================================================
  // Localiation-only mode Configuration
  // ========================================================================
  this->declare_parameter("localization.initialization_type", 0);
  this->get_parameter("localization.initialization_type", core_params_.initialization_type_);

  // Frame IDs
  RCLCPP_INFO(this->get_logger(), "world_frame_id: %s", core_params_.world_frame_id_.c_str());
  RCLCPP_INFO(this->get_logger(), "base_frame_id: %s", core_params_.base_frame_id_.c_str());
  RCLCPP_INFO(this->get_logger(), "imu_frame_id: %s", core_params_.imu_frame_id_.c_str());
  RCLCPP_INFO(this->get_logger(), "gps_frame_id: %s", core_params_.gps_frame_id_.c_str());

  // Particle Filter Configuration
  RCLCPP_INFO(this->get_logger(), "num_particles: %zu", pf_config_.num_particles_);
  RCLCPP_INFO(this->get_logger(), "min_translation_update: %f", pf_config_.min_translation_update_);
  RCLCPP_INFO(this->get_logger(), "min_rotation_update: %f", pf_config_.min_rotation_update_);

  // Motion Model Noise Parameters
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_xx: %f", pf_config_.motion_2d_config_.sigma_xx_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_yy: %f", pf_config_.motion_2d_config_.sigma_yy_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_zz: %f", pf_config_.motion_2d_config_.sigma_zz_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_xy: %f", pf_config_.motion_2d_config_.sigma_xy_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_yaw_yaw: %f", pf_config_.motion_2d_config_.sigma_yaw_yaw_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_yaw_trans: %f", pf_config_.motion_2d_config_.sigma_yaw_trans_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_roll: %f", pf_config_.motion_2d_config_.sigma_roll_);
  RCLCPP_INFO(this->get_logger(), "motion_model.sigma_pitch: %f", pf_config_.motion_2d_config_.sigma_pitch_);

  // GNSS Configuration
  RCLCPP_INFO(this->get_logger(), "gnss.datum_latitude: %f", gnss_config_.datum_latitude_);
  RCLCPP_INFO(this->get_logger(), "gnss.datum_longitude: %f", gnss_config_.datum_longitude_);
  RCLCPP_INFO(this->get_logger(), "gnss.datum_altitude: %f", gnss_config_.datum_altitude_);
  RCLCPP_INFO(this->get_logger(), "gnss.use_gnss: %s", gnss_config_.use_gnss_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "gnss.use_heading: %s", gnss_config_.use_heading_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "gnss.heading_offset: %f", gnss_config_.heading_offset_);

  // IMU Configuration
  RCLCPP_INFO(this->get_logger(), "imu.use_gyro: %s", imu_config_.use_gyro_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "imu.use_imu: %s", imu_config_.use_imu_ ? "true" : "false");

  // LiDAR Measurement Model Configuration
  RCLCPP_INFO(this->get_logger(), "lidar.use_lidar: %s", lidar_config_.use_lidar_ ? "true" : "false");
  lidar_config_.use_ground_plane_ = lidar_config_.use_lidar_;
  lidar_config_.use_corners_ = lidar_config_.use_lidar_;
  lidar_config_.use_planars_ = lidar_config_.use_lidar_;

  // Topological Map Parameters
  RCLCPP_INFO(this->get_logger(), "topological_map.folder: %s", core_params_.topological_map_folder_.c_str());
  RCLCPP_INFO(this->get_logger(), "topological_map.dimensions.x: %f", core_params_.topological_map_dim_x_);
  RCLCPP_INFO(this->get_logger(), "topological_map.dimensions.y: %f", core_params_.topological_map_dim_y_);
  RCLCPP_INFO(this->get_logger(), "topological_map.dimensions.square_size: %f", core_params_.topological_map_dim_square_size_);
  RCLCPP_INFO(this->get_logger(), "grid_map.origin.z: %f", core_params_.gridmap_origin_z_);
  RCLCPP_INFO(this->get_logger(), "grid_map.height: %f", core_params_.gridmap_height_);
  RCLCPP_INFO(this->get_logger(), "grid_map.resolution: %f", core_params_.gridmap_resolution_);

  // Derived paths
  RCLCPP_INFO(this->get_logger(), "topological_map.input_file: %s", core_params_.topological_map_input_file_.c_str());
  RCLCPP_INFO(this->get_logger(), "map.output_folder: %s", core_params_.map_output_folder_.c_str());
  RCLCPP_INFO(this->get_logger(), "grid_map.files_folder: %s", core_params_.grid_map_files_folder_.c_str());

  // Feature Mapper Configuration
  RCLCPP_INFO(this->get_logger(), "mapping.enable_mapping: %s", config_.enable_mapping_ ? "true" : "false");

  // Localization-only Mode Configuration
  RCLCPP_INFO(this->get_logger(), "localization.initialization_type: %d", core_params_.initialization_type_);
}

VineSLAMLocalization::~VineSLAMLocalization()
{
  waitForNodeWrites();

  if (map_ && config_.enable_mapping_)
  {
    if (rebuild_on_export_)
    {
      rebuildTopologicalMapFromKeyframes();
    }
    saveMapFiles();
    exportKeyframeMap();
  }
  else if (!config_.enable_mapping_)
  {
    if (!particle_filter_ || !initialized_)
    {
      RCLCPP_WARN(this->get_logger(), "Stopped before the particle filter was initialised: last pose not saved");
      return;
    }
    vineslam_core::Pose robot_pose = particle_filter_->getEstimatedPose();

    std::ofstream file;
    std::string path = core_params_.topological_map_folder_ + "/vineslam_last_pose.txt";
    file.open(path);
    file << robot_pose.x_ << "," << robot_pose.y_ << "," << robot_pose.z_ << "," << robot_pose.R_ << "," << robot_pose.P_ << "," << robot_pose.Y_ << ",\n";
    file.close();
  }
}

void VineSLAMLocalization::initializeTransforms()
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(this->get_logger(), "Transform system initialized");
}

void VineSLAMLocalization::initializeCore()
{
  try
  {
    // Initialize measurement models
    gnss_model_ = std::make_shared<vineslam_core::GNSSMeasurementModel>(gnss_config_);
    imu_model_ = std::make_shared<vineslam_core::IMUMeasurementModel>(imu_config_);

    // Load localization map if enabled
    loadTopologicalMap();

    // Initialize feature mapper if enabled
    if (config_.enable_mapping_)
    {
      initializeFeatureMapper();
    }

    RCLCPP_INFO(this->get_logger(), "Core components initialized");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to initialize core components: %s", e.what());
    throw;
  }
}

void VineSLAMLocalization::initializeRosInterface()
{
  // Subscribers
  corners_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/corners", config_.queue_size_, std::bind(&VineSLAMLocalization::cornersCallback, this, std::placeholders::_1));
  planars_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/planars", config_.queue_size_, std::bind(&VineSLAMLocalization::planarsCallback, this, std::placeholders::_1));
  planars_less_flat_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/planars_less_flat", config_.queue_size_, std::bind(&VineSLAMLocalization::planarsLessFlatCallback, this, std::placeholders::_1));
  if (scan_to_map_ && scan_to_map_features_ == ScanToMapFeatures::LEGO)
  {
    less_sharp_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/corners_less_sharp", config_.queue_size_, std::bind(&VineSLAMLocalization::lessSharpCallback, this, std::placeholders::_1));
    outliers_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/outliers", config_.queue_size_, std::bind(&VineSLAMLocalization::outliersCallback, this, std::placeholders::_1));
    less_flat_lego_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/less_flat_lego", config_.queue_size_, std::bind(&VineSLAMLocalization::lessFlatLegoCallback, this, std::placeholders::_1));
  }
  ground_plane_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("vineslam/features/ground_plane", config_.queue_size_, std::bind(&VineSLAMLocalization::groundPlaneCallback, this, std::placeholders::_1));
  imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>("imu/data", config_.queue_size_, std::bind(&VineSLAMLocalization::imuCallback, this, std::placeholders::_1));
  gps_subscriber_ = this->create_subscription<sensor_msgs::msg::NavSatFix>("gps/fix", config_.queue_size_, std::bind(&VineSLAMLocalization::gpsCallback, this, std::placeholders::_1));
  gps_heading_subscriber_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>("gps/heading", config_.queue_size_, std::bind(&VineSLAMLocalization::gpsHeadingCallback, this, std::placeholders::_1));
  odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>("odom", config_.queue_size_, std::bind(&VineSLAMLocalization::odomCallback, this, std::placeholders::_1));

  // Publishers
  pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("vineslam/localization/pose", config_.queue_size_);
  if (keyframes_enabled_)
  {
    keyframes_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("vineslam/keyframes", rclcpp::QoS(1).transient_local());
  }
  if (scan_to_map_)
  {
    scan_to_map_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("vineslam/scan_to_map/pose", config_.queue_size_);
    if (scan_to_map_publish_map_)
    {
      scan_to_map_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/scan_to_map/map", rclcpp::QoS(1).transient_local());
      scan_to_map_global_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/scan_to_map/map_global", rclcpp::QoS(1).transient_local());
    }
  }
  if (backend_shadow_)
  {
    graph_markers_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("vineslam/graph/markers", rclcpp::QoS(1).transient_local());
    graph_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("vineslam/graph/path", rclcpp::QoS(1).transient_local());
    graph_pf_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("vineslam/graph/pf_path", rclcpp::QoS(1).transient_local());
  }
  particles_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("vineslam/localization/particles", config_.queue_size_);
  path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("vineslam/path", config_.queue_size_);
  gps_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("vineslam/input/gps", config_.queue_size_);
  odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("vineslam/input/odom", config_.queue_size_);
  stats_publisher_ = this->create_publisher<std_msgs::msg::String>("vineslam/localization/stats", config_.queue_size_);
  corners_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/mapping/corners", config_.queue_size_);
  planars_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/mapping/planars", config_.queue_size_);
  ground_map_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vineslam/mapping/ground", config_.queue_size_);
  topological_map_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("vineslam/mapping/topological", config_.queue_size_);
  vineslam_state_publisher_ = this->create_publisher<std_msgs::msg::String>("vineslam/localization/current_state", config_.queue_size_);
  correspondences_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("vineslam/localization/correspondences", config_.queue_size_);
  attitude_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("vineslam/imu/attitude", config_.queue_size_);

  // Mapping statistics publisher
  if (config_.enable_mapping_)
  {
    // Timer for periodic mapping stats
    mapping_stats_publisher_ = this->create_publisher<std_msgs::msg::String>("vineslam/mapping/stats", config_.queue_size_);
    mapping_stats_timer_ = this->create_wall_timer(std::chrono::seconds(5), std::bind(&VineSLAMLocalization::publishMappingStats, this));
  }

  // Timer for periodic map visualization
  map_publish_timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() { publishMaps(this->now()); });

  RCLCPP_INFO(this->get_logger(), "ROS interface initialized");
}

void VineSLAMLocalization::loadTopologicalMap()
{
  try
  {
    RCLCPP_INFO(this->get_logger(), "Loading localization map from: %s", core_params_.topological_map_input_file_.c_str());

    map_ = std::make_unique<vineslam_core::TopologicalMap>(core_params_);

    if (config_.enable_mapping_)
    {
      createTopologicalMap();

      // Allocate memory for the localization and mapping interface structure
      map_interface_ = std::make_unique<vineslam_core::LocalizationMappingInterface>(map_->graph_vertexes_.size());

      // Initialize topological time. NOTE: This could take some time
      RCLCPP_INFO(this->get_logger(), "Initializing topologicalm map");
      map_->polar2Enu(geodetic_converter_.get());
      map_->init(0.0, map_interface_.get(), false);
      map_->init_function_called_ = true;
      RCLCPP_INFO(this->get_logger(), "DONE! Topological map is ready");
    }
    else
    {
      // Load topological map
      vineslam_core::TopologicalMapParser topological_map_parser(core_params_);
      topological_map_parser.parseFile(map_.get());
      map_->active_nodes_ref_.resize(map_->graph_vertexes_.size());

      // Allocate memory for the localization and mapping interface structure
      map_interface_ = std::make_unique<vineslam_core::LocalizationMappingInterface>(map_->graph_vertexes_.size());

      // Initialize topological map
      map_->polar2Enu(geodetic_converter_.get());
      map_->init(0.0, map_interface_.get(), true);
      map_->init_function_called_ = true;

      // Get indexes of nodes saved into files
      std::ifstream infile(core_params_.grid_map_files_folder_ + "saved_nodes.txt");
      uint32_t idx;
      std::vector<uint32_t> idxs;
      while (infile >> idx)
      {
        idxs.push_back(idx);
      }
      for (const auto& node : map_->graph_vertexes_)
      {
        int idx = map_->map_[node].index_;
        if (std::find(idxs.begin(), idxs.end(), idx) != idxs.end())
        {
          map_->map_[node].has_file_ = true;
        }
      }
    }

    // Initialize LiDAR measurement model
    if (map_)
    {
      lidar_model_ = std::make_shared<vineslam_core::LiDARMeasurementModel>(lidar_config_, map_.get());
      if (refinement_mode_ != RefinementMode::OFF)
      {
        pose_refiner_ = std::make_unique<vineslam_core::PoseRefiner>(refiner_config_, lidar_config_.correspondences_);
      }
      if (ground_observation_ != GroundObservation::OFF)
      {
        ground_estimator_ = std::make_unique<vineslam_core::PoseRefiner>(ground_config_, lidar_config_.correspondences_);
      }
      RCLCPP_INFO(this->get_logger(), "LiDAR measurement model initialized (GPU: %s, Simple weights: %s)", lidar_config_.use_gpu_ ? "ON" : "OFF", lidar_config_.use_simple_weights_ ? "ON" : "OFF");
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to load map, LiDAR localization disabled");
      lidar_config_.use_lidar_ = false;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error loading localization map: %s", e.what());
    lidar_config_.use_lidar_ = false;
  }
}

void VineSLAMLocalization::createTopologicalMap()
{
  double orig_x, orig_y;
  std::string datum_utm_zone;
  vineslam_core::Geodetic::polar2utm(gnss_config_.datum_latitude_, gnss_config_.datum_longitude_, orig_x, orig_y, datum_utm_zone);

  std::vector<vineslam_core::Node> vertexes;
  int i = 0;
  for (float xx = -core_params_.topological_map_dim_x_ / 2.; xx < core_params_.topological_map_dim_x_ / 2.;)
  {
    for (float yy = -core_params_.topological_map_dim_y_ / 2.; yy < core_params_.topological_map_dim_y_ / 2.;)
    {
      // Find square vertexes
      double square_lat1, square_lon1;
      double x1 = orig_x + (xx + 0.);
      double y1 = orig_y - (yy + 0.);
      vineslam_core::Geodetic::utm2polar(x1, y1, datum_utm_zone, square_lat1, square_lon1);

      double square_lat2, square_lon2;
      double x2 = orig_x + (xx + 0.);
      double y2 = orig_y - (yy + core_params_.topological_map_dim_square_size_);
      vineslam_core::Geodetic::utm2polar(x2, y2, datum_utm_zone, square_lat2, square_lon2);

      double square_lat3, square_lon3;
      double x3 = orig_x + (xx + core_params_.topological_map_dim_square_size_);
      double y3 = orig_y - (yy + core_params_.topological_map_dim_square_size_);
      vineslam_core::Geodetic::utm2polar(x3, y3, datum_utm_zone, square_lat3, square_lon3);

      double square_lat4, square_lon4;
      double x4 = orig_x + (xx + core_params_.topological_map_dim_square_size_);
      double y4 = orig_y - (yy + 0.);
      vineslam_core::Geodetic::utm2polar(x4, y4, datum_utm_zone, square_lat4, square_lon4);

      double center_lat, center_lon;
      double x5 = orig_x + (xx + core_params_.topological_map_dim_square_size_ / 2.);
      double y5 = orig_y - (yy + core_params_.topological_map_dim_square_size_ / 2.);
      vineslam_core::Geodetic::utm2polar(x5, y5, datum_utm_zone, center_lat, center_lon);

      vineslam_core::Node v;
      v.aligned_rectangle_.resize(2);
      v.rectangle_.resize(4);
      v.index_ = i++;
      v.center_.x_ = x1 + core_params_.topological_map_dim_square_size_ / 2.;
      v.center_.y_ = y1 + core_params_.topological_map_dim_square_size_ / 2.;
      v.center_.lat_ = center_lat;
      v.center_.lon_ = center_lon;
      v.aligned_rectangle_[0].x_ = 0;
      v.aligned_rectangle_[0].y_ = 0;
      v.aligned_rectangle_[1].x_ = 0;
      v.aligned_rectangle_[1].y_ = 0;
      v.aligned_rectangle_[0].lat_ = 0;
      v.aligned_rectangle_[0].lon_ = 0;
      v.aligned_rectangle_[1].lat_ = 0;
      v.aligned_rectangle_[1].lon_ = 0;
      v.rectangle_[0].x_ = 0;
      v.rectangle_[0].y_ = 0;
      v.rectangle_[1].x_ = 0;
      v.rectangle_[1].y_ = 0;
      v.rectangle_[2].x_ = 0;
      v.rectangle_[2].y_ = 0;
      v.rectangle_[3].x_ = 0;
      v.rectangle_[3].y_ = 0;
      v.rectangle_[0].lat_ = square_lat1;
      v.rectangle_[0].lon_ = square_lon1;
      v.rectangle_[1].lat_ = square_lat2;
      v.rectangle_[1].lon_ = square_lon2;
      v.rectangle_[2].lat_ = square_lat3;
      v.rectangle_[2].lon_ = square_lon3;
      v.rectangle_[3].lat_ = square_lat4;
      v.rectangle_[3].lon_ = square_lon4;
      v.rectangle_orientation_ = 0.;

      vertexes.push_back(v);

      yy += core_params_.topological_map_dim_square_size_;
    }
    xx += core_params_.topological_map_dim_square_size_;
  }

  // Insert vertexes into the graph
  for (const auto& v : vertexes)
  {
    vineslam_core::vertex_t u = boost::add_vertex(v, map_->map_);
    map_->graph_vertexes_.push_back(u);
  }
  map_->active_nodes_ref_.resize(map_->graph_vertexes_.size());

  // Create directories for map saving
  std::experimental::filesystem::create_directories(core_params_.grid_map_files_folder_);
  std::experimental::filesystem::create_directories(core_params_.map_output_folder_);

  // Write topological map to file
  vineslam_core::TopologicalMapWriter topological_map_writer(core_params_);
  topological_map_writer.write(core_params_, map_.get());
}

void VineSLAMLocalization::saveMapFiles()
{
  std::time_t timestamp = std::time(nullptr);

  // ----------------------------------------------------
  // ------ Export maps on xml file format
  // ----------------------------------------------------
  // Nodes
  for (size_t i = 0; i < map_->graph_vertexes_.size(); i++)
  {
    if (map_->map_[map_->graph_vertexes_[i]].grid_map_ != nullptr)
    {
      vineslam_core::Parameters gridmap_params = core_params_;
      gridmap_params.gridmap_width_ = map_->map_[map_->graph_vertexes_[i]].grid_map_->width_;
      gridmap_params.gridmap_lenght_ = map_->map_[map_->graph_vertexes_[i]].grid_map_->lenght_;
      gridmap_params.gridmap_origin_x_ = map_->map_[map_->graph_vertexes_[i]].grid_map_->origin_.x_;
      gridmap_params.gridmap_origin_y_ = map_->map_[map_->graph_vertexes_[i]].grid_map_->origin_.y_;
      vineslam_core::OccupancyMapWriter mw(gridmap_params, map_->map_[map_->graph_vertexes_[i]].index_);
      mw.writeToFile(map_->map_[map_->graph_vertexes_[i]].grid_map_, gridmap_params);

      if (std::find(map_->saved_nodes_.begin(), map_->saved_nodes_.end(), map_->map_[map_->graph_vertexes_[i]].index_) == map_->saved_nodes_.end())
      {
        map_->saved_nodes_.push_back(map_->map_[map_->graph_vertexes_[i]].index_);
      }
    }
  }

  // Planes
  vineslam_core::Parameters gridmap_params;
  vineslam_core::OccupancyMap grid_map_for_planes(gridmap_params, vineslam_core::Pose(0, 0, 0, 0, 0, 0), 0, 0, 0);
  grid_map_for_planes.planes_ = map_->planes_;
  vineslam_core::OccupancyMapWriter mw(gridmap_params, core_params_.grid_map_files_folder_ + "planes.xml");
  mw.writeToFile(&grid_map_for_planes, gridmap_params);

  // ----------------------------------------------------
  // ------ Export map information to xml file
  // ----------------------------------------------------
  std::ofstream xmlfile;
  xmlfile.open(core_params_.map_output_folder_ + "info_" + std::to_string(timestamp) + ".xml");

  // -- XML header
  xmlfile << HEADER << ENDL << ENDL;

  // -- Grid map details
  xmlfile << mw.open(INFO) << ENDL;
  xmlfile << TAB << mw.open(DATUM) << ENDL;
  xmlfile << TAB << TAB << mw.open(LATITUDE) << core_params_.map_datum_lat_ << mw.close(LATITUDE) << ENDL;
  xmlfile << TAB << TAB << mw.open(LONGITUDE) << core_params_.map_datum_long_ << mw.close(LONGITUDE) << ENDL;
  xmlfile << TAB << TAB << mw.open(ALTITUDE) << core_params_.map_datum_alt_ << mw.close(ALTITUDE) << ENDL;
  xmlfile << TAB << mw.close(DATUM) << ENDL;
  xmlfile << TAB << mw.open(ORIGIN) << ENDL;
  xmlfile << TAB << TAB << mw.open(Z_COORDINATE) << core_params_.gridmap_origin_z_ << mw.close(Z_COORDINATE) << ENDL;
  xmlfile << TAB << mw.close(ORIGIN) << ENDL;
  xmlfile << TAB << mw.open(HEIGHT) << core_params_.gridmap_height_ << mw.close(HEIGHT) << ENDL;
  xmlfile << TAB << mw.open(RESOLUTION) << core_params_.gridmap_resolution_ << mw.close(RESOLUTION) << ENDL;
  xmlfile << mw.close(INFO) << ENDL << ENDL;
  xmlfile.close();

  // ----------------------------------------------------
  // ------ Export saved nodes to a txt file
  // ----------------------------------------------------
  std::ofstream txtfile;
  txtfile.open(core_params_.grid_map_files_folder_ + "saved_nodes.txt");
  for (const auto& idx : map_->saved_nodes_)
  {
    txtfile << idx << std::endl;
  }
  txtfile.close();

  // ----------------------------------------------------
  // ------ Export point cloud map to ply
  // ----------------------------------------------------
  auto cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
  for (const auto& node : map_->saved_nodes_)
  {
    map_->map_[node].has_file_ = true;
    map_->allocateNodeMapFromFile(node);
    map_->active_nodes_vertexes_.push_back(node);
  }

  std::vector<vineslam_core::Planar> all_planars = map_->getPlanars();
  for (const auto& p : all_planars)
  {
    pcl::PointXYZ pt;
    pt.x = p.pos_.x_;
    pt.y = p.pos_.y_;
    pt.z = p.pos_.z_;

    cloud->push_back(pt);
  }

  // Save current cloud to file
  std::string ply_path = core_params_.topological_map_folder_ + "/output_map/map_vineslam.ply";
  pcl::io::savePLYFile(ply_path, *cloud);
}

void VineSLAMLocalization::initializeFeatureMapper()
{
  try
  {
    // Create global map for mapping
    if (map_)
    {
      feature_mapper_ = std::make_unique<vineslam_core::FeatureMapper>(mapper_config_);
      RCLCPP_INFO(this->get_logger(), "Feature mapper initialized (Corner threshold: %.3f, Planar threshold: %.3f)", mapper_config_.corner_correspondence_threshold_, mapper_config_.planar_correspondence_threshold_);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to create global map, feature mapping disabled");
      config_.enable_mapping_ = false;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error initializing feature mapper: %s", e.what());
    config_.enable_mapping_ = false;
  }
}

// ============================================================================
// SENSOR CALLBACKS
// ============================================================================

void VineSLAMLocalization::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  updateAttitude(*msg);

  // Extract roll and pitch from quaternion
  tf2::Quaternion quat;
  tf2::fromMsg(msg->orientation, quat);

  double roll, pitch, yaw;
  tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

  if (!initialized_)
  {
    first_imu_roll_ = roll;
    first_imu_pitch_ = pitch;
    return;
  }

  // Transform IMU msg
  sensor_msgs::msg::Imu imu_msg_enu = *msg;
  transformIMUNedToEnu(imu_msg_enu);

  // Extract angular velocities from gyro
  float wx = static_cast<float>(imu_msg_enu.angular_velocity.x);
  float wy = static_cast<float>(imu_msg_enu.angular_velocity.y);
  float wz = static_cast<float>(imu_msg_enu.angular_velocity.z);
  if (gyro_bias_correction_ && has_base_yaw_rate_)
  {
    // Yaw rate rotated to base_link with the IMU TF and with the estimated bias removed
    wz = static_cast<float>(base_yaw_rate_);
  }

  if (!has_last_imu_)
  {
    last_imu_time_ = rclcpp::Time(imu_msg_enu.header.stamp);
    has_last_imu_ = true;
  }
  else
  {
    rclcpp::Time current_imu_time(imu_msg_enu.header.stamp);
    double dt_imu = (current_imu_time - last_imu_time_).seconds();

    // Integrate every plausible gap: a dropped IMU message (e.g. CPU overload) must not discard
    // the rotation that happened meanwhile (v2 discarded every dt >= 0.1 s)
    if (dt_imu > 0.0 && dt_imu <= imu_max_gap_)
    {
      if (imu_period_samples_ >= 50 && dt_imu > 2.5 * expected_imu_period_)
      {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "IMU messages missing (gap %.3f s, expected ~%.3f s): integrating the gap with the latest rate", dt_imu, expected_imu_period_);
      }
      float roll_increment = wx * static_cast<float>(dt_imu);
      float pitch_increment = wy * static_cast<float>(dt_imu);
      float yaw_increment = wz * static_cast<float>(dt_imu);
      accumulated_gyro_roll_ += roll_increment;
      accumulated_gyro_pitch_ += pitch_increment;
      accumulated_gyro_yaw_ += yaw_increment;
      // Nominal IMU period (for the warning above): mean of the first samples, then only gaps close
      // to it, so that dropped messages do not inflate it
      if (imu_period_samples_ < 50)
      {
        ++imu_period_samples_;
        expected_imu_period_ += (dt_imu - expected_imu_period_) / static_cast<double>(imu_period_samples_);
      }
      else if (dt_imu < 1.5 * expected_imu_period_)
      {
        expected_imu_period_ += 0.01 * (dt_imu - expected_imu_period_);
      }
    }
    else
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "IMU dt %.3f s not integrated (outside (0, %.2f] s): yaw from the gyro loses this interval", dt_imu, imu_max_gap_);
    }

    last_imu_time_ = current_imu_time;
  }

  // Create and set IMU measurement
  vineslam_core::IMUMeasurement imu_measurement(static_cast<float>(0), static_cast<float>(-(pitch - imu_config_.offset_pitch_)), imu_msg_enu.header.stamp.sec + imu_msg_enu.header.stamp.nanosec * 1e-9);
  imu_model_->setMeasurement(imu_measurement);
  has_new_imu_data_ = true;
}

void VineSLAMLocalization::updateAttitude(const sensor_msgs::msg::Imu& msg)
{
  if (!has_imu_to_base_)
  {
    try
    {
      geometry_msgs::msg::TransformStamped tf = tf_buffer_->lookupTransform(core_params_.base_frame_id_, msg.header.frame_id, tf2::TimePointZero);
      tf2::Quaternion q;
      tf2::fromMsg(tf.transform.rotation, q);
      tf2::Matrix3x3 m(q);
      for (int i = 0; i < 3; ++i)
      {
        for (int j = 0; j < 3; ++j)
        {
          imu_to_base_(i, j) = m[i][j];
        }
      }
      has_imu_to_base_ = true;
      RCLCPP_INFO(this->get_logger(), "IMU mounting %s -> %s obtained from TF", msg.header.frame_id.c_str(), core_params_.base_frame_id_.c_str());
    }
    catch (const tf2::TransformException& e)
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Attitude estimation disabled: no TF %s -> %s (%s)", msg.header.frame_id.c_str(), core_params_.base_frame_id_.c_str(), e.what());
      return;
    }
  }

  const Eigen::Vector3d gyro = imu_to_base_ * Eigen::Vector3d(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
  const Eigen::Vector3d accel = imu_to_base_ * Eigen::Vector3d(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
  Eigen::Vector3d kinematic_accel = Eigen::Vector3d::Zero();
  if (attitude_compensate_centripetal_)
  {
    kinematic_accel.y() = last_odom_linear_vel_ * last_odom_angular_vel_;
  }

  // Stationary per wheel odometry (used to learn the gyro bias)
  const bool stationary = !init_odom_ && std::abs(last_odom_linear_vel_) < 0.01 && std::abs(last_odom_angular_vel_) < 0.01;

  const double timestamp = rclcpp::Time(msg.header.stamp).seconds();
  const size_t bias_samples_before = attitude_estimator_.gyroBiasSamples();
  attitude_estimator_.update(timestamp, gyro, accel, kinematic_accel, stationary);

  // Bias-corrected yaw rate in base_link, for the motion model (imu.gyro_bias_correction)
  base_yaw_rate_ = gyro.z() - attitude_estimator_.gyroBias().z();
  has_base_yaw_rate_ = true;

  if (attitude_config_.estimate_gyro_bias_ && bias_samples_before < 20 && attitude_estimator_.gyroBiasSamples() >= 20)
  {
    const Eigen::Vector3d& b = attitude_estimator_.gyroBias();
    RCLCPP_INFO(this->get_logger(), "Gyro bias learned while stationary (base_link): [%.5f, %.5f, %.5f] rad/s", b.x(), b.y(), b.z());
  }

  geometry_msgs::msg::Vector3Stamped attitude_msg;
  attitude_msg.header.stamp = msg.header.stamp;
  attitude_msg.header.frame_id = core_params_.base_frame_id_;
  attitude_msg.vector.x = attitude_estimator_.roll();
  attitude_msg.vector.y = attitude_estimator_.pitch();
  attitude_msg.vector.z = 0.0;
  attitude_publisher_->publish(attitude_msg);
}

void VineSLAMLocalization::releaseNodesInBackground(const std::vector<vineslam_core::vertex_t>& nodes_to_delete)
{
  // Collect finished writes, reporting failures
  for (auto it = node_write_tasks_.begin(); it != node_write_tasks_.end();)
  {
    if (it->wait_for(std::chrono::seconds(0)) != std::future_status::ready)
    {
      ++it;
      continue;
    }
    try
    {
      it->get();
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to write topological map node to file: %s", e.what());
    }
    it = node_write_tasks_.erase(it);
  }

  if (nodes_to_delete.empty())
  {
    return;
  }

  // Detach on this thread (the map stops referencing these node maps), write/free on a worker
  auto detached = std::make_shared<std::vector<vineslam_core::TopologicalMap::DetachedNodeMap>>(map_->detachNodes(nodes_to_delete, true));
  if (detached->empty())
  {
    return;
  }
  vineslam_core::TopologicalMap* map = map_.get();
  node_write_tasks_.push_back(std::async(std::launch::async, [map, detached]() { map->writeAndReleaseNodes(*detached); }));
}

void VineSLAMLocalization::waitForNodeWrites()
{
  for (auto& task : node_write_tasks_)
  {
    try
    {
      task.get();
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to write topological map node to file: %s", e.what());
    }
  }
  node_write_tasks_.clear();
}

void VineSLAMLocalization::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  if (!gnss_config_.use_gnss_ || init_odom_)
  {
    return;
  }

  if (!has_new_gnss_heading_data_ && gnss_config_.use_heading_)
  {
    RCLCPP_DEBUG(this->get_logger(), "Waiting for GNSS heading data");
    return;
  }

  try
  {
    // Convert geodetic coordinates to local NED frame
    double e, n, d;
    geodetic_converter_->geodetic2ned(msg->latitude, msg->longitude, msg->altitude, n, e, d);

    // Establish GNSS origin on first valid message
    if (!has_gnss_origin_)
    {
      double yaw = heading_data_;
      if (gnss_init_from_track_)
      {
        // Initial yaw from the GNSS track over a straight stretch, so that the map frame is the ENU
        // frame of the datum. Straightness from the fixes themselves (the wheel odometry yaw of
        // several robots is unreliable); forward or reversing from the odometry translation
        const Eigen::Vector3d enu(e, n, -d);
        if (!track_ref_set_)
        {
          track_ref_enu_ = enu;
          track_ref_odom_ = last_odom_pose_;
          track_fixes_.assign(1, enu.head<2>());
          track_ref_set_ = true;
          return;
        }
        track_fixes_.push_back(enu.head<2>());
        const Eigen::Vector3d dp = enu - track_ref_enu_;
        const double length = std::hypot(dp.x(), dp.y());
        if (length < gnss_init_track_distance_)
        {
          return;
        }
        const Eigen::Vector2d chord = dp.head<2>() / length;
        double deviation = 0.0;
        for (const auto& f : track_fixes_)
        {
          const Eigen::Vector2d rel = f - track_ref_enu_.head<2>();
          deviation = std::max(deviation, std::abs(rel.x() * chord.y() - rel.y() * chord.x()));
        }
        const double odom_forward = (last_odom_pose_.x_ - track_ref_odom_.x_) * std::cos(track_ref_odom_.Y_) + (last_odom_pose_.y_ - track_ref_odom_.y_) * std::sin(track_ref_odom_.Y_);
        if (deviation > gnss_init_track_max_deviation_)
        {
          // Not straight: start a new stretch here
          track_ref_enu_ = enu;
          track_ref_odom_ = last_odom_pose_;
          track_fixes_.assign(1, enu.head<2>());
          return;
        }
        yaw = std::atan2(dp.y(), dp.x()) + (odom_forward < 0.0 ? M_PI : 0.0);
        RCLCPP_INFO(this->get_logger(), "Initial heading from the GNSS track: %.1f deg (ENU) over %.2f m (%zu fixes within %.2f m of the chord), %s", yaw * 180.0 / M_PI, length, track_fixes_.size(), deviation,
                    odom_forward < 0.0 ? "reversing" : "forward");
      }
      init_gnss_pose_ = vineslam_core::Pose(static_cast<float>(e), static_cast<float>(n), static_cast<float>(-d), 0.0f, 0.0f, static_cast<float>(yaw));
      has_gnss_origin_ = true;

      if (config_.enable_mapping_)
      {
        initializeParticleFilterUsingGNSS();
      }
      return;
    }

    if (!initialized_)
    {
      return;
    }

    // Last fix for the pose graph (the map frame is the ENU frame of the datum when the PF was
    // initialised from GNSS)
    last_gnss_fix_.stamp_ = rclcpp::Time(msg->header.stamp).seconds();
    last_gnss_fix_.position_ = Eigen::Vector3d(e, n, -d);
    last_gnss_fix_.status_ = msg->status.status;
    last_gnss_fix_.sigma_xy_ = backend_gnss_sigma_xy_;
    if (msg->position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN && msg->position_covariance[0] > 0.0)
    {
      last_gnss_fix_.sigma_xy_ = std::sqrt(std::max(msg->position_covariance[0], msg->position_covariance[4]));
    }

    // Create GNSS pose in ENU frame
    vineslam_core::Pose gps_position_enu(static_cast<float>(e), static_cast<float>(n), static_cast<float>(-d), 0.0f, 0.0f, static_cast<float>(heading_data_));

    // Extract accuracy from message
    float accuracy = 1.0f;
    if (msg->position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN || msg->position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED)
    {
      accuracy = std::sqrt(std::max({ msg->position_covariance[0], msg->position_covariance[4], msg->position_covariance[8] }));
    }

    // Create GNSS measurement
    vineslam_core::GNSSMeasurement gnss_measurement;
    gnss_measurement.position_ = gps_position_enu;
    gnss_measurement.heading_ = heading_data_;
    gnss_measurement.accuracy_ = accuracy;
    gnss_measurement.valid_ = true;
    gnss_measurement.has_heading_ = gnss_config_.use_heading_;
    gnss_measurement.position_covariance_.x_ = accuracy;
    gnss_measurement.position_covariance_.y_ = accuracy;
    gnss_measurement.position_covariance_.z_ = accuracy * 2.0f;

    gnss_model_->setMeasurement(gnss_measurement);
    has_new_gnss_data_ = true;

    // Publish GNSS pose for visualization
    geometry_msgs::msg::PoseStamped gnss_pose;
    gnss_pose.pose = poseToGeometryMsg(gps_position_enu);
    gnss_pose.header.stamp = this->now();
    gnss_pose.header.frame_id = core_params_.world_frame_id_;
    gps_publisher_->publish(gnss_pose);

    has_new_gnss_heading_data_ = false;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error processing GPS data: %s", e.what());
  }
}

void VineSLAMLocalization::gpsHeadingCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg)
{
  double offset = gnss_config_.heading_offset_ * M_PI / 180.0;

  if (initial_heading_offset_ == -1.0)
  {
    initial_heading_offset_ = msg->vector.z * M_PI / 180.0 + offset;
  }

  has_new_gnss_heading_data_ = true;
  heading_data_ = msg->vector.z * M_PI / 180.0 + offset;
}

void VineSLAMLocalization::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  auto start_time = std::chrono::high_resolution_clock::now();

  last_odom_linear_vel_ = msg->twist.twist.linear.x;
  last_odom_angular_vel_ = msg->twist.twist.angular.z;

  // Initialize odometry origin on first message
  if (init_odom_)
  {
    init_odom_pose_ = odomMsgToPose(msg);
    init_odom_ = false;

    RCLCPP_INFO(this->get_logger(), "Odometry origin set: x=%.2f, y=%.2f, yaw=%.2f", init_odom_pose_.x_, init_odom_pose_.y_, init_odom_pose_.Y_);

    // If not using GNSS, initialize at odometry origin
    if (!gnss_config_.use_gnss_ && config_.enable_mapping_)
    {
      initializeParticleFilterAtOrigin();
    }
    return;
  }

  if (initialized_)
  {
    // Transform odometry to map frame
    vineslam_core::Pose current_odom_raw = odomMsgToPose(msg);
    vineslam_core::Pose current_odom = transformOdomToMapFrame(current_odom_raw);

    // Perform localization update
    performLocalizationUpdate(current_odom, msg->header.stamp);

    // Publish odom input tf
    nav_msgs::msg::Odometry odom_msg = poseToOdometryMsg(current_odom);
    odom_msg.header.stamp = this->now();
    odom_msg.header.frame_id = core_params_.world_frame_id_;
    odom_msg.child_frame_id = core_params_.base_frame_id_;
    odom_publisher_->publish(odom_msg);

    // Delete topological nodes far away to the robot
    std::vector<vineslam_core::vertex_t> nodes_to_delete;
    map_->deactivateNodes(particle_filter_->getEstimatedPose(), nodes_to_delete);
    releaseNodesInBackground(nodes_to_delete);
    manageKeyframeResidency(particle_filter_->getEstimatedPose());

    // Update and publish timing statistics
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    last_processing_time_ = duration.count() / 1000.0;
    if (config_.publish_stats_)
    {
      publishStats();
    }
  }
  else
  {
    // Save last odom pose for initialization purposes
    vineslam_core::Pose current_odom_raw = odomMsgToPose(msg);
    vineslam_core::Pose current_odom = transformOdomToMapFrame(current_odom_raw);
    last_odom_pose_ = current_odom;
  }

  // Publish VineSLAM state so that it can be used in the navigation stack
  publishLocalizationState();
}

// ============================================================================
// FEATURE CALLBACKS
// ============================================================================

void VineSLAMLocalization::cornersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (sync_features_)
  {
    std::vector<vineslam_core::Corner> corners;
    if (!pointCloudToCorners(msg, corners))
    {
      RCLCPP_WARN(this->get_logger(), "Failed to convert corners point cloud");
      return;
    }
    scan_assembler_.addCorners(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(corners));
    return;
  }
  if (!pointCloudToCorners(msg, latest_corners_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert corners point cloud");
    return;
  }
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
}

void VineSLAMLocalization::planarsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (planar_source_ != PlanarSource::FLAT)
  {
    return;  // the planars come from the less-flat topic
  }
  if (sync_features_)
  {
    std::vector<vineslam_core::Planar> planars;
    if (!pointCloudToPlanars(msg, planars))
    {
      RCLCPP_WARN(this->get_logger(), "Failed to convert planars point cloud");
      return;
    }
    scan_assembler_.addPlanars(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(planars));
    return;
  }
  if (!pointCloudToPlanars(msg, latest_planars_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars point cloud");
    return;
  }
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
}

void VineSLAMLocalization::lessSharpCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  std::vector<vineslam_core::Corner> less_sharp;
  if (!pointCloudToCorners(msg, less_sharp))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert corners_less_sharp point cloud");
    return;
  }
  scan_assembler_.addLessSharp(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(less_sharp));
}

void VineSLAMLocalization::outliersCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  vineslam_core::SemiPlane outliers;  // x, y, z only, as the ground points
  if (!pointCloudToGroundPlane(msg, outliers))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert outliers point cloud");
    return;
  }
  scan_assembler_.addOutliers(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(outliers.points_));
}

void VineSLAMLocalization::lessFlatLegoCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  std::vector<vineslam_core::Planar> less_flat;
  if (!pointCloudToPlanars(msg, less_flat))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert less_flat_lego point cloud");
    return;
  }
  scan_assembler_.addLessFlat(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(less_flat));
}

void VineSLAMLocalization::planarsLessFlatCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!pointCloudToPlanars(msg, latest_planars_less_flat_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert planars_less_flat point cloud");
    return;
  }
  if (planar_source_ == PlanarSource::LESS_FLAT)
  {
    // The planars of the filter and the map: one per voxel, so that the near points do not dominate
    std::vector<vineslam_core::Planar> planars = vineslam_core::voxelFilter(latest_planars_less_flat_, static_cast<float>(planar_voxel_size_), static_cast<size_t>(std::max(0, planar_max_points_)));
    planars_input_ = latest_planars_less_flat_.size();
    planars_kept_ = planars.size();
    if (sync_features_)
    {
      scan_assembler_.addPlanars(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(planars));
      return;
    }
    latest_planars_ = std::move(planars);
  }
  else if (sync_features_)
  {
    return;  // not used by the localization: does not trigger an update
  }
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
}

void VineSLAMLocalization::groundPlaneCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (sync_features_)
  {
    vineslam_core::SemiPlane ground;
    if (!pointCloudToGroundPlane(msg, ground))
    {
      RCLCPP_WARN(this->get_logger(), "Failed to convert ground plane point cloud");
      return;
    }
    scan_assembler_.addGround(rclcpp::Time(msg->header.stamp).nanoseconds(), std::move(ground));
    return;
  }
  if (!pointCloudToGroundPlane(msg, latest_ground_plane_))
  {
    RCLCPP_WARN(this->get_logger(), "Failed to convert ground plane point cloud");
    return;
  }
  has_lidar_features_ = true;
}

// ============================================================================
// PARTICLE FILTER INITIALIZATION
// ============================================================================

void VineSLAMLocalization::initializeParticleFilterAtOrigin()
{
  vineslam_core::Pose initial_pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  if (pf_config_.motion_model_type_ == vineslam_core::MotionModelType::ODOMETRY_2D_IMU_ATTITUDE && attitude_estimator_.isInitialized())
  {
    initial_pose.R_ = static_cast<float>(attitude_estimator_.roll());
    initial_pose.P_ = static_cast<float>(attitude_estimator_.pitch());
    RCLCPP_INFO(this->get_logger(), "Initial roll/pitch from IMU attitude: %.2f / %.2f deg", initial_pose.R_ * 180.0 / M_PI, initial_pose.P_ * 180.0 / M_PI);
  }

  particle_filter_ = std::make_unique<vineslam_core::ParticleFilter>(pf_config_);
  particle_filter_->initialize(initial_pose);

  last_odom_pose_ = initial_pose;
  initialized_ = true;

  RCLCPP_INFO(this->get_logger(), "Particle filter initialized at odometry origin [0, 0]");
}

void VineSLAMLocalization::initializeParticleFilterUsingGNSS()
{
  particle_filter_ = std::make_unique<vineslam_core::ParticleFilter>(pf_config_);
  particle_filter_->initialize(init_gnss_pose_);

  initialized_ = true;

  RCLCPP_INFO(this->get_logger(), "Particle filter initialized using GNSS [%.2f, %.2f, %.2f]", init_gnss_pose_.x_, init_gnss_pose_.y_, init_gnss_pose_.z_);
}

void VineSLAMLocalization::initializeParticleFilterFromFile(const std::string& path)
{
  vineslam_core::Pose initial_pose;
  std::ifstream file(path);
  if (file.is_open())
  {
    float n;
    int i = 0;
    char c;
    while (file >> n >> c && c == ',')
    {
      if (i == 0)
      {
        initial_pose.x_ = n;
      }
      else if (i == 1)
      {
        initial_pose.y_ = n;
      }
      else if (i == 2)
      {
        initial_pose.z_ = n;
      }
      else if (i == 3)
      {
        initial_pose.R_ = n;
      }
      else if (i == 4)
      {
        initial_pose.P_ = n;
      }
      else if (i == 5)
      {
        initial_pose.Y_ = n;
      }
      i++;
    }
    file.close();
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Initialization file not found");
  }

  particle_filter_ = std::make_unique<vineslam_core::ParticleFilter>(pf_config_);
  particle_filter_->initialize(initial_pose);
  initialized_ = true;

  RCLCPP_INFO(this->get_logger(), "Particle filter initialized using file [%.2f, %.2f, %.2f]", initial_pose.x_, initial_pose.y_, initial_pose.z_);
}

void VineSLAMLocalization::initializeLocalizationOnlyMode()
{
  if (core_params_.initialization_type_ == 0)  // interactive marker
  {
    initialized_ = false;
    setupInitializationMarker();
  }
  else if (core_params_.initialization_type_ == 1)  // vineslam last pose
  {
    initialized_ = false;
    std::string path = core_params_.topological_map_folder_ + "/vineslam_last_pose.txt";
    RCLCPP_INFO(this->get_logger(), "Path: %s", path.c_str());
    initializeParticleFilterFromFile(path);
  }
  else if (core_params_.initialization_type_ == 2)  // fixed pose
  {
    initialized_ = false;
    std::string path = core_params_.topological_map_folder_ + "/vineslam_fixed_pose.txt";
    RCLCPP_INFO(this->get_logger(), "Path: %s", path.c_str());
    initializeParticleFilterFromFile(path);
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Initialization type choosen is wrong. Valid values are 0, 1, or 2. Please fix this and reinitialize vineslam");
  }
}

// ============================================================================
// LOCALIZATION UPDATE
// ============================================================================

bool VineSLAMLocalization::maybeCreateKeyframe(const rclcpp::Time& timestamp, bool force)
{
  const vineslam_core::Pose pose = particle_filter_->getEstimatedPose();
  float cluster_mass = 1.0f;
  keyframe_clusters_->dominantClusterPose(particle_filter_->getParticlesRef(), cluster_mass);
  if (!force)
  {
    const vineslam_core::KeyframeDecision decision = keyframe_selector_->decide(pose, cluster_mass);
    if (decision == vineslam_core::KeyframeDecision::POSTPONED)
    {
      ++keyframes_postponed_;
    }
    if (decision != vineslam_core::KeyframeDecision::CREATE)
    {
      return false;
    }
  }
  vineslam_core::Keyframe keyframe;
  keyframe.stamp_ = timestamp.seconds();
  keyframe.pose_ = pose;
  keyframe.cluster_mass_ = cluster_mass;
  // The node holding the keyframe's scan: the topological node containing its pose (v3 S5)
  constexpr uint32_t OUTSIDE_MAP = 0xFFFFFFFFu;  // never released
  float node_x = pose.x_, node_y = pose.y_;
  keyframe.node_ = OUTSIDE_MAP;
  vineslam_core::vertex_t vertex;
  if (map_ && map_->getNode(vineslam_core::Point(pose.x_, pose.y_, pose.z_), vertex))
  {
    keyframe.node_ = map_->map_[vertex].index_;
    node_x = map_->map_[vertex].center_.x_;
    node_y = map_->map_[vertex].center_.y_;
  }
  else
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Keyframe at (%.1f, %.1f) outside the topological map: its scan stays in memory", pose.x_, pose.y_);
  }
  const vineslam_core::Pose spread = particle_filter_->getStats().pose_uncertainty_;
  keyframe.spread_xy_ = std::hypot(spread.x_, spread.y_);
  keyframe.spread_yaw_ = spread.Y_;
  const uint32_t node = keyframe.node_;
  const size_t id = keyframes_.add(std::move(keyframe));
  keyframe_selector_->accepted(pose);
  if (!keyframe_clouds_)
  {
    std::experimental::filesystem::create_directories(core_params_.grid_map_files_folder_);
    keyframe_clouds_ = std::make_unique<vineslam_core::KeyframeCloudStore>(core_params_.grid_map_files_folder_);
  }
  vineslam_core::KeyframeClouds clouds;
  clouds.id_ = id;
  if (scan_to_map_)
  {
    scanToMapClouds(clouds.lego_corners_, clouds.lego_surfaces_, clouds.lego_outliers_);
  }
  clouds.corners_ = latest_corners_;
  clouds.planars_ = latest_planars_;
  clouds.ground_ = latest_ground_plane_.points_;
  if (keyframe_clouds_->isOnFile(node) && !keyframe_clouds_->load(node))
  {
    waitForNodeWrites();  // released moments ago and still being written
    keyframe_clouds_->load(node);
  }
  if (!keyframe_clouds_->add(node, node_x, node_y, std::move(clouds)))
  {
    RCLCPP_ERROR(this->get_logger(), "Keyframe %zu: the scans of node %u could not be loaded from file, scan not stored", id, node);
  }
  if (scan_to_map_global_publisher_ && id % 30 == 0)
  {
    publishGlobalMap(timestamp);
  }

  if (backend_shadow_)
  {
    addKeyframeToGraph(timestamp);
  }

  if (keyframes_publisher_)
  {
    geometry_msgs::msg::PoseArray msg;
    msg.header.stamp = timestamp;
    msg.header.frame_id = core_params_.world_frame_id_;
    msg.poses.reserve(keyframes_.size());
    for (const auto& k : keyframes_.all())
    {
      geometry_msgs::msg::Pose p;
      p.position.x = k.pose_.x_;
      p.position.y = k.pose_.y_;
      p.position.z = k.pose_.z_;
      tf2::Quaternion q;
      q.setRPY(k.pose_.R_, k.pose_.P_, k.pose_.Y_);
      p.orientation = tf2::toMsg(q);
      msg.poses.push_back(p);
    }
    keyframes_publisher_->publish(msg);
  }
  return true;
}

void VineSLAMLocalization::addKeyframeToGraph(const rclcpp::Time& timestamp)
{
#ifdef VINESLAM_WITH_GTSAM
  const vineslam_core::Keyframe& keyframe = keyframes_.back();
  pose_graph_->addKeyframe(keyframe.id_, keyframe.pose_);
  // Gravity factor from the PF roll/pitch at the keyframe (IMU attitude refined by the LiDAR): the raw
  // IMU attitude differs from it by its mounting error (~0.2 deg on greenhouse dataset), which tilts the
  // relative translations of the chain (z drift) and leaks into yaw
  pose_graph_->addAttitude(keyframe.id_, keyframe.pose_.R_, keyframe.pose_.P_);
  if (backend_use_gnss_ && last_gnss_fix_.stamp_ > 0.0 && std::abs(last_gnss_fix_.stamp_ - timestamp.seconds()) <= backend_gnss_max_age_ && last_gnss_fix_.status_ >= backend_gnss_min_status_)
  {
    pose_graph_->addGnss(keyframe.id_, last_gnss_fix_.position_, std::max(last_gnss_fix_.sigma_xy_, backend_gnss_sigma_xy_min_), backend_gnss_sigma_z_);
  }
  const bool loop_closed = loop_enabled_ && scan_to_map_ && tryLoopClosure(timestamp);
  pose_graph_->update();
  if (loop_closed)
  {
    for (int k = 0; k < 4; ++k)  // LeGO-LOAM: a few more iterations after a loop closure
    {
      pose_graph_->update();
    }
  }

  // Re-anchoring (mapping.backend pose_graph): the particles follow the optimised pose of this
  // keyframe, capped per keyframe so that the published pose does not jump (the rest follows at
  // the next keyframes); the next PF edge starts from the re-anchored pose
  if (backend_feedback_)
  {
    const vineslam_core::Pose optimised = pose_graph_->estimate(keyframe.id_);
    const vineslam_core::Pose& pf = keyframe.pose_;
    double dx = optimised.x_ - pf.x_, dy = optimised.y_ - pf.y_, dz = optimised.z_ - pf.z_;
    double dyaw = std::remainder(optimised.Y_ - pf.Y_, 2.0 * M_PI);
    // After a loop closure the whole correction is applied at once (LeGO-LOAM jumps to the corrected pose)
    const double f = loop_closed ? 1.0 : std::min({ 1.0, backend_max_correction_xy_ / std::max(1e-9, std::hypot(dx, dy)), backend_max_correction_yaw_ / std::max(1e-9, std::abs(dyaw)) });
    if (loop_closed)
    {
      loop_last_correction_ = std::hypot(dx, dy);
    }
    backend_corrections_limited_ += f < 1.0 ? 1 : 0;
    dx *= f;
    dy *= f;
    dz *= f;
    dyaw *= f;
    particle_filter_->applyRigidCorrection(pf, static_cast<float>(dx), static_cast<float>(dy), static_cast<float>(dz), static_cast<float>(dyaw));
    vineslam_core::Pose reference = pf;
    reference.x_ += static_cast<float>(dx);
    reference.y_ += static_cast<float>(dy);
    reference.z_ += static_cast<float>(dz);
    reference.Y_ = static_cast<float>(std::remainder(pf.Y_ + dyaw, 2.0 * M_PI));
    pose_graph_->setEdgeReference(reference);
    ++backend_corrections_;
    backend_last_correction_xy_ = std::hypot(dx, dy);
    backend_last_correction_yaw_ = dyaw;
  }
  // The maps use the optimised keyframe poses (v3 S5): the local map is rebuilt with them
  if (backend_feedback_)
  {
    const std::vector<vineslam_core::Pose> estimates = pose_graph_->estimates();
    for (size_t k = 0; k < estimates.size() && k < keyframes_.size(); ++k)
    {
      keyframes_.setMapPose(k, estimates[k]);
    }
    scan_to_map_map_dirty_ = true;
    if (loop_closed && rebuild_after_loop_ && loop_last_correction_ > 0.1)  // local loops move it by centimetres
    {
      rebuildActiveTopologicalNodes();  // the filter's map around the robot at the corrected poses
    }
    if (loop_closed && scan_to_map_global_publisher_)
    {
      publishGlobalMap(timestamp);  // the whole map at the corrected poses
    }
  }

  publishGraph(timestamp);
#else
  (void)timestamp;
#endif
}

bool VineSLAMLocalization::tryLoopClosure(const rclcpp::Time& timestamp)
{
#ifdef VINESLAM_WITH_GTSAM
  if (!keyframe_clouds_ || keyframes_.size() < 2 || (loop_last_attempt_ >= 0.0 && timestamp.seconds() - loop_last_attempt_ < loop_min_interval_))
  {
    return false;
  }
  const vineslam_core::Keyframe& latest = keyframes_.back();
  const vineslam_core::KeyframeClouds* scan = keyframe_clouds_->find(latest.node_, latest.id_);
  if (!scan)
  {
    return false;
  }
  // Candidate (LeGO-LOAM): the closest keyframe within the search radius, old enough
  size_t candidate = latest.id_;
  double best = loop_search_radius_;
  for (const auto& k : keyframes_.all())
  {
    if (latest.stamp_ - k.stamp_ < loop_min_time_gap_)
    {
      break;  // keyframes are in time order
    }
    const double d = std::sqrt(std::pow(k.map_pose_.x_ - latest.map_pose_.x_, 2.0) + std::pow(k.map_pose_.y_ - latest.map_pose_.y_, 2.0) + std::pow(k.map_pose_.z_ - latest.map_pose_.z_, 2.0));
    if (d < best)
    {
      best = d;
      candidate = k.id_;
    }
  }
  if (candidate == latest.id_)
  {
    return false;
  }
  loop_last_attempt_ = timestamp.seconds();
  ++loop_attempts_;

  // History submap (LeGO-LOAM): corners and surfaces (no outliers) of the candidate +- the history
  // keyframes at their current poses, voxel 0.4 m; the newest keyframe's corners and surfaces
  std::vector<Eigen::Vector3f> history;
  const size_t first = candidate > static_cast<size_t>(loop_history_keyframes_) ? candidate - static_cast<size_t>(loop_history_keyframes_) : 0;
  const size_t last = std::min(keyframes_.size() - 2, candidate + static_cast<size_t>(loop_history_keyframes_));
  std::vector<vineslam_core::KeyframeLocalMap::Source> sources;
  for (size_t k = first; k <= last; ++k)
  {
    const vineslam_core::Keyframe& kf = keyframes_.at(k);
    const vineslam_core::KeyframeClouds* c = keyframe_clouds_->find(kf.node_, k);
    if (!c)
    {
      continue;
    }
    const Eigen::Isometry3f T = toIsometry(kf.map_pose_);
    for (const auto& p : c->lego_corners_)
    {
      history.push_back(T * p);
    }
    for (const auto& p : c->lego_surfaces_)
    {
      history.push_back(T * p);
    }
    sources.push_back({ T, &c->lego_corners_, &c->lego_surfaces_, nullptr });
  }
  vineslam_core::KdTree3 target;
  target.build(vineslam_core::voxelCentroids(history, 0.4f));
  std::vector<Eigen::Vector3f> source = scan->lego_corners_;
  source.insert(source.end(), scan->lego_surfaces_.begin(), scan->lego_surfaces_.end());
  if (target.size() < 100 || source.size() < 100)
  {
    ++loop_failed_;
    return false;
  }

  // Registration: LeGO-LOAM's ICP (100 m, 100 iterations), optionally refined by the scan-to-map
  // optimiser with the degeneracy test
  const Eigen::Isometry3f T_latest = toIsometry(latest.map_pose_);
  const vineslam_core::IcpResult icp = vineslam_core::icpPointToPoint(source, target, vineslam_core::IcpConfig(), T_latest);
  Eigen::Isometry3f T_corrected = icp.transform_;
  vineslam_core::ScanToMapResult refined;
  if (loop_refine_ || loop_reject_degenerate_)
  {
    vineslam_core::KeyframeLocalMap history_map(scan_to_map_map_config_);
    history_map.build(sources);
    vineslam_core::ScanToMapConfig refine_config = scan_to_map_config_;
    refine_config.lego_port_compat_ = false;  // degeneracy test active
    refined = vineslam_core::ScanToMapOptimizer(refine_config).optimize(scan->lego_corners_, scan->lego_surfaces_, icp.transform_, history_map.corners(), history_map.surfaces());
    if (loop_refine_ && refined.optimised_)
    {
      T_corrected = refined.pose_;
    }
  }
  loop_last_fitness_ = vineslam_core::icpFitness(source, target, T_corrected);
  if (!icp.converged_)
  {
    loop_last_fitness_ = std::max(loop_last_fitness_, static_cast<float>(loop_max_fitness_) + 1.0f);
  }
  const bool degenerate = loop_reject_degenerate_ && (!refined.optimised_ || refined.degenerate_);
  // Plausibility (vineyard rows look alike: ICP can lock onto a neighbouring row with a low
  // fitness): the correction of the newest keyframe cannot exceed the drift possible since the
  // candidate, base + ratio x path travelled between them
  double path = 0.0;
  for (size_t k = candidate + 1; k <= latest.id_; ++k)
  {
    const vineslam_core::Pose& a = keyframes_.at(k - 1).map_pose_;
    const vineslam_core::Pose& b = keyframes_.at(k).map_pose_;
    path += std::sqrt(std::pow(b.x_ - a.x_, 2.0) + std::pow(b.y_ - a.y_, 2.0) + std::pow(b.z_ - a.z_, 2.0));
  }
  const double correction = (T_corrected.translation() - T_latest.translation()).norm();
  const double allowed = loop_max_correction_base_ + loop_max_correction_ratio_ * path;
  const bool implausible = loop_max_correction_ratio_ > 0.0 && correction > allowed;
  if (loop_last_fitness_ > loop_max_fitness_ || degenerate || implausible)
  {
    loop_rejected_fitness_ += loop_last_fitness_ > loop_max_fitness_ ? 1 : 0;
    loop_rejected_degenerate_ += loop_last_fitness_ <= loop_max_fitness_ && degenerate ? 1 : 0;
    loop_rejected_implausible_ += loop_last_fitness_ <= loop_max_fitness_ && !degenerate && implausible ? 1 : 0;
    loop_rejected_pairs_.emplace_back(candidate, latest.id_);
    while (loop_rejected_pairs_.size() > 20)
    {
      loop_rejected_pairs_.pop_front();
    }
    RCLCPP_INFO(this->get_logger(), "Loop %zu -> %zu rejected: fitness %.3f (max %.2f), %s, correction %.2f m (allowed %.2f m after %.0f m)", candidate, latest.id_, loop_last_fitness_, loop_max_fitness_, degenerate ? "degenerate" : "not degenerate",
                correction, allowed, path);
    return false;
  }
  // Factor: pose of the newest keyframe relative to the candidate, variance = fitness (LeGO-LOAM)
  const Eigen::Isometry3f relative = toIsometry(keyframes_.at(candidate).map_pose_).inverse() * T_corrected;
  // Noise: LeGO-LOAM's variance = fitness for rotation and translation, unless given
  const double fitness_sigma = std::sqrt(std::max(1e-4, static_cast<double>(loop_last_fitness_)));
  pose_graph_->addLoop(candidate, latest.id_, fromIsometry(relative), loop_sigma_rotation_ > 0.0 ? loop_sigma_rotation_ : fitness_sigma, loop_sigma_translation_ > 0.0 ? loop_sigma_translation_ : fitness_sigma);
  ++loop_accepted_;
  const Eigen::Vector3f shift = T_corrected.translation() - T_latest.translation();
  RCLCPP_INFO(this->get_logger(), "Loop %zu -> %zu accepted: fitness %.3f, newest keyframe moved %.2f m / %.2f deg", candidate, latest.id_, loop_last_fitness_, shift.norm(),
              Eigen::AngleAxisf(T_latest.linear().transpose() * T_corrected.linear()).angle() * 180.0 / M_PI);
  return true;
#else
  (void)timestamp;
  return false;
#endif
}

void VineSLAMLocalization::publishGraph(const rclcpp::Time& timestamp)
{
#ifdef VINESLAM_WITH_GTSAM
  const std::vector<vineslam_core::Pose> optimised = pose_graph_->estimates();
  const auto& keyframes = keyframes_.all();
  const std::string& frame = core_params_.world_frame_id_;
  auto point = [](float x, float y, float z) {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = z;
    return p;
  };
  auto color = [](float r, float g, float b, float a) {
    std_msgs::msg::ColorRGBA c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.a = a;
    return c;
  };
  auto marker = [&](const std::string& ns, int type, double scale) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = timestamp;
    m.header.frame_id = frame;
    m.ns = ns;
    m.id = 0;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = scale;
    return m;
  };

  visualization_msgs::msg::MarkerArray array;
  // Nodes coloured by the correction the graph applies to the PF pose (green 0 -> red >= 0.5 m)
  auto nodes = marker("nodes", visualization_msgs::msg::Marker::SPHERE_LIST, 0.15);
  auto edges = marker("pf_edges", visualization_msgs::msg::Marker::LINE_LIST, 0.03);
  edges.color = color(0.7f, 0.7f, 0.7f, 0.8f);
  auto corrections = marker("corrections", visualization_msgs::msg::Marker::LINE_LIST, 0.03);
  corrections.color = color(1.0f, 0.5f, 0.0f, 1.0f);
  for (size_t i = 0; i < optimised.size(); ++i)
  {
    const auto& o = optimised[i];
    const auto& p = keyframes[i].pose_;
    const float correction = std::sqrt((o.x_ - p.x_) * (o.x_ - p.x_) + (o.y_ - p.y_) * (o.y_ - p.y_) + (o.z_ - p.z_) * (o.z_ - p.z_));
    const float t = std::min(1.0f, correction / 0.5f);
    nodes.points.push_back(point(o.x_, o.y_, o.z_));
    nodes.colors.push_back(color(t, 1.0f - t, 0.0f, 1.0f));
    if (i > 0)
    {
      edges.points.push_back(point(optimised[i - 1].x_, optimised[i - 1].y_, optimised[i - 1].z_));
      edges.points.push_back(point(o.x_, o.y_, o.z_));
    }
    corrections.points.push_back(point(p.x_, p.y_, p.z_));
    corrections.points.push_back(point(o.x_, o.y_, o.z_));
  }
  array.markers.push_back(nodes);
  array.markers.push_back(edges);
  array.markers.push_back(corrections);

  // GNSS: measurement points, lines to the node, 2-sigma discs
  const auto& gnss = pose_graph_->gnssFactors();
  if (!gnss.empty())
  {
    auto fixes = marker("gnss", visualization_msgs::msg::Marker::SPHERE_LIST, 0.12);
    fixes.color = color(0.0f, 0.9f, 0.3f, 1.0f);
    auto links = marker("gnss_links", visualization_msgs::msg::Marker::LINE_LIST, 0.02);
    links.color = color(0.0f, 0.9f, 0.3f, 0.8f);
    for (const auto& f : gnss)
    {
      const auto& o = optimised.at(f.keyframe_);
      fixes.points.push_back(point(static_cast<float>(f.position_.x()), static_cast<float>(f.position_.y()), o.z_));
      links.points.push_back(point(o.x_, o.y_, o.z_));
      links.points.push_back(point(static_cast<float>(f.position_.x()), static_cast<float>(f.position_.y()), o.z_));
    }
    array.markers.push_back(fixes);
    array.markers.push_back(links);
    int id = 0;
    for (const auto& f : gnss)
    {
      auto disc = marker("gnss_sigma", visualization_msgs::msg::Marker::CYLINDER, 1.0);
      disc.id = id++;
      disc.pose.position = point(static_cast<float>(f.position_.x()), static_cast<float>(f.position_.y()), optimised.at(f.keyframe_).z_);
      disc.scale.x = disc.scale.y = 4.0 * f.sigma_xy_;
      disc.scale.z = 0.01;
      disc.color = color(0.0f, 0.9f, 0.3f, 0.25f);
      array.markers.push_back(disc);
    }
  }
  // Loop closures: accepted (green) and the latest rejected attempts (red)
  auto loops = marker("loops", visualization_msgs::msg::Marker::LINE_LIST, 0.08);
  loops.color = color(0.1f, 1.0f, 0.1f, 1.0f);
  for (const auto& l : pose_graph_->loopFactors())
  {
    loops.points.push_back(point(optimised.at(l.from_).x_, optimised.at(l.from_).y_, optimised.at(l.from_).z_));
    loops.points.push_back(point(optimised.at(l.to_).x_, optimised.at(l.to_).y_, optimised.at(l.to_).z_));
  }
  auto rejected = marker("loops_rejected", visualization_msgs::msg::Marker::LINE_LIST, 0.04);
  rejected.color = color(1.0f, 0.1f, 0.1f, 0.8f);
  for (const auto& l : loop_rejected_pairs_)
  {
    if (l.first < optimised.size() && l.second < optimised.size())
    {
      rejected.points.push_back(point(optimised[l.first].x_, optimised[l.first].y_, optimised[l.first].z_));
      rejected.points.push_back(point(optimised[l.second].x_, optimised[l.second].y_, optimised[l.second].z_));
    }
  }
  if (loops.points.empty())
  {
    loops.action = visualization_msgs::msg::Marker::DELETE;
  }
  if (rejected.points.empty())
  {
    rejected.action = visualization_msgs::msg::Marker::DELETE;
  }
  array.markers.push_back(loops);
  array.markers.push_back(rejected);
  graph_markers_publisher_->publish(array);

  // Paths: optimised and PF keyframe poses
  nav_msgs::msg::Path path, pf_path;
  path.header.stamp = pf_path.header.stamp = timestamp;
  path.header.frame_id = pf_path.header.frame_id = frame;
  auto stamped = [&](const vineslam_core::Pose& p, double stamp) {
    geometry_msgs::msg::PoseStamped s;
    s.header.frame_id = frame;
    s.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
    s.pose.position = point(p.x_, p.y_, p.z_);
    tf2::Quaternion q;
    q.setRPY(p.R_, p.P_, p.Y_);
    s.pose.orientation = tf2::toMsg(q);
    return s;
  };
  for (size_t i = 0; i < optimised.size(); ++i)
  {
    path.poses.push_back(stamped(optimised[i], keyframes[i].stamp_));
    pf_path.poses.push_back(stamped(keyframes[i].pose_, keyframes[i].stamp_));
  }
  graph_path_publisher_->publish(path);
  graph_pf_path_publisher_->publish(pf_path);
#else
  (void)timestamp;
#endif
}

bool VineSLAMLocalization::takeSyncedScan(const vineslam_core::Pose& odom_increment, const rclcpp::Time& timestamp)
{
  const double t_update = timestamp.seconds();
  if (align_to_update_time_)
  {
    // Dead reckoning with the same increments as the prediction (odometry, gyro yaw)
    dr_x_ += std::cos(dr_yaw_) * odom_increment.x_ - std::sin(dr_yaw_) * odom_increment.y_;
    dr_y_ += std::sin(dr_yaw_) * odom_increment.x_ + std::cos(dr_yaw_) * odom_increment.y_;
    dr_yaw_ += odom_increment.Y_;
    motion_buffer_.add(t_update, dr_x_, dr_y_, dr_yaw_);
  }
  if (!scan_assembler_.hasNew())
  {
    return false;
  }
  const double t_scan = static_cast<double>(scan_assembler_.peek().stamp_ns_) * 1e-9 + scan_time_offset_;
  if (align_to_update_time_ && t_scan > t_update)
  {
    // Scan newer than the odometry: wait for the next update instead of extrapolating
    ++sync_stats_.waits_;
    return false;
  }
  vineslam_core::FeatureScan scan;
  scan_assembler_.take(scan);
  sync_stats_.age_ms_ = (t_update - t_scan) * 1000.0;
  sync_stats_.align_dxy_ = 0.0;
  sync_stats_.align_dyaw_ = 0.0;
  if (align_to_update_time_)
  {
    vineslam_core::Tf tf;
    if (motion_buffer_.relativeTransform(t_scan, t_update, tf))
    {
      for (auto& corner : scan.corners_)
      {
        corner.pos_ = corner.pos_ * tf;
      }
      for (auto& planar : scan.planars_)
      {
        planar.pos_ = planar.pos_ * tf;
      }
      for (auto& point : scan.ground_.points_)  // only the points are used (not the plane fields)
      {
        point = point * tf;
      }
      for (auto& corner : scan.less_sharp_)
      {
        corner.pos_ = corner.pos_ * tf;
      }
      for (auto& planar : scan.less_flat_)
      {
        planar.pos_ = planar.pos_ * tf;
      }
      for (auto& point : scan.outliers_)
      {
        point = point * tf;
      }
      ++sync_stats_.aligned_;
      sync_stats_.align_dxy_ = std::hypot(tf.t_array_[0], tf.t_array_[1]);
      sync_stats_.align_dyaw_ = std::atan2(tf.R_array_[3], tf.R_array_[0]);
    }
    else
    {
      ++sync_stats_.unaligned_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Scan time %.3f outside the motion history [%.3f, %.3f]: scan used without alignment", t_scan, motion_buffer_.oldest(), motion_buffer_.newest());
    }
  }
  latest_corners_ = std::move(scan.corners_);
  latest_planars_ = std::move(scan.planars_);
  latest_ground_plane_ = std::move(scan.ground_);
  latest_less_sharp_ = std::move(scan.less_sharp_);
  latest_lego_less_flat_ = std::move(scan.less_flat_);
  latest_outliers_ = std::move(scan.outliers_);
  has_lidar_features_ = true;
  has_new_lidar_features_ = true;
  return true;
}

void VineSLAMLocalization::performLocalizationUpdate(vineslam_core::Pose current_odom_transformed, const rclcpp::Time& timestamp)
{
  // Calculate odometry increment in map frame
  vineslam_core::Tf p_odom_tf = last_odom_pose_.toTf();
  vineslam_core::Tf c_odom_tf = current_odom_transformed.toTf();
  vineslam_core::Tf odom_inc_tf = p_odom_tf.inverse() * c_odom_tf;
  vineslam_core::Pose odom_increment(odom_inc_tf.R_array_, odom_inc_tf.t_array_);
  odom_increment.normalize();
  if (imu_config_.use_gyro_ && has_last_imu_)
  {
    odom_increment.Y_ = accumulated_gyro_yaw_;
    accumulated_gyro_yaw_ = 0.0f;
  }
  // ===== LIDAR SCAN SYNCHRONISATION =====
  const bool new_scan = sync_features_ && takeSyncedScan(odom_increment, timestamp);
  // ===== PREDICT STEP =====
  if (pf_config_.motion_model_type_ == vineslam_core::MotionModelType::ODOMETRY_2D_IMU_ATTITUDE)
  {
    if (attitude_estimator_.isInitialized())
    {
      particle_filter_->predict(odom_increment, static_cast<float>(attitude_estimator_.roll()), static_cast<float>(attitude_estimator_.pitch()));
    }
    else
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "motion_model.type is 2d_imu_attitude but no IMU attitude is available yet (IMU data / IMU TF missing?): using the plain 2D model");
      particle_filter_->predict(odom_increment);
    }
  }
  else
  {
    particle_filter_->predict(odom_increment);
  }
  // ===== CLEAR AND ADD MEASUREMENT MODELS =====
  particle_filter_->clearMeasurementModels();
  // Add IMU measurement model
  if (imu_config_.use_imu_ && imu_model_->hasValidData() && has_new_imu_data_)
  {
    particle_filter_->addMeasurementModel(imu_model_);
    has_new_imu_data_ = false;
  }
  // Add GNSS measurement model
  if (gnss_use_in_filter_ && gnss_model_->hasValidData() && has_new_gnss_data_)
  {
    particle_filter_->addMeasurementModel(gnss_model_);
    has_new_gnss_data_ = false;
  }
  // ===== ADD LIDAR MEASUREMENT MODEL =====
  bool lidar_in_update = false;
  if (lidar_config_.use_lidar_ && lidar_model_ && has_new_lidar_features_ && map_->is_initialized_)
  {
    // Update features in the LiDAR model
    lidar_model_->updateFeatures(latest_corners_, latest_planars_, latest_ground_plane_.points_);
    // Prepara topological_map for localization STEP
    vineslam_core::Pose estimated_pose = particle_filter_->getEstimatedPose();
    map_->getActiveNodes(estimated_pose);
    if (!config_.enable_mapping_)
    {
      map_->allocateNodes(estimated_pose, latest_planars_);
    }
    // Add to particle filter
    if (lidar_model_->hasValidData())
    {
      particle_filter_->addMeasurementModel(lidar_model_);
      has_new_lidar_features_ = false;
      lidar_in_update = true;
      RCLCPP_DEBUG(this->get_logger(), "LiDAR measurement model added (corners: %zu, planars: %zu, ground: %zu)", latest_corners_.size(), latest_planars_.size(), latest_ground_plane_.points_.size());
    }
  }
  // ===== UPDATE STEP =====
  bool updated = particle_filter_->update();
  successful_updates_ += updated;
  // Only update map when the PF is updated
  if (updated)
  {
    // Ground observation (G1): z (and roll/pitch without IMU) of every particle shifted towards the ground planes
    if (ground_estimator_ && lidar_in_update)
    {
      last_ground_ = ground_estimator_->refine(*map_, particle_filter_->getEstimatedPose(), {}, latest_ground_plane_.points_);
      ++ground_count_;
      ++ground_outcomes_[static_cast<int>(last_ground_.outcome_)];
      if (last_ground_.outcome_ == vineslam_core::RefineOutcome::ACCEPTED)
      {
        vineslam_core::Pose delta(0.0f, 0.0f, ground_gain_ * last_ground_.dz_, 0.0f, 0.0f, 0.0f);
        if (ground_observation_ == GroundObservation::Z_ROLL_PITCH)
        {
          delta.R_ = ground_gain_ * last_ground_.droll_;
          delta.P_ = ground_gain_ * last_ground_.dpitch_;
        }
        particle_filter_->shiftParticles(delta);
      }
    }
    // Gauss-Newton refinement against the same scan (diagnostics only: the estimate is unchanged)
    if (pose_refiner_ && lidar_in_update)
    {
      static const std::vector<vineslam_core::Planar> no_planars;
      static const std::vector<vineslam_core::Point> no_ground;
      const vineslam_core::Pose start = pose_refiner_->dominantClusterPose(particle_filter_->getParticlesRef(), last_refinement_cluster_mass_);
      last_refinement_ = pose_refiner_->refine(*map_, start, lidar_config_.use_planars_ ? latest_planars_ : no_planars, lidar_config_.use_ground_plane_ ? latest_ground_plane_.points_ : no_ground);
      ++refinement_count_;
      ++refinement_outcomes_[static_cast<int>(last_refinement_.outcome_)];
    }
    // LeGO-LOAM scan-to-map (v3 S1, diagnostics only: the estimate is unchanged), against the
    // keyframes before this scan's
    if (scan_to_map_ && lidar_in_update)
    {
      runScanToMap(timestamp);
    }
    // Keyframe from the scan of this update (F2.1)
    const bool new_keyframe = keyframe_selector_ && lidar_in_update && maybeCreateKeyframe(timestamp, false);
    // Perform mapping if enabled (with lidar.sync_features, each scan once, with the pose of its update;
    // with mapping.map_from_keyframes, keyframe scans only)
    if (config_.enable_mapping_ && has_lidar_features_ && (!sync_features_ || new_scan) && (!map_from_keyframes_ || new_keyframe))
    {
      performMapping();
    }
    publishCorrespondences(timestamp);
  }
  // Initialize map before localization
  if (config_.enable_mapping_ && map_is_empty_ && has_lidar_features_)
  {
    if (keyframe_selector_)
    {
      maybeCreateKeyframe(timestamp, true);  // keyframe 0: the scan that initialises the map
    }
    performMapping(true);
    map_is_empty_ = false;
  }
  // Publish results
  publishPose(timestamp);
  // publishPath(timestamp);  // NOTE (André Aguiar): this is commented because, as the path grows, the publish time increases. Not good for real-time!
  if (config_.publish_particles_)
  {
    publishParticles(timestamp);
  }
  // Update state
  last_odom_pose_ = current_odom_transformed;
  last_update_time_ = timestamp;
  processed_updates_++;
}

// ============================================================================
// FEATURE MAPPING
// ============================================================================

void VineSLAMLocalization::performMapping(bool direct_insert)
{
  if (!config_.enable_mapping_ || !feature_mapper_ || !map_)
  {
    return;
  }

  if (!has_lidar_features_)
  {
    return;
  }

  try
  {
    // Use estimated pose instead of odometry for more accurate mapping
    vineslam_core::Pose estimated_pose = particle_filter_->getEstimatedPose();

    // Map features into global map
    bool success = feature_mapper_->mapFeatures(estimated_pose, latest_corners_, latest_planars_, latest_ground_plane_.points_, *map_, direct_insert);

    if (!success)
    {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Feature mapping failed");
    }
    else
    {
      RCLCPP_DEBUG(this->get_logger(), "Mapped %zu corners, %zu planars, and %zu ground points", latest_corners_.size(), latest_planars_.size(), latest_ground_plane_.points_.size());
    }

    // Clear features after mapping (they're already used for localization)
    has_lidar_features_ = false;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error during feature mapping: %s", e.what());
  }
}

void VineSLAMLocalization::publishMappingStats()
{
  if (!feature_mapper_ || !mapping_stats_publisher_)
  {
    return;
  }

  const auto& stats = feature_mapper_->getStats();

  // Create JSON string
  std::ostringstream json;
  json << std::fixed << std::setprecision(0);
  json << "{";
  json << "\"corners\":{";
  json << "\"processed\":" << stats.corners_processed_ << ",";
  json << "\"inserted\":" << stats.corners_inserted_ << ",";
  json << "\"updated\":" << stats.corners_updated_ << ",";
  json << "\"rejected\":" << stats.corners_rejected_;
  json << "},";
  json << "\"planars\":{";
  json << "\"processed\":" << stats.planars_processed_ << ",";
  json << "\"inserted\":" << stats.planars_inserted_ << ",";
  json << "\"updated\":" << stats.planars_updated_ << ",";
  json << "\"rejected\":" << stats.planars_rejected_;
  json << "},";
  json << "\"ground\":{";
  json << "\"processed\":" << stats.ground_points_processed_ << ",";
  json << "\"inserted\":" << stats.ground_points_inserted_ << ",";
  json << "\"rejected\":" << stats.ground_points_rejected_;
  json << "},";
  json << "\"map_queries\":{";
  json << "\"total\":" << stats.total_map_queries_ << ",";
  json << "\"failed\":" << stats.failed_map_queries_;
  json << "}";
  json << "}";

  std_msgs::msg::String msg;
  msg.data = json.str();
  mapping_stats_publisher_->publish(msg);
}

// ============================================================================
// COORDINATE TRANSFORMATIONS
// ============================================================================

vineslam_core::Pose VineSLAMLocalization::transformOdomToMapFrame(const vineslam_core::Pose& odom_pose)
{
  // Create transform from odometry origin to map frame
  tf2::Quaternion o2m_q;
  o2m_q.setRPY(init_odom_pose_.R_, init_odom_pose_.P_, init_odom_pose_.Y_);
  tf2::Transform odom2map(o2m_q, tf2::Vector3(init_odom_pose_.x_, init_odom_pose_.y_, init_odom_pose_.z_));

  // Create current odometry transform
  tf2::Quaternion odom_q;
  odom_q.setRPY(odom_pose.R_, odom_pose.P_, odom_pose.Y_);
  tf2::Transform odom_tf(odom_q, tf2::Vector3(odom_pose.x_, odom_pose.y_, odom_pose.z_));

  // Transform to map frame: T_map = T_odom2map^-1 * T_odom
  odom_tf = odom2map.inverseTimes(odom_tf);

  tf2::Vector3 trans = odom_tf.getOrigin();
  tf2::Quaternion rot = odom_tf.getRotation();

  vineslam_core::Pose relative_pose(trans.x(), trans.y(), 0.0f, 0.0f, 0.0f, static_cast<float>(tf2::getYaw(rot)));
  relative_pose.normalize();

  return relative_pose;
}

bool VineSLAMLocalization::getTransform(const std::string& source_frame, const std::string& target_frame, const rclcpp::Time& timestamp, geometry_msgs::msg::TransformStamped& transform)
{
  try
  {
    transform = tf_buffer_->lookupTransform(target_frame, source_frame, timestamp, rclcpp::Duration::from_seconds(config_.transform_timeout_));
    return true;
  }
  catch (const tf2::TransformException& e)
  {
    RCLCPP_WARN(this->get_logger(), "Could not get transform from %s to %s: %s", source_frame.c_str(), target_frame.c_str(), e.what());
    return false;
  }
}

void VineSLAMLocalization::transformIMUNedToEnu(sensor_msgs::msg::Imu& imu_msg)
{
  double qx = imu_msg.orientation.x;
  double qy = imu_msg.orientation.y;
  double qz = imu_msg.orientation.z;
  double qw = imu_msg.orientation.w;

  imu_msg.orientation.x = qy;
  imu_msg.orientation.y = qx;
  imu_msg.orientation.z = -qz;
  imu_msg.orientation.w = qw;

  double ax = imu_msg.linear_acceleration.x;
  double ay = imu_msg.linear_acceleration.y;
  double az = imu_msg.linear_acceleration.z;
  imu_msg.linear_acceleration.x = ay;
  imu_msg.linear_acceleration.y = ax;
  imu_msg.linear_acceleration.z = -az;

  double gx = imu_msg.angular_velocity.x;
  double gy = imu_msg.angular_velocity.y;
  double gz = imu_msg.angular_velocity.z;
  imu_msg.angular_velocity.x = gy;
  imu_msg.angular_velocity.y = gx;
  imu_msg.angular_velocity.z = -gz;
}

// ============================================================================
// STATISTICS & MONITORING
// ============================================================================

void VineSLAMLocalization::updateProcessingStats(double processing_time)
{
  double alpha = (processed_updates_ > 100) ? 0.01 : (1.0 / processed_updates_);
  last_processing_time_ = (1.0 - alpha) * last_processing_time_ + alpha * processing_time;
}

void VineSLAMLocalization::scanToMapClouds(std::vector<Eigen::Vector3f>& corners, std::vector<Eigen::Vector3f>& surfaces, std::vector<Eigen::Vector3f>& outliers) const
{
  const float corner_leaf = scan_to_map_map_config_.corner_leaf_, surface_leaf = scan_to_map_map_config_.surface_leaf_;
  outliers.clear();
  if (scan_to_map_features_ == ScanToMapFeatures::LEGO)
  {
    // LeGO-LOAM: corners = less sharp (0.2 m); surfaces = less flat (0.2 m per scan in featureAssociation,
    // then 0.4 m); outliers (0.4 m), kept apart as LeGO-LOAM's keyframes (the loop registration uses
    // corners and surfaces only)
    std::vector<Eigen::Vector3f> c, f, o;
    for (const auto& e : latest_less_sharp_)
    {
      c.emplace_back(e.pos_.x_, e.pos_.y_, e.pos_.z_);
    }
    for (const auto& p : latest_lego_less_flat_)
    {
      f.emplace_back(p.pos_.x_, p.pos_.y_, p.pos_.z_);
    }
    for (const auto& p : latest_outliers_)
    {
      o.emplace_back(p.x_, p.y_, p.z_);
    }
    corners = vineslam_core::voxelCentroids(c, corner_leaf);
    surfaces = vineslam_core::voxelCentroids(vineslam_core::voxelCentroids(f, 0.2f), surface_leaf);
    outliers = vineslam_core::voxelCentroids(o, surface_leaf);
    return;
  }
  std::vector<Eigen::Vector3f> c, s;
  c.reserve(latest_corners_.size());
  for (const auto& f : latest_corners_)
  {
    c.emplace_back(f.pos_.x_, f.pos_.y_, f.pos_.z_);
  }
  s.reserve(latest_planars_.size() + latest_ground_plane_.points_.size());
  for (const auto& f : latest_planars_)
  {
    s.emplace_back(f.pos_.x_, f.pos_.y_, f.pos_.z_);
  }
  for (const auto& p : latest_ground_plane_.points_)
  {
    s.emplace_back(p.x_, p.y_, p.z_);
  }
  corners = vineslam_core::voxelCentroids(c, corner_leaf);
  surfaces = vineslam_core::voxelCentroids(s, surface_leaf);
}

void VineSLAMLocalization::publishScanToMapMap(const rclcpp::Time& timestamp)
{
  publishCloud(scan_to_map_map_publisher_, scan_to_map_map_->points(), timestamp);
}

void VineSLAMLocalization::publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher, const std::vector<Eigen::Vector3f>& points, const rclcpp::Time& timestamp)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = timestamp;
  msg.header.frame_id = core_params_.world_frame_id_;
  msg.height = 1;
  msg.width = points.size();
  msg.is_dense = true;
  msg.is_bigendian = false;
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (const auto& p : points)
  {
    *x = p.x();
    *y = p.y();
    *z = p.z();
    ++x;
    ++y;
    ++z;
  }
  publisher->publish(msg);
}

void VineSLAMLocalization::manageKeyframeResidency(const vineslam_core::Pose& robot_pose)
{
  if (!keyframe_clouds_)
  {
    return;
  }
  // Same rule as TopologicalMap::deactivateNodes(): nodes whose centre is beyond 50 m are released
  constexpr float RELEASE_DISTANCE = 50.0f;
  std::vector<uint32_t> to_release;
  for (const auto& kv : keyframe_clouds_->nodes())
  {
    if (kv.first == 0xFFFFFFFFu)
    {
      continue;  // keyframes outside the topological map stay in memory
    }
    const float d = std::hypot(kv.second.x() - robot_pose.x_, kv.second.y() - robot_pose.y_);
    if (keyframe_clouds_->isResident(kv.first) && d > RELEASE_DISTANCE)
    {
      to_release.push_back(kv.first);
    }
    else if (keyframe_clouds_->isOnFile(kv.first) && d <= RELEASE_DISTANCE)
    {
      keyframe_clouds_->load(kv.first);  // retried at the next update while its write is pending
    }
  }
  for (uint32_t node : to_release)
  {
    auto detached = std::make_shared<vineslam_core::KeyframeCloudStore::Detached>(keyframe_clouds_->detach(node));
    vineslam_core::KeyframeCloudStore* store = keyframe_clouds_.get();
    node_write_tasks_.push_back(std::async(std::launch::async, [store, detached]() { store->writeAndRelease(*detached); }));
  }
}

void VineSLAMLocalization::publishGlobalMap(const rclcpp::Time& timestamp)
{
  if (!scan_to_map_global_publisher_ || !keyframe_clouds_)
  {
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  std::vector<Eigen::Vector3f> map;
  for (const auto& kv : keyframe_clouds_->nodes())
  {
    // The node's keyframe scans: resident, or read from its file and dropped after this node
    std::vector<vineslam_core::KeyframeClouds> from_file;
    std::vector<const vineslam_core::KeyframeClouds*> clouds;
    if (const auto* resident = keyframe_clouds_->node(kv.first))
    {
      for (const auto& c : *resident)
      {
        clouds.push_back(&c.second);
      }
    }
    else if (!keyframe_clouds_->isWritePending(kv.first) && vineslam_core::KeyframeCloudStore::readFile(keyframe_clouds_->path(kv.first), from_file))
    {
      for (const auto& c : from_file)
      {
        clouds.push_back(&c);
      }
    }
    std::vector<Eigen::Vector3f> points;
    for (const auto* c : clouds)
    {
      const Eigen::Isometry3f T = toIsometry(keyframes_.at(c->id_).map_pose_);
      for (const auto* cloud : { &c->lego_corners_, &c->lego_surfaces_, &c->lego_outliers_ })
      {
        for (const auto& p : *cloud)
        {
          points.push_back(T * p);
        }
      }
    }
    const std::vector<Eigen::Vector3f> node_map = vineslam_core::voxelCentroids(points, scan_to_map_map_config_.surface_leaf_);
    map.insert(map.end(), node_map.begin(), node_map.end());
  }
  publishCloud(scan_to_map_global_publisher_, map, timestamp);
  scan_to_map_last_global_publish_ = timestamp.seconds();
  scan_to_map_global_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void VineSLAMLocalization::rebuildTopologicalMapFromKeyframes()
{
  if (!keyframe_clouds_ || keyframes_.empty() || !feature_mapper_)
  {
    RCLCPP_WARN(this->get_logger(), "mapping.rebuild_on_export: no keyframe scans, topological map kept as built during the run");
    return;
  }
  // Has any keyframe moved since it was mapped?
  double moved = 0.0;
  for (const auto& k : keyframes_.all())
  {
    moved = std::max(moved, static_cast<double>(std::hypot(k.map_pose_.x_ - k.pose_.x_, k.map_pose_.y_ - k.pose_.y_)));
  }
  if (moved < 0.01)
  {
    RCLCPP_INFO(this->get_logger(), "mapping.rebuild_on_export: keyframes at their mapping poses (max shift %.3f m), no rebuild needed", moved);
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  waitForNodeWrites();
  // The map as built during the run, kept for comparison
  saveMapFiles();
  std::experimental::filesystem::rename(core_params_.topological_map_folder_ + "/output_map/map_vineslam.ply", core_params_.topological_map_folder_ + "/output_map/map_vineslam_before_rebuild.ply");
  // Discard the node contents written during the run (memory and files)
  map_->deallocateNodes(map_->allocated_nodes_vertexes_, false);
  map_->allocated_nodes_vertexes_.clear();
  for (const auto& v : map_->graph_vertexes_)
  {
    if (map_->map_[v].has_file_)
    {
      std::experimental::filesystem::remove(core_params_.grid_map_files_folder_ + "map_" + std::to_string(map_->map_[v].index_) + ".xml");
    }
    map_->map_[v].has_file_ = false;
  }
  map_->saved_nodes_.clear();

  // Re-insert every keyframe's filter features at its final pose; the node files of its scans are
  // read on demand (a few kept in memory)
  std::unordered_map<uint32_t, std::vector<vineslam_core::KeyframeClouds>> cache;
  std::deque<uint32_t> cache_order;
  auto clouds_of = [&](const vineslam_core::Keyframe& k) -> const vineslam_core::KeyframeClouds* {
    if (const vineslam_core::KeyframeClouds* c = keyframe_clouds_->find(k.node_, k.id_))
    {
      return c;
    }
    auto it = cache.find(k.node_);
    if (it == cache.end())
    {
      std::vector<vineslam_core::KeyframeClouds> clouds;
      if (!vineslam_core::KeyframeCloudStore::readFile(keyframe_clouds_->path(k.node_), clouds))
      {
        return nullptr;
      }
      it = cache.emplace(k.node_, std::move(clouds)).first;
      cache_order.push_back(k.node_);
      while (cache_order.size() > 8)
      {
        cache.erase(cache_order.front());
        cache_order.pop_front();
      }
    }
    for (const auto& c : it->second)
    {
      if (c.id_ == k.id_)
      {
        return &c;
      }
    }
    return nullptr;
  };
  size_t inserted = 0, missing = 0;
  for (const auto& k : keyframes_.all())
  {
    const vineslam_core::KeyframeClouds* c = clouds_of(k);
    if (!c)
    {
      ++missing;
      continue;
    }
    const vineslam_core::Pose& pose = k.map_pose_;
    map_->getActiveNodes(pose);
    map_->allocateNodes(pose, c->planars_);
    map_->allocateNodes(pose, c->ground_);
    feature_mapper_->mapFeatures(pose, c->corners_, c->planars_, c->ground_, *map_, inserted == 0);
    ++inserted;
    std::vector<vineslam_core::vertex_t> far;
    map_->deactivateNodes(pose, far);
    map_->deallocateNodes(far, true);
  }
  RCLCPP_INFO(this->get_logger(), "mapping.rebuild_on_export: topological map rebuilt from %zu keyframes at their final poses (max shift %.2f m, %zu without scan) in %.1f s", inserted, moved, missing,
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}

void VineSLAMLocalization::rebuildActiveTopologicalNodes()
{
  if (!keyframe_clouds_ || !feature_mapper_ || !map_)
  {
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  // Clear the loaded nodes (not written: their content is about to be replaced); their old files,
  // if any, must not be loaded again
  const std::vector<vineslam_core::vertex_t> loaded = map_->allocated_nodes_vertexes_;
  map_->deallocateNodes(loaded, false);
  map_->allocated_nodes_vertexes_.clear();
  for (const auto& v : loaded)
  {
    map_->map_[v].has_file_ = false;
  }
  // Nodes near the robot that are on file hold the old poses too: their files are not loaded again
  // (the resident keyframes fill them); farther ones keep their file until the export rebuild
  const vineslam_core::Pose robot = particle_filter_->getEstimatedPose();
  for (const auto& v : map_->graph_vertexes_)
  {
    if (map_->map_[v].has_file_ && std::hypot(map_->map_[v].center_.x_ - robot.x_, map_->map_[v].center_.y_ - robot.y_) <= 50.0f)
    {
      map_->map_[v].has_file_ = false;
    }
  }
  // Resident keyframes, in id order, at their corrected poses
  size_t inserted = 0;
  for (const auto& k : keyframes_.all())
  {
    const vineslam_core::KeyframeClouds* c = keyframe_clouds_->find(k.node_, k.id_);
    if (!c)
    {
      continue;
    }
    map_->allocateNodes(k.map_pose_, c->planars_);
    map_->allocateNodes(k.map_pose_, c->ground_);
    feature_mapper_->mapFeatures(k.map_pose_, c->corners_, c->planars_, c->ground_, *map_, false);
    ++inserted;
  }
  map_->getActiveNodes(particle_filter_->getEstimatedPose());
  last_active_rebuild_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
  RCLCPP_INFO(this->get_logger(), "mapping.rebuild_after_loop: %zu loaded nodes rebuilt from %zu resident keyframes in %.0f ms", loaded.size(), inserted, last_active_rebuild_ms_);
}

void VineSLAMLocalization::exportKeyframeMap()
{
  if (!keyframe_clouds_)
  {
    return;
  }
  // Keyframe scans of the resident nodes to file, so that every node's file is complete
  for (const auto& kv : keyframe_clouds_->nodes())
  {
    if (keyframe_clouds_->isResident(kv.first))
    {
      std::vector<vineslam_core::KeyframeClouds> clouds;
      for (const auto& c : *keyframe_clouds_->node(kv.first))
      {
        clouds.push_back(c.second);
      }
      vineslam_core::KeyframeCloudStore::writeFile(keyframe_clouds_->path(kv.first), clouds);
    }
  }
  if (!scan_to_map_)
  {
    return;
  }
  // LeGO-LOAM-like map: every keyframe's clouds at its final pose, voxel filtered per node, one
  // node in memory at a time
  const std::string path = core_params_.map_output_folder_ + "map_keyframes_lego.ply";
  const std::string body_path = path + ".body";
  std::ofstream body(body_path);
  size_t count = 0;
  for (const auto& kv : keyframe_clouds_->nodes())
  {
    std::vector<vineslam_core::KeyframeClouds> clouds;
    if (!vineslam_core::KeyframeCloudStore::readFile(keyframe_clouds_->path(kv.first), clouds))
    {
      RCLCPP_ERROR(this->get_logger(), "Cannot read %s: node left out of the exported map", keyframe_clouds_->path(kv.first).c_str());
      continue;
    }
    std::vector<Eigen::Vector3f> corners, surfaces;
    for (const auto& c : clouds)
    {
      const Eigen::Isometry3f T = toIsometry(keyframes_.at(c.id_).map_pose_);
      for (const auto& p : c.lego_corners_)
      {
        corners.push_back(T * p);
      }
      for (const auto& p : c.lego_surfaces_)
      {
        surfaces.push_back(T * p);
      }
      for (const auto& p : c.lego_outliers_)
      {
        surfaces.push_back(T * p);
      }
    }
    std::vector<Eigen::Vector3f> points = vineslam_core::voxelCentroids(surfaces, scan_to_map_map_config_.surface_leaf_);
    const std::vector<Eigen::Vector3f> c = vineslam_core::voxelCentroids(corners, scan_to_map_map_config_.corner_leaf_);
    points.insert(points.end(), c.begin(), c.end());
    for (const auto& p : points)
    {
      body << p.x() << " " << p.y() << " " << p.z() << "\n";
    }
    count += points.size();
  }
  body.close();
  std::ofstream out(path);
  out << "ply\nformat ascii 1.0\nelement vertex " << count << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
  std::ifstream in(body_path);
  out << in.rdbuf();
  in.close();
  std::experimental::filesystem::remove(body_path);
  RCLCPP_INFO(this->get_logger(), "Keyframe map (%zu keyframes, %zu nodes) written to %s: %zu points", keyframes_.size(), keyframe_clouds_->nodes().size(), path.c_str(), count);
}

void VineSLAMLocalization::runScanToMap(const rclcpp::Time& timestamp)
{
  float cluster_mass = 0.0f;
  const vineslam_core::Pose start = keyframe_clusters_->dominantClusterPose(particle_filter_->getParticlesRef(), cluster_mass);
  // Local map (v3 S5): the latest keyframes or those around the robot, whose scans are resident
  std::vector<size_t> ids;
  if (scan_to_map_local_map_ == LocalMapSelection::RADIUS)
  {
    ids = vineslam_core::selectNearbyKeyframes(keyframes_.all(), start.x_, start.y_, static_cast<float>(scan_to_map_local_radius_), static_cast<float>(scan_to_map_keyframe_voxel_));
  }
  else
  {
    for (size_t k = keyframes_.size() > scan_to_map_map_config_.keyframes_ ? keyframes_.size() - scan_to_map_map_config_.keyframes_ : 0; k < keyframes_.size(); ++k)
    {
      ids.push_back(k);
    }
  }
  std::vector<vineslam_core::KeyframeLocalMap::Source> sources;
  std::vector<size_t> used;
  for (size_t k : ids)
  {
    const vineslam_core::Keyframe& kf = keyframes_.at(k);
    const vineslam_core::KeyframeClouds* c = keyframe_clouds_ ? keyframe_clouds_->find(kf.node_, k) : nullptr;
    if (c)
    {
      sources.push_back({ toIsometry(kf.map_pose_), &c->lego_corners_, &c->lego_surfaces_, &c->lego_outliers_ });
      used.push_back(k);
    }
  }
  if (used.empty())
  {
    ++scan_to_map_no_map_;
    return;
  }
  if (used != scan_to_map_local_ids_ || scan_to_map_map_dirty_)
  {
    scan_to_map_map_->build(sources);
    scan_to_map_local_ids_ = used;
    scan_to_map_map_dirty_ = false;
    if (scan_to_map_publish_map_ && timestamp.seconds() - scan_to_map_last_map_publish_ > 2.0)
    {
      publishCloud(scan_to_map_map_publisher_, scan_to_map_map_->points(), timestamp);
      scan_to_map_last_map_publish_ = timestamp.seconds();
    }
  }
  // The optimiser's surfaces: less flat + outliers together at 0.4 m (LeGO-LOAM's surfTotalLastDS)
  std::vector<Eigen::Vector3f> corners, surfaces, outliers;
  scanToMapClouds(corners, surfaces, outliers);
  if (!outliers.empty())
  {
    surfaces.insert(surfaces.end(), outliers.begin(), outliers.end());
    surfaces = vineslam_core::voxelCentroids(surfaces, scan_to_map_map_config_.surface_leaf_);
  }
  last_scan_to_map_ = scan_to_map_->optimize(corners, surfaces, toIsometry(start), scan_to_map_map_->corners(), scan_to_map_map_->surfaces());
  const vineslam_core::Pose optimised = fromIsometry(last_scan_to_map_.pose_);
  last_scan_to_map_correction_ = vineslam_core::Pose(optimised.x_ - start.x_, optimised.y_ - start.y_, optimised.z_ - start.z_, std::remainder(optimised.R_ - start.R_, 2.0f * static_cast<float>(M_PI)),
                                                     std::remainder(optimised.P_ - start.P_, 2.0f * static_cast<float>(M_PI)), std::remainder(optimised.Y_ - start.Y_, 2.0f * static_cast<float>(M_PI)));
  // S3: the particles follow the optimised pose (rigidly, spread preserved), before the mapping and
  // the keyframes of this update
  if (scan_to_map_mode_ == ScanToMapMode::APPLY && last_scan_to_map_.optimised_)
  {
    const vineslam_core::Pose& d = last_scan_to_map_correction_;
    const bool plausible = std::hypot(d.x_, d.y_) <= scan_to_map_max_correction_xy_ && std::abs(d.R_) <= scan_to_map_max_correction_angle_ && std::abs(d.P_) <= scan_to_map_max_correction_angle_ && std::abs(d.Y_) <= scan_to_map_max_correction_angle_;
    if (plausible)
    {
      const float g = static_cast<float>(scan_to_map_gain_);
      const vineslam_core::Pose target(start.x_ + g * d.x_, start.y_ + g * d.y_, start.z_ + g * d.z_, start.R_ + g * d.R_, start.P_ + g * d.P_, start.Y_ + g * d.Y_);
      particle_filter_->applyCorrection(start, target);
      ++scan_to_map_applied_;
    }
    else
    {
      ++scan_to_map_rejected_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "scan_to_map: correction rejected (%.3f m, roll %.4f pitch %.4f yaw %.4f rad)", std::hypot(d.x_, d.y_), d.R_, d.P_, d.Y_);
    }
  }
  if (last_scan_to_map_.optimised_)
  {
    ++scan_to_map_count_;
    scan_to_map_degenerate_ += last_scan_to_map_.degenerate_ ? 1 : 0;
    scan_to_map_sum_dyaw_ += last_scan_to_map_correction_.Y_;
    scan_to_map_sum_dz_ += last_scan_to_map_correction_.z_;
  }
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = timestamp;
  msg.header.frame_id = core_params_.world_frame_id_;
  const Eigen::Quaternionf q(last_scan_to_map_.pose_.linear());
  msg.pose.position.x = last_scan_to_map_.pose_.translation().x();
  msg.pose.position.y = last_scan_to_map_.pose_.translation().y();
  msg.pose.position.z = last_scan_to_map_.pose_.translation().z();
  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();
  scan_to_map_pose_publisher_->publish(msg);
}

std::string VineSLAMLocalization::generateStatsJson() const
{
  auto pf_stats = particle_filter_->getStats();

  std::ostringstream json;
  json << std::fixed << std::setprecision(3);
  json << "{";
  json << "\"processed_updates\":" << processed_updates_ << ",";
  json << "\"successful_updates\":" << successful_updates_ << ",";
  json << "\"resamples\":" << pf_stats.resample_count_ << ",";
  json << "\"ess\":" << pf_stats.effective_sample_size_ / static_cast<float>(std::max<size_t>(1, pf_config_.num_particles_)) << ",";
  json << "\"spread_yaw\":" << std::setprecision(7) << pf_stats.pose_uncertainty_.Y_ << std::setprecision(3) << ",";
  json << "\"success_rate\":" << (processed_updates_ > 0 ? (double)successful_updates_ / processed_updates_ : 0.0) << ",";
  json << "\"last_processing_time_ms\":" << last_processing_time_ << ",";
  {
    // Resident memory of the process (memory must not grow with time, v3 S5)
    std::ifstream statm("/proc/self/statm");
    long pages_total = 0, pages_resident = 0;
    statm >> pages_total >> pages_resident;
    json << "\"rss_mb\":" << static_cast<double>(pages_resident) * static_cast<double>(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0) << ",";
  }
  json << "\"pose_uncertainty\":{";
  json << "\"x\":" << pf_stats.pose_uncertainty_.x_ << ",";
  json << "\"y\":" << pf_stats.pose_uncertainty_.y_ << ",";
  json << "\"yaw\":" << pf_stats.pose_uncertainty_.Y_;
  json << "},";
  json << "\"weight_stats\":{";
  json << "\"min\":" << pf_stats.min_weight_ << ",";
  json << "\"max\":" << pf_stats.max_weight_ << ",";
  json << "\"variance\":" << pf_stats.weight_variance_;
  json << "}";
  if (lidar_model_ && (lidar_config_.correspondence_diagnostics_ || lidar_config_.likelihood_ == vineslam_core::LiDARLikelihood::POINT_TO_PLANE))
  {
    const auto& d = lidar_model_->getCorrespondenceDiagnostics();
    auto kind = [&json](const char* name, const vineslam_core::CorrespondenceKindStats& k) {
      json << "\"" << name << "\":{\"queried\":" << k.queried_ << ",\"matched\":" << k.matched_ << ",\"outside_map\":" << k.outside_map_ << ",\"few_neighbours\":" << k.few_neighbours_ << ",\"degenerate\":" << k.degenerate_
           << ",\"too_thick\":" << k.too_thick_ << ",\"median_thickness\":" << std::setprecision(4) << k.median_thickness_ << std::setprecision(3);
      // Per range band (0-3, 3-5, 5-10, 10-20, >20 m from the robot)
      auto band = [&json](const char* key, const size_t* v) {
        json << ",\"" << key << "\":[";
        for (int b = 0; b < vineslam_core::CorrespondenceKindStats::RANGE_BANDS; ++b)
        {
          json << (b ? "," : "") << v[b];
        }
        json << "]";
      };
      json << ",\"by_range\":{";
      json << "\"bands_m\":[0,3,5,10,20]";
      band("queried", k.queried_by_range_);
      band("matched", k.matched_by_range_);
      band("few_neighbours", k.few_neighbours_by_range_);
      band("too_thick", k.too_thick_by_range_);
      json << "}}";
    };
    json << ",\"lidar_correspondences\":{";
    json << "\"updates\":" << d.updates_ << ",";
    kind("corners", d.build_.corners_);
    json << ",";
    kind("planars", d.build_.planars_);
    json << ",";
    kind("ground", d.build_.ground_);
    json << ",\"spread_xy\":" << std::setprecision(5) << d.spread_xy_ << ",\"spread_yaw\":" << std::setprecision(7) << d.spread_yaw_ << std::setprecision(3);
    json << ",\"check\":{\"features\":" << d.check_.features_ << ",\"pairs\":" << d.check_.pairs_ << ",\"agree\":" << d.check_.agree_ << ",\"differ\":" << d.check_.differ_ << ",\"particle_failed\":" << d.check_.particle_failed_
         << std::setprecision(4) << ",\"residual_diff_p50\":" << d.check_.residual_diff_p50_ << ",\"residual_diff_p95\":" << d.check_.residual_diff_p95_ << ",\"residual_diff_max\":" << d.check_.residual_diff_max_ << std::setprecision(3)
         << ",\"by_kind\":{";
    const char* kind_names[3] = { "corners", "planars", "ground" };
    for (int k = 0; k < 3; ++k)
    {
      json << (k ? "," : "") << "\"" << kind_names[k] << "\":{\"pairs\":" << d.check_.pairs_by_kind_[k] << ",\"agree\":" << d.check_.agree_by_kind_[k] << ",\"particle_failed\":" << d.check_.failed_by_kind_[k] << "}";
    }
    json << "}}";
    json << ",\"used\":" << d.used_ << std::setprecision(4) << ",\"tempering\":" << d.tempering_ << ",\"ess\":" << d.ess_ << ",\"outlier_fraction\":" << d.outlier_fraction_ << ",\"median_residual\":" << d.median_residual_ << std::setprecision(3);
    json << ",\"build_time_ms\":" << d.build_time_ms_ << ",\"check_time_ms\":" << d.check_time_ms_ << ",\"weighting_time_ms\":" << d.weighting_time_ms_;
    json << "}";
  }
  if (sync_features_)
  {
    const auto& a = scan_assembler_.getStats();
    json << ",\"lidar_sync\":{\"scans\":" << a.taken_ << ",\"completed\":" << a.completed_ << ",\"incomplete\":" << a.incomplete_ << ",\"skipped\":" << a.skipped_ << ",\"out_of_order\":" << a.out_of_order_ << ",\"waits\":" << sync_stats_.waits_
         << ",\"aligned\":" << sync_stats_.aligned_ << ",\"unaligned\":" << sync_stats_.unaligned_ << std::setprecision(5) << ",\"age_ms\":" << sync_stats_.age_ms_ << ",\"align_dxy\":" << sync_stats_.align_dxy_
         << ",\"align_dyaw\":" << sync_stats_.align_dyaw_ << std::setprecision(3) << "}";
  }
  if (planar_source_ == PlanarSource::LESS_FLAT)
  {
    json << ",\"planars\":{\"less_flat\":" << planars_input_ << ",\"kept\":" << planars_kept_ << "}";
  }
  if (keyframe_selector_)
  {
    const vineslam_core::Pose pose = particle_filter_->getEstimatedPose();
    size_t on_file = 0;
    if (keyframe_clouds_)
    {
      for (const auto& kv : keyframe_clouds_->nodes())
      {
        on_file += keyframe_clouds_->isOnFile(kv.first) ? 1 : 0;
      }
    }
    json << ",\"keyframes\":{\"count\":" << keyframes_.size() << ",\"resident_scans\":" << (keyframe_clouds_ ? keyframe_clouds_->residentKeyframes() : 0) << ",\"nodes\":" << (keyframe_clouds_ ? keyframe_clouds_->nodes().size() : 0)
         << ",\"nodes_on_file\":" << on_file << ",\"postponed\":" << keyframes_postponed_ << std::setprecision(4) << ",\"distance_since_last\":" << keyframe_selector_->distanceSinceLast(pose)
         << ",\"rotation_since_last\":" << keyframe_selector_->rotationSinceLast(pose) << std::setprecision(3) << "}";
  }
#ifdef VINESLAM_WITH_GTSAM
  if (pose_graph_ && pose_graph_->size() > 0)
  {
    const auto& g = pose_graph_->getStats();
    const vineslam_core::Pose last = pose_graph_->estimate(pose_graph_->size() - 1);
    const vineslam_core::Pose& pf = keyframes_.at(pose_graph_->size() - 1).pose_;
    json << ",\"graph\":{\"nodes\":" << g.nodes_ << ",\"pf_edges\":" << g.pf_edges_ << ",\"attitude\":" << g.attitude_factors_ << ",\"gnss\":" << g.gnss_factors_ << std::setprecision(4) << ",\"error\":" << g.error_
         << ",\"loops\":{\"attempts\":" << loop_attempts_ << ",\"accepted\":" << loop_accepted_ << ",\"rejected_fitness\":" << loop_rejected_fitness_ << ",\"rejected_degenerate\":" << loop_rejected_degenerate_
         << ",\"rejected_implausible\":" << loop_rejected_implausible_ << ",\"failed\":" << loop_failed_ << ",\"last_fitness\":" << loop_last_fitness_ << ",\"last_correction\":" << loop_last_correction_ << "}"
         << ",\"update_ms\":" << g.last_update_ms_ << ",\"corrections\":" << backend_corrections_ << ",\"corrections_limited\":" << backend_corrections_limited_ << ",\"last_correction_xy\":" << backend_last_correction_xy_
         << ",\"last_correction_yaw\":" << backend_last_correction_yaw_ << ",\"last_dx\":" << last.x_ - pf.x_ << ",\"last_dy\":" << last.y_ - pf.y_ << ",\"last_dz\":" << last.z_ - pf.z_
         << ",\"last_dyaw\":" << std::remainder(last.Y_ - pf.Y_, 2.0 * M_PI) << std::setprecision(3) << "}";
  }
#endif
  if (ground_estimator_)
  {
    const auto& r = last_ground_;
    const char* outcome_names[5] = { "accepted", "few_correspondences", "all_degenerate", "too_large", "cost_increased" };
    json << ",\"ground\":{\"count\":" << ground_count_ << ",\"outcome\":\"" << outcome_names[static_cast<int>(r.outcome_)] << "\",\"outcomes\":{";
    for (int k = 0; k < 5; ++k)
    {
      json << (k ? "," : "") << "\"" << outcome_names[k] << "\":" << ground_outcomes_[k];
    }
    json << "}" << std::setprecision(6) << ",\"z0\":" << r.initial_pose_.z_ << ",\"roll0\":" << r.initial_pose_.R_ << ",\"pitch0\":" << r.initial_pose_.P_;
    json << std::setprecision(5) << ",\"dz\":" << r.dz_ << ",\"droll\":" << r.droll_ << ",\"dpitch\":" << r.dpitch_ << ",\"std\":[" << r.std_(0) << "," << r.std_(1) << "," << r.std_(2) << "]";
    json << std::setprecision(4) << ",\"degenerate\":" << r.degenerate_dirs_ << ",\"used\":" << r.used_ << std::setprecision(3) << ",\"time_ms\":" << r.time_ms_ << "}";
  }
  if (scan_to_map_)
  {
    const auto& r = last_scan_to_map_;
    const auto& d = last_scan_to_map_correction_;
    const double n = static_cast<double>(std::max<size_t>(1, scan_to_map_count_));
    json << ",\"scan_to_map\":{\"count\":" << scan_to_map_count_ << ",\"applied\":" << scan_to_map_applied_ << ",\"rejected\":" << scan_to_map_rejected_ << ",\"no_map\":" << scan_to_map_no_map_ << ",\"degenerate_count\":" << scan_to_map_degenerate_
         << ",\"keyframes\":" << scan_to_map_map_->keyframes() << ",\"global_map_ms\":" << scan_to_map_global_ms_ << ",\"map_corners\":" << scan_to_map_map_->corners().size() << ",\"map_surfaces\":" << scan_to_map_map_->surfaces().size()
         << ",\"optimised\":" << (r.optimised_ ? "true" : "false") << ",\"converged\":" << (r.converged_ ? "true" : "false") << ",\"degenerate\":" << (r.degenerate_ ? "true" : "false") << ",\"iterations\":" << r.iterations_
         << ",\"corners\":" << r.corner_correspondences_ << ",\"surfaces\":" << r.surface_correspondences_ << std::setprecision(5) << ",\"dx\":" << d.x_ << ",\"dy\":" << d.y_ << ",\"dz\":" << d.z_ << ",\"droll\":" << d.R_ << ",\"dpitch\":" << d.P_
         << ",\"dyaw\":" << d.Y_ << ",\"mean_dyaw\":" << scan_to_map_sum_dyaw_ / n << ",\"mean_dz\":" << scan_to_map_sum_dz_ / n << ",\"min_eigenvalue\":" << r.eigenvalues_(0) << std::setprecision(3) << ",\"time_ms\":" << r.time_ms_ << "}";
  }
  if (pose_refiner_)
  {
    const auto& r = last_refinement_;
    const char* outcome_names[5] = { "accepted", "few_correspondences", "all_degenerate", "too_large", "cost_increased" };
    json << ",\"refinement\":{\"count\":" << refinement_count_ << ",\"outcome\":\"" << outcome_names[static_cast<int>(r.outcome_)] << "\",\"outcomes\":{";
    for (int k = 0; k < 5; ++k)
    {
      json << (k ? "," : "") << "\"" << outcome_names[k] << "\":" << refinement_outcomes_[k];
    }
    json << "}" << std::setprecision(6) << ",\"x0\":" << r.initial_pose_.x_ << ",\"y0\":" << r.initial_pose_.y_ << ",\"yaw0\":" << r.initial_pose_.Y_;
    json << std::setprecision(5) << ",\"dx\":" << r.dx_ << ",\"dy\":" << r.dy_ << ",\"dyaw\":" << r.dyaw_ << ",\"std\":[" << r.std_(0) << "," << r.std_(1) << "," << r.std_(2) << "]";
    json << std::setprecision(4) << ",\"weak_dir_heading\":" << r.weak_dir_heading_ << ",\"degenerate\":" << r.degenerate_dirs_ << ",\"iterations\":" << r.iterations_ << ",\"used\":" << r.used_;
    json << ",\"cost0\":" << r.initial_cost_ << ",\"cost\":" << r.final_cost_ << ",\"cluster_mass\":" << last_refinement_cluster_mass_ << std::setprecision(3) << ",\"time_ms\":" << r.time_ms_ << "}";
  }
  json << "}";

  return json.str();
}

bool VineSLAMLocalization::shouldPublishUpdate() const
{
  if (last_publish_time_.nanoseconds() == 0)
  {
    return true;
  }

  rclcpp::Time current_time = this->now();
  double elapsed_seconds = (current_time - last_publish_time_).seconds();
  return elapsed_seconds >= (1.0 / config_.max_publish_rate_);
}

}  // namespace vineslam_ros

// ============================================================================
// MAIN
// ============================================================================

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try
  {
    auto node = std::make_shared<vineslam_ros::VineSLAMLocalization>();
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("vineslam_localization"), "Exception: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
