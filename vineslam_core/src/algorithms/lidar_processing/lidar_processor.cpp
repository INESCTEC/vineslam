#include <vineslam_core/algorithms/lidar_processing/lidar_processor.h>
#include <vineslam_core/utils/constants.h>

#include <chrono>
#include <stdexcept>

namespace vineslam_core
{

// LidarProcessorConfig Implementation
LidarProcessorConfig LidarProcessorConfig::createForLidarType(const std::string& lidar_type)
{
  LidarProcessorConfig config;
  config.lidar_type_ = lidar_type;

  if (lidar_type == "Velodyne")
  {
    // Velodyne configuration
    config.range_config_.vertical_scans_ = 16;
    config.range_config_.horizontal_scans_ = 1800;
    config.range_config_.vertical_angle_bottom_ = (15.0f + 0.1f) * constants::DEGREE_TO_RAD;
    config.range_config_.ang_res_x_ = 0.2f * constants::DEGREE_TO_RAD;
    config.range_config_.ang_res_y_ = 2.0f * constants::DEGREE_TO_RAD;

    config.ground_config_.ground_scan_idx_ = 7;
    config.segmentation_config_.plane_angle_threshold_ = 60.0f * constants::DEGREE_TO_RAD;
  }
  else if (lidar_type == "Robosense")
  {
    // Robosense configuration
    config.range_config_.vertical_scans_ = 32;
    config.range_config_.horizontal_scans_ = 1800;
    config.range_config_.vertical_angle_bottom_ = 55.0f * constants::DEGREE_TO_RAD;
    config.range_config_.ang_res_x_ = (360.0f / 1800) * constants::DEGREE_TO_RAD;
    config.range_config_.ang_res_y_ = (70.0f / 31) * constants::DEGREE_TO_RAD;

    config.ground_config_.ground_scan_idx_ = 20;
    config.segmentation_config_.plane_angle_threshold_ = 40.0f * constants::DEGREE_TO_RAD;
  }
  else if (lidar_type == "Ouster")
  {
    // Ouster configuration
    config.range_config_.vertical_scans_ = 64;
    config.range_config_.horizontal_scans_ = 2048;
    config.range_config_.vertical_angle_bottom_ = 21.1f * constants::DEGREE_TO_RAD;
    config.range_config_.ang_res_x_ = (360.0f / 2048) * constants::DEGREE_TO_RAD;
    config.range_config_.ang_res_y_ = (42.37f / 63) * constants::DEGREE_TO_RAD;

    config.ground_config_.ground_scan_idx_ = 15;
    config.segmentation_config_.plane_angle_threshold_ = 40.0f * constants::DEGREE_TO_RAD;
  }
  else
  {
    throw std::invalid_argument("Unsupported LiDAR type: " + lidar_type);
  }

  return config;
}

LidarProcessorConfig LidarProcessorConfig::createFromParams(const Parameters& params, const std::string& lidar_type)
{
  LidarProcessorConfig config = createForLidarType(lidar_type);

  // Override with parameters from SLAM system
  config.range_config_.robot_dim_x_ = params.robot_dim_x_;
  config.range_config_.robot_dim_y_ = params.robot_dim_y_;

  config.segmentation_config_.extract_vertical_planes_ = params.use_vertical_planes_;

  // Set sensor transform from parameters (if available)
  // These would typically come from robot configuration
  config.sensor_to_base_x_ = 0.0f;      // params.laser2base_x_
  config.sensor_to_base_y_ = 0.0f;      // params.laser2base_y_
  config.sensor_to_base_z_ = 0.0f;      // params.laser2base_z_
  config.sensor_to_base_roll_ = 0.0f;   // params.laser2base_roll_
  config.sensor_to_base_pitch_ = 0.0f;  // params.laser2base_pitch_
  config.sensor_to_base_yaw_ = 0.0f;    // params.laser2base_yaw_

  return config;
}

// LidarProcessingResult Implementation

LidarProcessingResult::LidarProcessingResult() : range_image_(16, 1800)
{
}

LidarProcessingResult::LidarProcessingResult(int vertical_scans, int horizontal_scans) : range_image_(vertical_scans, horizontal_scans)
{
}

void LidarProcessingResult::reset(int vertical_scans, int horizontal_scans)
{
  range_image_ = RangeImage(vertical_scans, horizontal_scans);
  ground_result_.reset(vertical_scans, horizontal_scans);
  segmentation_result_.reset(vertical_scans, horizontal_scans);
  feature_result_.reset();
  success_ = false;
  processing_time_ms_ = 0.0;
}

size_t LidarProcessingResult::getTotalFeatureCount() const
{
  return feature_result_.corner_count_ + feature_result_.planar_count_;
}

// LidarProcessor Implementation
LidarProcessor::LidarProcessor(const LidarProcessorConfig& config) : config_(config), stats_{}
{
  initializeComponents();
  updateSensorTransform();
}

LidarProcessor::LidarProcessor(const Parameters& params, const std::string& lidar_type) : config_(LidarProcessorConfig::createFromParams(params, lidar_type)), stats_{}
{
  initializeComponents();
  updateSensorTransform();
}

bool LidarProcessor::processPointCloud(const std::vector<Point>& input_cloud, LidarProcessingResult& result)
{
  return processPointCloud(input_cloud, nullptr, result);
}

void LidarProcessor::setRingGeometry(const RingGeometry& geometry, int horizontal_scans)
{
  config_.range_config_.vertical_scans_ = geometry.rings_;
  config_.range_config_.horizontal_scans_ = horizontal_scans;
  config_.range_config_.ang_res_x_ = constants::M_2PI / static_cast<float>(horizontal_scans);
  config_.range_config_.ang_res_y_ = geometry.ang_res_y_;
  config_.range_config_.ring_to_row_ = geometry.ring_to_row_;
  config_.ground_config_.ground_scan_idx_ = geometry.ground_rows_;
  initializeComponents();
  applyDenseSets();  // the outlier rows follow the ground rows
  plane_segmentor_->setAngularResolution(config_.range_config_.ang_res_x_, geometry.ang_res_y_);
}

bool LidarProcessor::processPointCloud(const std::vector<Point>& input_cloud, const std::vector<int>* rings, LidarProcessingResult& result)
{
  auto start_time = std::chrono::high_resolution_clock::now();

  // Reset result
  result.reset(config_.range_config_.vertical_scans_, config_.range_config_.horizontal_scans_);

  // Validate input
  if (!validateInputCloud(input_cloud))
  {
    std::cout << "[WARN] validateInputCloud() failed\n" << std::flush;
    return false;
  }

  try
  {
    // Step 1: Range image projection
    if (!(rings ? range_projector_->projectToRangeImage(input_cloud, *rings, result.range_image_) : range_projector_->projectToRangeImage(input_cloud, result.range_image_)))
    {
      std::cout << "[WARN] range_projector_->projectToRangeImage() failed\n" << std::flush;
      return false;
    }
    // Step 2: Ground detection
    if (!ground_detector_->detectGroundPlane(result.range_image_, result.ground_result_))
    {
      std::cout << "[WARN] ground_detector_->detectGroundPlane() failed\n" << std::flush;
      return false;
    }

    // Step 3: Plane segmentation
    if (!plane_segmentor_->segmentPlanes(result.range_image_, result.ground_result_, result.segmentation_result_))
    {
      std::cout << "[WARN] plane_segmentor_->segmentPlanes() failed\n" << std::flush;
      return false;
    }

    // Step 4: Feature extraction using organized structure
    if (!feature_extractor_->extractFeatures(result.segmentation_result_.segmented_points_, result.segmentation_result_.cloud_info_, result.feature_result_))
    {
      std::cout << "[WARN] feature_extractor_->extractFeatures() failed\n" << std::flush;
      return false;
    }

    // Step 5: Apply coordinate transformations
    applyCoordinateTransforms(result);

    result.success_ = true;
  }
  catch (const std::exception& e)
  {
    std::cout << "[WARN] feature_extractor exception " << e.what() << std::endl << std::flush;
    result.success_ = false;
    return false;
  }

  // Calculate processing time
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  result.processing_time_ms_ = duration.count() / 1000.0;

  // Update statistics
  updateStats(result);

  return result.success_;
}

bool LidarProcessor::extractFeatures(const std::vector<Point>& input_cloud, std::vector<Corner>& corner_features, std::vector<Planar>& planar_features, std::vector<Planar>& planar_features_less_flat, SemiPlane& ground_plane)
{
  static const std::vector<int> no_rings;
  return extractFeatures(input_cloud, no_rings, corner_features, planar_features, planar_features_less_flat, ground_plane);
}

bool LidarProcessor::extractFeatures(const std::vector<Point>& input_cloud, const std::vector<int>& rings, std::vector<Corner>& corner_features, std::vector<Planar>& planar_features, std::vector<Planar>& planar_features_less_flat,
                                     SemiPlane& ground_plane, DenseFeatureSets* dense)
{
  LidarProcessingResult result;

  if (!processPointCloud(input_cloud, rings.empty() ? nullptr : &rings, result))
  {
    std::cout << "[WARN] processPointCloud() failed\n" << std::flush;
    return false;
  }

  // Extract results
  corner_features = result.feature_result_.corner_features_;
  planar_features = result.feature_result_.planar_features_;
  planar_features_less_flat = result.feature_result_.planar_less_flat_;
  ground_plane = result.ground_result_.ground_plane_;
  if (dense)
  {
    dense->less_sharp_ = result.feature_result_.corner_less_sharp_;
    dense->outliers_ = result.segmentation_result_.outlier_points_;
    dense->less_flat_ = result.feature_result_.less_flat_ground_;
  }

  return true;
}

void LidarProcessor::setDenseSets(bool enable)
{
  dense_sets_ = enable;
  applyDenseSets();
}

void LidarProcessor::applyDenseSets()
{
  // Dense sets: 20 less-sharp edges per sub-region; outliers above the ground rows (groundScanInd)
  config_.feature_config_.less_sharp_per_region_ = dense_sets_ ? 20 : 0;
  config_.feature_config_.less_flat_ground_ = dense_sets_;
  config_.ground_config_.ground_mask_angle_threshold_ = dense_sets_ ? 10.0f * constants::DEGREE_TO_RAD : 0.0f;
  ground_detector_->updateConfig(config_.ground_config_);
  config_.segmentation_config_.outlier_min_row_ = dense_sets_ ? config_.ground_config_.ground_scan_idx_ + 1 : -1;
  feature_extractor_->updateConfig(config_.feature_config_);
  plane_segmentor_->updateConfig(config_.segmentation_config_);
}

bool LidarProcessor::extractFeaturesWithPlanes(const std::vector<Point>& input_cloud, std::vector<Corner>& corner_features, std::vector<Planar>& planar_features, std::vector<SemiPlane>& vertical_planes, SemiPlane& ground_plane)
{
  LidarProcessingResult result;

  if (!processPointCloud(input_cloud, result))
  {
    return false;
  }

  // Extract results
  corner_features = result.feature_result_.corner_features_;
  planar_features = result.feature_result_.planar_features_;
  vertical_planes = result.segmentation_result_.vertical_planes_;
  ground_plane = result.ground_result_.ground_plane_;

  return true;
}

void LidarProcessor::updateConfig(const LidarProcessorConfig& config)
{
  config_ = config;
  initializeComponents();
  updateSensorTransform();
}

LidarProcessor::ProcessingStats LidarProcessor::getProcessingStats() const
{
  return stats_;
}

void LidarProcessor::resetStats()
{
  stats_ = ProcessingStats{};
}

void LidarProcessor::initializeComponents()
{
  // Initialize all processing components with their respective configurations
  range_projector_ = std::make_unique<RangeProjector>(config_.range_config_);
  ground_detector_ = std::make_unique<GroundDetector>(config_.ground_config_);
  plane_segmentor_ = std::make_unique<PlaneSegmentor>(config_.segmentation_config_);
  feature_extractor_ = std::make_unique<FeatureExtractor>(config_.feature_config_);
}

void LidarProcessor::updateSensorTransform()
{
  // Create transformation from sensor to base frame
  Pose sensor_pose(config_.sensor_to_base_x_, config_.sensor_to_base_y_, config_.sensor_to_base_z_, config_.sensor_to_base_roll_, config_.sensor_to_base_pitch_, config_.sensor_to_base_yaw_);

  std::array<float, 9> rotation_matrix{};
  sensor_pose.toRotMatrix(rotation_matrix);

  std::array<float, 3> translation = { sensor_pose.x_, sensor_pose.y_, sensor_pose.z_ };

  sensor_transform_ = Tf(rotation_matrix, translation).inverse();
}

void LidarProcessor::applyCoordinateTransforms(LidarProcessingResult& result)
{
  // Transform ground detection results
  ground_detector_->transformGroundPlane(result.ground_result_, sensor_transform_);

  // Transform segmentation results
  plane_segmentor_->transformSegmentationResult(result.segmentation_result_, sensor_transform_);

  // Transform feature extraction results
  feature_extractor_->transformFeatures(result.feature_result_, sensor_transform_);
}

void LidarProcessor::updateStats(const LidarProcessingResult& result)
{
  stats_.total_processed_clouds_++;

  // Update average processing time
  double total_time = stats_.avg_processing_time_ms_ * (stats_.total_processed_clouds_ - 1) + result.processing_time_ms_;
  stats_.avg_processing_time_ms_ = total_time / stats_.total_processed_clouds_;

  // Update average feature count
  size_t feature_count = result.getTotalFeatureCount();
  size_t total_features = stats_.avg_feature_count_ * (stats_.total_processed_clouds_ - 1) + feature_count;
  stats_.avg_feature_count_ = total_features / stats_.total_processed_clouds_;

  // Update average ground points
  double total_ground = stats_.avg_ground_points_ * (stats_.total_processed_clouds_ - 1) + result.ground_result_.ground_point_count_;
  stats_.avg_ground_points_ = total_ground / stats_.total_processed_clouds_;
}

bool LidarProcessor::validateInputCloud(const std::vector<Point>& input_cloud) const
{
  if (input_cloud.empty())
  {
    return false;
  }

  // Check for minimum number of points
  if (input_cloud.size() < 100)
  {
    return false;
  }

  // Basic sanity checks
  size_t valid_points = 0;
  for (const auto& point : input_cloud)
  {
    float range = point.norm3D();
    if (range > 0.1f && range < config_.range_config_.max_range_)
    {
      valid_points++;
    }
  }

  // Require at least 50% valid points
  return (valid_points >= input_cloud.size() / 2);
}

void LidarProcessor::setDefaultConfigForLidarType(const std::string& lidar_type, LidarProcessorConfig& config)
{
  // This function is called by the factory methods
  // Implementation is already covered in createForLidarType
  config = LidarProcessorConfig::createForLidarType(lidar_type);
}

// Factory Functions
std::unique_ptr<LidarProcessor> createLidarProcessor(const std::string& lidar_type)
{
  try
  {
    LidarProcessorConfig config = LidarProcessorConfig::createForLidarType(lidar_type);
    return std::make_unique<LidarProcessor>(config);
  }
  catch (const std::exception& e)
  {
    return nullptr;
  }
}

std::unique_ptr<LidarProcessor> createLidarProcessor(const Parameters& params, const std::string& lidar_type)
{
  try
  {
    LidarProcessorConfig config = LidarProcessorConfig::createFromParams(params, lidar_type);
    return std::make_unique<LidarProcessor>(config);
  }
  catch (const std::exception& e)
  {
    return nullptr;
  }
}

}  // namespace vineslam_core
