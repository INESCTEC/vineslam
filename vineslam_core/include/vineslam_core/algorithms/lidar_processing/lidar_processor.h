/**
 * @file lidar_processor.h
 * @brief Main orchestrator for omnidirectional LiDAR processing pipeline
 */

#pragma once

#include <vineslam_core/algorithms/lidar_processing/range_projector.h>
#include <vineslam_core/algorithms/lidar_processing/ring_geometry.h>
#include <vineslam_core/algorithms/lidar_processing/ground_detector.h>
#include <vineslam_core/algorithms/lidar_processing/plane_segmentor.h>
#include <vineslam_core/algorithms/lidar_processing/feature_extractor.h>
#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/params.h>

#include <memory>
#include <string>

namespace vineslam_core
{

/**
 * @brief Complete configuration for LiDAR processing pipeline
 */
struct LidarProcessorConfig
{
  /// @brief LiDAR sensor type ("Velodyne", "Robosense", "Ouster")
  std::string lidar_type_ = "Velodyne";

  /// @brief Range projector configuration
  RangeProjectorConfig range_config_;

  /// @brief Ground detector configuration
  GroundDetectorConfig ground_config_;

  /// @brief Plane segmentor configuration
  PlaneSegmentorConfig segmentation_config_;

  /// @brief Feature extractor configuration
  FeatureExtractorConfig feature_config_;

  /// @brief Sensor-to-base transformation
  float sensor_to_base_x_ = 0.0f;
  float sensor_to_base_y_ = 0.0f;
  float sensor_to_base_z_ = 0.0f;
  float sensor_to_base_roll_ = 0.0f;
  float sensor_to_base_pitch_ = 0.0f;
  float sensor_to_base_yaw_ = 0.0f;

  /**
   * @brief Create default configuration for specific LiDAR type
   * @param lidar_type LiDAR sensor type
   * @return Default configuration for specified sensor
   */
  static LidarProcessorConfig createForLidarType(const std::string& lidar_type);

  /**
   * @brief Create configuration from SLAM parameters
   * @param params SLAM parameters structure
   * @param lidar_type LiDAR sensor type
   * @return Configuration derived from parameters
   */
  static LidarProcessorConfig createFromParams(const Parameters& params, const std::string& lidar_type);
};

/**
 * @brief Complete LiDAR processing results
 */
/** @brief Dense feature sets of the scan-to-map optimisation, extracted besides the v2 features (LidarProcessor::setDenseSets()) */
struct DenseFeatureSets
{
  std::vector<Corner> less_sharp_;  ///< Less-sharp edges, including the corner features
  std::vector<Point> outliers_;     ///< Points of the rejected segments above the ground rows
  std::vector<Planar> less_flat_;   ///< Every point that is not an edge, ground included (ground mask)
};

struct LidarProcessingResult
{
  /// @brief Range image representation
  RangeImage range_image_;

  /// @brief Ground detection results
  GroundDetectionResult ground_result_;

  /// @brief Plane segmentation results
  SegmentationResult segmentation_result_;

  /// @brief Feature extraction results
  FeatureExtractionResult feature_result_;

  /// @brief Processing success flag
  bool success_ = false;

  /// @brief Processing time (milliseconds)
  double processing_time_ms_ = 0.0;

  /**
   * @brief Default constructor - initializes with default parameters
   */
  LidarProcessingResult();

  /**
   * @brief Constructor with specific dimensions
   * @param vertical_scans Number of vertical scan lines
   * @param horizontal_scans Number of horizontal scan points
   */
  LidarProcessingResult(int vertical_scans, int horizontal_scans);

  /**
   * @brief Reset all results
   * @param vertical_scans Number of vertical scan lines
   * @param horizontal_scans Number of horizontal scan points
   */
  void reset(int vertical_scans, int horizontal_scans);

  /**
   * @brief Get total number of extracted features
   * @return Sum of corner and planar features
   */
  size_t getTotalFeatureCount() const;
};

/**
 * @brief Main orchestrator for omnidirectional LiDAR processing pipeline
 *
 * Coordinates the complete processing pipeline from raw point cloud to
 * extracted features. Manages the sequence of range projection, ground
 * detection, plane segmentation, and feature extraction while handling
 * coordinate transformations and providing comprehensive results.
 */
class LidarProcessor
{
public:
  /**
   * @brief Constructor with configuration
   * @param config Complete LiDAR processing configuration
   */
  explicit LidarProcessor(const LidarProcessorConfig& config);

  /**
   * @brief Constructor with SLAM parameters and LiDAR type
   * @param params SLAM parameters
   * @param lidar_type LiDAR sensor type
   */
  LidarProcessor(const Parameters& params, const std::string& lidar_type);

  /**
   * @brief Destructor
   */
  ~LidarProcessor() = default;

  /**
   * @brief Process point cloud through complete pipeline
   * @param input_cloud Raw input point cloud
   * @param result Output processing results
   * @return True if processing successful
   */
  bool processPointCloud(const std::vector<Point>& input_cloud, LidarProcessingResult& result);

  /** @brief As processPointCloud(), with the ring of every point (see extractFeatures()) */
  bool processPointCloud(const std::vector<Point>& input_cloud, const std::vector<int>* rings, LidarProcessingResult& result);

  /**
   * @brief Simplified interface for feature extraction only
   * @param input_cloud Raw input point cloud
   * @param corner_features Output corner features
   * @param planar_features Output planar features
   * @param planar_features_less_flat Output planar featurer
   * @param ground_plane Output ground plane
   * @return True if processing successful
   */
  bool extractFeatures(const std::vector<Point>& input_cloud, std::vector<Corner>& corner_features, std::vector<Planar>& planar_features, std::vector<Planar>& planar_features_less_flat, SemiPlane& ground_plane);

  /**
   * @brief As extractFeatures(), with the ring of every point (lidar.ring_source field / organized)
   *
   * Rows of the range image come from the rings through the geometry set with setRingGeometry();
   * without it, the rings are ignored and the rows come from the point elevation (v2).
   */
  bool extractFeatures(const std::vector<Point>& input_cloud, const std::vector<int>& rings, std::vector<Corner>& corner_features, std::vector<Planar>& planar_features, std::vector<Planar>& planar_features_less_flat, SemiPlane& ground_plane,
                       struct DenseFeatureSets* dense = nullptr);

  /**
   * @brief Also extracts the dense sets: less-sharp edges (20 per sub-region), less flat with the
   *        ground and outlier cloud (rejected segments above the ground rows), for the scan-to-map
   *        optimisation (v3 S4)
   *
   * The less-sharp edges are marked as corners, so the planars and the less-flat
   * features change slightly when enabled. Off by default (v2).
   */
  void setDenseSets(bool enable);

  /**
   * @brief Uses a measured ring geometry: one image row per ring ordered by elevation, ground rows
   *        and vertical spacing from it, horizontal_scans columns
   */
  void setRingGeometry(const RingGeometry& geometry, int horizontal_scans);

  /**
   * @brief Simplified interface with vertical planes
   * @param input_cloud Raw input point cloud
   * @param corner_features Output corner features
   * @param planar_features Output planar features
   * @param vertical_planes Output vertical planes
   * @param ground_plane Output ground plane
   * @return True if processing successful
   */
  bool extractFeaturesWithPlanes(const std::vector<Point>& input_cloud, std::vector<Corner>& corner_features, std::vector<Planar>& planar_features, std::vector<SemiPlane>& vertical_planes, SemiPlane& ground_plane);

  /**
   * @brief Get current configuration
   * @return Current processor configuration
   */
  const LidarProcessorConfig& getConfig() const
  {
    return config_;
  }

  /**
   * @brief Update configuration parameters
   * @param config New configuration parameters
   */
  void updateConfig(const LidarProcessorConfig& config);

  /**
   * @brief Processing performance statistics structure
   */
  struct ProcessingStats
  {
    /// @brief Average processing time in milliseconds
    double avg_processing_time_ms_ = 0.0;
    /// @brief Total number of processed point clouds
    size_t total_processed_clouds_ = 0;
    /// @brief Average number of features extracted per cloud
    size_t avg_feature_count_ = 0;
    /// @brief Average number of ground points detected per cloud
    double avg_ground_points_ = 0.0;
  };

  /**
   * @brief Get processing statistics
   * @return Processing performance statistics
   */
  ProcessingStats getProcessingStats() const;

  /**
   * @brief Reset processing statistics
   */
  void resetStats();

private:
  /// @brief Complete processing configuration
  LidarProcessorConfig config_;

  bool dense_sets_ = false;  ///< setDenseSets()

  /// @brief Applies dense_sets_ to the extractor and segmentor configurations
  void applyDenseSets();

  /// @brief Range projector instance
  std::unique_ptr<RangeProjector> range_projector_;

  /// @brief Ground detector instance
  std::unique_ptr<GroundDetector> ground_detector_;

  /// @brief Plane segmentor instance
  std::unique_ptr<PlaneSegmentor> plane_segmentor_;

  /// @brief Feature extractor instance
  std::unique_ptr<FeatureExtractor> feature_extractor_;

  /// @brief Sensor-to-base transformation
  Tf sensor_transform_;

  /// @brief Processing statistics
  ProcessingStats stats_;

  /**
   * @brief Initialize all processing components
   */
  void initializeComponents();

  /**
   * @brief Update sensor transformation from config
   */
  void updateSensorTransform();

  /**
   * @brief Apply coordinate transformations to results
   * @param result Processing results to transform
   */
  void applyCoordinateTransforms(LidarProcessingResult& result);

  /**
   * @brief Update processing statistics
   * @param result Latest processing result
   */
  void updateStats(const LidarProcessingResult& result);

  /**
   * @brief Validate input point cloud
   * @param input_cloud Point cloud to validate
   * @return True if point cloud is valid for processing
   */
  bool validateInputCloud(const std::vector<Point>& input_cloud) const;

  /**
   * @brief Get default configuration for LiDAR type
   * @param lidar_type LiDAR sensor type
   * @param config Configuration to populate
   */
  void setDefaultConfigForLidarType(const std::string& lidar_type, LidarProcessorConfig& config);
};

/**
 * @brief Factory function to create LiDAR processor for specific sensor
 * @param lidar_type LiDAR sensor type
 * @return Configured LiDAR processor
 */
std::unique_ptr<LidarProcessor> createLidarProcessor(const std::string& lidar_type);

/**
 * @brief Factory function to create LiDAR processor from SLAM parameters
 * @param params SLAM parameters
 * @param lidar_type LiDAR sensor type
 * @return Configured LiDAR processor
 */
std::unique_ptr<LidarProcessor> createLidarProcessor(const Parameters& params, const std::string& lidar_type);

}  // namespace vineslam_core
