#include <vineslam_core/algorithms/odometry/lidar_odometry.h>

#include <chrono>
#include <iostream>

namespace vineslam_core
{

LidarOdometry::LidarOdometry(const LidarOdometryConfig& config) : config_(config), is_initialized_(false), last_incremental_pose_(0, 0, 0, 0, 0, 0), stats_()
{
  feature_matcher_ = std::make_unique<FeatureMatcher>(config_.matcher_config_);
  scan_optimizer_ = std::make_unique<ScanOptimizer>(config_.optimizer_config_);
  transform_accumulator_ = std::make_unique<TransformAccumulator>();
}

bool LidarOdometry::computeOdometry(const std::vector<Corner>& current_corners, const std::vector<Planar>& current_planars, LidarOdometryResult& result)
{
  auto start_time = std::chrono::high_resolution_clock::now();

  result = LidarOdometryResult();

  if (current_corners.empty() && current_planars.empty())
  {
    result.success_ = false;
    return false;
  }

  // First frame initialization
  if (!is_initialized_)
  {
    updatePreviousFrame(current_corners, current_planars);
    is_initialized_ = true;

    // Return identity transform for first frame
    result.success_ = true;
    result.incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
    result.accumulated_pose_ = Pose(0, 0, 0, 0, 0, 0);

    // Reset transform accumulator to ensure clean start
    transform_accumulator_->reset();

    stats_.total_frames_processed_++;
    stats_.successful_frames_++;

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    result.total_time_ms_ = duration.count() / 1000.0f;

    return true;
  }

  // Build KD-trees for previous frame
  feature_matcher_->buildKDTrees(previous_corners_, previous_planars_);

  // Get initial guess - ensure it starts small
  Pose initial_guess = getInitialGuess();

  // Find correspondences
  auto corresp_start = std::chrono::high_resolution_clock::now();

  std::vector<CornerCorrespondence> corner_corresp = feature_matcher_->findCornerCorrespondences(current_corners, previous_corners_, initial_guess);

  std::vector<PlanarCorrespondence> planar_corresp = feature_matcher_->findPlanarCorrespondences(current_planars, previous_planars_, initial_guess);

  // Validate correspondences
  if (!validateCorrespondences(corner_corresp, planar_corresp))
  {
    std::cout << "[LidarOdometry] Insufficient correspondences - updating frame anyway" << std::endl;

    // IMPORTANT: Update previous frame even on failure to prevent divergence
    // Use identity transform (no motion assumption)
    transform_accumulator_->addIncrement(Pose(0, 0, 0, 0, 0, 0));
    last_incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
    updatePreviousFrame(current_corners, current_planars);

    result.success_ = false;
    result.corner_correspondences_ = static_cast<int>(corner_corresp.size());
    result.planar_correspondences_ = static_cast<int>(planar_corresp.size());
    result.incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
    result.accumulated_pose_ = transform_accumulator_->getAccumulated();

    stats_.total_frames_processed_++;
    stats_.failed_frames_++;

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    result.total_time_ms_ = duration.count() / 1000.0f;

    return false;
  }

  // Optimize transformation
  auto optim_start = std::chrono::high_resolution_clock::now();

  Pose optimized_transform = initial_guess;
  bool is_degenerate = false;

  bool optim_success = scan_optimizer_->optimize(corner_corresp, planar_corresp, optimized_transform, is_degenerate);

  auto optim_end = std::chrono::high_resolution_clock::now();
  auto optim_duration = std::chrono::duration_cast<std::chrono::microseconds>(optim_end - optim_start);

  if (!optim_success)
  {
    std::cout << "[LidarOdometry] Optimization failed - updating frame with identity" << std::endl;

    // Update previous frame even on optimization failure
    transform_accumulator_->addIncrement(Pose(0, 0, 0, 0, 0, 0));
    last_incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
    updatePreviousFrame(current_corners, current_planars);

    result.success_ = false;
    result.corner_correspondences_ = static_cast<int>(corner_corresp.size());
    result.planar_correspondences_ = static_cast<int>(planar_corresp.size());
    result.optimization_time_ms_ = optim_duration.count() / 1000.0f;
    result.incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
    result.accumulated_pose_ = transform_accumulator_->getAccumulated();

    stats_.total_frames_processed_++;
    stats_.failed_frames_++;

    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
    result.total_time_ms_ = duration.count() / 1000.0f;

    return false;
  }

  // Sanity check: first few frames should have small motion
  if (transform_accumulator_->getIncrementCount() < 3)
  {
    float motion = std::sqrt(optimized_transform.x_ * optimized_transform.x_ + optimized_transform.y_ * optimized_transform.y_ + optimized_transform.z_ * optimized_transform.z_);

    if (motion > 1.0f)  // More than 1m on first frames is suspicious
    {
      std::cout << "[LidarOdometry] WARNING: Large motion on early frame (" << motion << "m), using identity instead" << std::endl;
      optimized_transform = Pose(0, 0, 0, 0, 0, 0);
    }
  }

  // Accumulate transformation
  transform_accumulator_->addIncrement(optimized_transform);

  // Fill result
  result.success_ = true;
  result.converged_ = true;
  result.is_degenerate_ = is_degenerate;
  result.incremental_pose_ = optimized_transform;
  result.accumulated_pose_ = transform_accumulator_->getAccumulated();
  result.corner_correspondences_ = static_cast<int>(corner_corresp.size());
  result.planar_correspondences_ = static_cast<int>(planar_corresp.size());
  result.optimization_time_ms_ = optim_duration.count() / 1000.0f;

  std::cout << "[publishOdometry] transformSum = [" << result.accumulated_pose_.x_ << ", " << result.accumulated_pose_.y_ << ", " << result.accumulated_pose_.z_ << ", " << result.accumulated_pose_.R_ << ", " << result.accumulated_pose_.P_ << ", "
            << result.accumulated_pose_.Y_ << "]\n"
            << std::flush;

  // Update state
  last_incremental_pose_ = optimized_transform;
  updatePreviousFrame(current_corners, current_planars);

  // Update statistics
  updateStats(result);

  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
  result.total_time_ms_ = duration.count() / 1000.0f;

  return true;
}

void LidarOdometry::reset()
{
  previous_corners_.clear();
  previous_planars_.clear();
  is_initialized_ = false;
  last_incremental_pose_ = Pose(0, 0, 0, 0, 0, 0);
  transform_accumulator_->reset();
}

void LidarOdometry::updateConfig(const LidarOdometryConfig& config)
{
  config_ = config;
  feature_matcher_->updateConfig(config_.matcher_config_);
  scan_optimizer_->updateConfig(config_.optimizer_config_);
}

Pose LidarOdometry::getAccumulatedPose() const
{
  if (!is_initialized_)
  {
    return Pose(0, 0, 0, 0, 0, 0);
  }
  return transform_accumulator_->getAccumulated();
}

void LidarOdometry::resetStats()
{
  stats_ = Stats();
}

Pose LidarOdometry::getInitialGuess() const
{
  // For first few frames or after failures, use identity
  if (!is_initialized_ || transform_accumulator_->getIncrementCount() < 3)
  {
    return Pose(0, 0, 0, 0, 0, 0);
  }

  if (config_.use_constant_velocity_model_)
  {
    // Use last motion as initial guess, but ensure it's reasonable
    Pose guess = last_incremental_pose_;

    // Sanity check: limit translation to reasonable values (e.g., 2m between frames at 10Hz)
    const float max_translation = 2.0f;
    float motion = std::sqrt(guess.x_ * guess.x_ + guess.y_ * guess.y_ + guess.z_ * guess.z_);

    if (motion > max_translation)
    {
      std::cout << "[LidarOdometry] WARNING: Last increment too large (" << motion << "m), using identity" << std::endl;
      return Pose(0, 0, 0, 0, 0, 0);
    }

    return guess;
  }
  else
  {
    // Use identity (no motion assumption)
    return Pose(0, 0, 0, 0, 0, 0);
  }
}

void LidarOdometry::updatePreviousFrame(const std::vector<Corner>& corners, const std::vector<Planar>& planars)
{
  previous_corners_ = corners;
  previous_planars_ = planars;
}

void LidarOdometry::updateStats(const LidarOdometryResult& result)
{
  stats_.total_frames_processed_++;

  if (result.success_)
  {
    stats_.successful_frames_++;
  }
  else
  {
    stats_.failed_frames_++;
  }

  if (result.is_degenerate_)
  {
    stats_.degenerate_frames_++;
  }

  // Update moving averages
  size_t n = stats_.successful_frames_;
  if (n > 0)
  {
    float alpha = 1.0f / n;
    if (n > 100)
    {
      alpha = 0.01f;
    }

    stats_.avg_corner_correspondences_ = (1.0f - alpha) * stats_.avg_corner_correspondences_ + alpha * result.corner_correspondences_;

    stats_.avg_planar_correspondences_ = (1.0f - alpha) * stats_.avg_planar_correspondences_ + alpha * result.planar_correspondences_;

    stats_.avg_optimization_time_ms_ = (1.0f - alpha) * stats_.avg_optimization_time_ms_ + alpha * result.optimization_time_ms_;

    stats_.avg_total_time_ms_ = (1.0f - alpha) * stats_.avg_total_time_ms_ + alpha * result.total_time_ms_;
  }
}

bool LidarOdometry::validateCorrespondences(const std::vector<CornerCorrespondence>& corner_corresp, const std::vector<PlanarCorrespondence>& planar_corresp) const
{
  // Check minimum correspondences
  if (static_cast<int>(corner_corresp.size()) < config_.min_corner_correspondences_ && static_cast<int>(planar_corresp.size()) < config_.min_planar_correspondences_)
  {
    return false;
  }

  // Check total correspondences
  size_t total_corresp = corner_corresp.size() + planar_corresp.size();
  if (total_corresp < 10)
  {
    return false;
  }

  return true;
}

}  // namespace vineslam_core
