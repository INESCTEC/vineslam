#include "vineslam_graphslam/graph_optimizer.hpp"
#include <gtsam/navigation/GPSFactor.h>

namespace gtsam_slam
{

GraphOptimizer::GraphOptimizer() : is_initialized_(false), factors_since_update_(0), update_frequency_(1)
{
  // Configure iSAM2 parameters
  gtsam::ISAM2Params params;
  params.relinearizeThreshold = 0.01;
  params.relinearizeSkip = 1;
  params.factorization = gtsam::ISAM2Params::CHOLESKY;
  params.enableDetailedResults = true;
  params.enablePartialRelinearizationCheck = true;

  isam2_ = std::make_unique<gtsam::ISAM2>(params);
}

void GraphOptimizer::initialize(const gtsam::Pose3& initial_pose, const gtsam::Vector3& gps_origin)
{
  gps_origin_ = gps_origin;

  // Add prior factor for first pose
  auto prior_noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 0.01, 0.01, 0.01, 0.1, 0.1, 0.1).finished());

  new_factors_.add(gtsam::PriorFactor<gtsam::Pose3>(0, initial_pose, prior_noise));
  new_values_.insert(0, initial_pose);

  // Initial iSAM2 update
  isam2_->update(new_factors_, new_values_);
  isam2_->update();

  // Clear for next update
  new_factors_.resize(0);
  new_values_.clear();

  is_initialized_ = true;

  RCLCPP_INFO(rclcpp::get_logger("graph_optimizer"), "iSAM2 initialized with prior at origin");
}

void GraphOptimizer::addInitialEstimate(gtsam::Key key, const gtsam::Pose3& pose)
{
  // In iSAM2, we just add to new_values_ for the next update
  if (!new_values_.exists(key) && !isam2_->getLinearizationPoint().exists(key))
  {
    new_values_.insert(key, pose);
    RCLCPP_DEBUG(rclcpp::get_logger("graph_optimizer"), "Added initial estimate for key %lu", key);
  }
}

void GraphOptimizer::addPriorFactor(gtsam::Key key, const gtsam::Pose3& pose, const gtsam::noiseModel::Base::shared_ptr& noise)
{
  new_factors_.add(gtsam::PriorFactor<gtsam::Pose3>(key, pose, noise));
  new_values_.insert(key, pose);
  factors_since_update_++;
}

void GraphOptimizer::addOdometryFactor(gtsam::Key key1, gtsam::Key key2, const gtsam::Pose3& relative_pose, const gtsam::noiseModel::Base::shared_ptr& noise)
{
  new_factors_.add(gtsam::BetweenFactor<gtsam::Pose3>(key1, key2, relative_pose, noise));

  // Add initial estimate for key2 if it's new
  if (!new_values_.exists(key2) && !isam2_->getLinearizationPoint().exists(key2))
  {
    gtsam::Pose3 key1_pose;
    if (isam2_->getLinearizationPoint().exists(key1))
    {
      key1_pose = isam2_->calculateEstimate<gtsam::Pose3>(key1);
    }
    else if (new_values_.exists(key1))
    {
      key1_pose = new_values_.at<gtsam::Pose3>(key1);
    }
    else
    {
      RCLCPP_ERROR(rclcpp::get_logger("graph_optimizer"), "Key1 (%lu) doesn't exist when adding odometry factor", key1);
      return;
    }
    gtsam::Pose3 abs_pose = key1_pose * relative_pose;
    RCLCPP_INFO(rclcpp::get_logger("graph_optimizer"), "ABS_POSE: X=%f, y=%f", abs_pose.x(), abs_pose.y());
    new_values_.insert(key2, key1_pose * relative_pose);
  }

  factors_since_update_++;
}

void GraphOptimizer::addGPSFactor(gtsam::Key key, const gtsam::Point3& gps_point, const gtsam::noiseModel::Base::shared_ptr& noise)
{
  // Convert lat/lon/alt to ENU
  gtsam::Point3 enu_point = latLonAltToENU(gps_point.y(), gps_point.x(), gps_point.z());

  new_factors_.add(gtsam::GPSFactor(key, enu_point, noise));
  factors_since_update_++;

  RCLCPP_DEBUG(rclcpp::get_logger("graph_optimizer"), "Added GPS factor for key %lu: ENU(%.2f, %.2f, %.2f)", key, enu_point.x(), enu_point.y(), enu_point.z());
}

void GraphOptimizer::addParticleFilterPose(gtsam::Key key, const gtsam::Pose3& pf_pose, const gtsam::noiseModel::Base::shared_ptr& noise)
{
  // Add particle filter pose as a unary factor (similar to GPS but for full pose)
  new_factors_.add(gtsam::PriorFactor<gtsam::Pose3>(key, pf_pose, noise));
  factors_since_update_++;

  RCLCPP_DEBUG(rclcpp::get_logger("graph_optimizer"), "Added PF pose constraint for key %lu", key);
}

void GraphOptimizer::update()
{
  if (!is_initialized_ || new_factors_.empty())
  {
    return;
  }

  // RCLCPP_INFO(rclcpp::get_logger("graph_optimizer"), "iSAM2 update with %zu new factors and %zu new values", new_factors_.size(), new_values_.size());

  try
  {
    // Perform iSAM2 update
    gtsam::ISAM2Result result = isam2_->update(new_factors_, new_values_);

    // Log update statistics
    if (result.variablesRelinearized > 0)
    {
      RCLCPP_DEBUG(rclcpp::get_logger("graph_optimizer"), "Relinearized %zu variables", result.variablesRelinearized);
    }

    // Clear for next update
    new_factors_.resize(0);
    new_values_.clear();
    factors_since_update_ = 0;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("graph_optimizer"), "iSAM2 update failed: %s", e.what());

    // Clear failed factors
    new_factors_.resize(0);
    new_values_.clear();
  }
}

bool GraphOptimizer::needsUpdate() const
{
  return factors_since_update_ >= update_frequency_;
}

gtsam::Pose3 GraphOptimizer::getCurrentPose(gtsam::Key key) const
{
  try
  {
    return isam2_->calculateEstimate<gtsam::Pose3>(key);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("graph_optimizer"), "Failed to get pose for key %lu: %s", key, e.what());
    throw;
  }
}

gtsam::Values GraphOptimizer::getCurrentEstimate() const
{
  return isam2_->calculateEstimate();
}

gtsam::Matrix GraphOptimizer::getCovariance(gtsam::Key key) const
{
  try
  {
    gtsam::Marginals marginals(isam2_->getFactorsUnsafe(), isam2_->calculateEstimate());
    return marginals.marginalCovariance(key);
  }
  catch (const std::exception& e)
  {
    RCLCPP_WARN(rclcpp::get_logger("graph_optimizer"), "Failed to compute covariance for key %lu: %s", key, e.what());
    return gtsam::Matrix::Identity(6, 6);
  }
}

std::vector<gtsam::Key> GraphOptimizer::getAllKeys() const
{
  gtsam::Values estimate = isam2_->calculateEstimate();
  std::vector<gtsam::Key> keys;
  for (const auto& key_value : estimate)
  {
    keys.push_back(key_value.key);
  }
  return keys;
}

void GraphOptimizer::marginalizeOldVariables(const std::vector<gtsam::Key>& keys_to_marginalize)
{
  if (keys_to_marginalize.empty())
    return;

  try
  {
    // iSAM2 marginalization (requires careful handling)
    // Note: Direct marginalization in iSAM2 is complex,
    // typically handled by letting old variables naturally "fall off" the Bayes tree

    RCLCPP_INFO(rclcpp::get_logger("graph_optimizer"), "Requested marginalization of %zu variables (natural decay in iSAM2)", keys_to_marginalize.size());
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("graph_optimizer"), "Marginalization failed: %s", e.what());
  }
}

void GraphOptimizer::printGraph() const
{
  gtsam::Values estimate = isam2_->calculateEstimate();
  std::cout << "iSAM2 graph has " << isam2_->getFactorsUnsafe().size() << " factors and " << estimate.size() << " variables" << std::endl;
}

size_t GraphOptimizer::getGraphSize() const
{
  return isam2_->getFactorsUnsafe().size();
}

gtsam::Point3 GraphOptimizer::latLonAltToENU(double lat, double lon, double alt) const
{
  // Simplified conversion - same as before
  const double lat_origin = gps_origin_(1);
  const double lon_origin = gps_origin_(0);
  const double alt_origin = gps_origin_(2);

  const double meters_per_lat_degree = 111319.9;
  const double meters_per_lon_degree = 111319.9 * cos(lat_origin * M_PI / 180.0);

  double east = (lon - lon_origin) * meters_per_lon_degree;
  double north = (lat - lat_origin) * meters_per_lat_degree;
  double up = alt - alt_origin;

  return gtsam::Point3(-north, east, up);
  // return gtsam::Point3(east, north, up);
}

}  // namespace gtsam_slam
