#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/inference/Key.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/Marginals.h>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <vector>

namespace gtsam_slam
{

class GraphOptimizer
{
public:
  GraphOptimizer();
  ~GraphOptimizer() = default;

  // Core functions
  void initialize(const gtsam::Pose3& initial_pose, const gtsam::Vector3& gps_origin);
  void addInitialEstimate(gtsam::Key key, const gtsam::Pose3& pose);
  void addPriorFactor(gtsam::Key key, const gtsam::Pose3& pose, const gtsam::noiseModel::Base::shared_ptr& noise);
  void addOdometryFactor(gtsam::Key key1, gtsam::Key key2, const gtsam::Pose3& relative_pose, const gtsam::noiseModel::Base::shared_ptr& noise);
  void addGPSFactor(gtsam::Key key, const gtsam::Point3& gps_point, const gtsam::noiseModel::Base::shared_ptr& noise);
  void addParticleFilterPose(gtsam::Key key, const gtsam::Pose3& pf_pose, const gtsam::noiseModel::Base::shared_ptr& noise);

  // iSAM2 operations
  void update();
  bool needsUpdate() const;

  // Getters
  gtsam::Pose3 getCurrentPose(gtsam::Key key) const;
  gtsam::Values getCurrentEstimate() const;
  gtsam::Matrix getCovariance(gtsam::Key key) const;
  std::vector<gtsam::Key> getAllKeys() const;

  // Utility
  void printGraph() const;
  size_t getGraphSize() const;
  void marginalizeOldVariables(const std::vector<gtsam::Key>& keys_to_marginalize);

private:
  std::unique_ptr<gtsam::ISAM2> isam2_;
  gtsam::NonlinearFactorGraph new_factors_;
  gtsam::Values new_values_;

  bool is_initialized_;
  gtsam::Vector3 gps_origin_;  // ENU origin in lat/lon/alt
  size_t factors_since_update_;

  // Parameters
  size_t update_frequency_;

  // Helper functions
  gtsam::Point3 latLonAltToENU(double lat, double lon, double alt) const;
};

}  // namespace gtsam_slam
