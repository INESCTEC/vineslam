/**
 * @file pose_graph.cpp
 * @brief Keyframe pose graph with GTSAM/iSAM2 (see pose_graph.h)
 */

#include <vineslam_core/backend/pose_graph.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace vineslam_core
{

namespace
{

gtsam::Pose3 toGtsam(const Pose& p)
{
  return gtsam::Pose3(gtsam::Rot3::Ypr(p.Y_, p.P_, p.R_), gtsam::Point3(p.x_, p.y_, p.z_));
}

Pose fromGtsam(const gtsam::Pose3& p)
{
  const gtsam::Vector3 ypr = p.rotation().ypr();
  return Pose(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()), static_cast<float>(ypr(2)), static_cast<float>(ypr(1)), static_cast<float>(ypr(0)));
}

gtsam::Key key(size_t id)
{
  return gtsam::Symbol('x', id);
}

}  // namespace

struct PoseGraph::Impl
{
  PoseGraphConfig config_;
  gtsam::ISAM2 isam_;
  gtsam::NonlinearFactorGraph pending_factors_;
  gtsam::Values pending_values_;
  gtsam::Values estimate_;
  std::vector<Pose> pf_poses_;
  Pose edge_reference_;  ///< Start of the next PF edge
  std::vector<GnssFactorInfo> gnss_;
  std::vector<LoopFactorInfo> loops_;
  PoseGraphStats stats_;

  explicit Impl(const PoseGraphConfig& config) : config_(config), isam_(gtsam::ISAM2Params())
  {
  }
};

PoseGraph::PoseGraph(const PoseGraphConfig& config) : impl_(std::make_unique<Impl>(config))
{
}

PoseGraph::~PoseGraph() = default;

void PoseGraph::addKeyframe(size_t id, const Pose& pf_pose)
{
  auto& m = *impl_;
  if (id != m.pf_poses_.size())
  {
    throw std::invalid_argument("PoseGraph::addKeyframe: keyframe ids must be consecutive");
  }
  const PoseGraphConfig& c = m.config_;
  const gtsam::Pose3 pose = toGtsam(pf_pose);
  if (id == 0)
  {
    gtsam::Vector6 sigmas;
    sigmas << c.prior_sigma_angle_, c.prior_sigma_angle_, c.prior_sigma_angle_, c.prior_sigma_position_, c.prior_sigma_position_, c.prior_sigma_position_;
    m.pending_factors_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(key(0), pose, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
    m.pending_values_.insert(key(0), pose);
  }
  else
  {
    const gtsam::Pose3 previous = toGtsam(m.edge_reference_);
    const gtsam::Pose3 relative = previous.between(pose);
    const double d = relative.translation().norm();
    // Pose3 tangent order: rotation (roll, pitch, yaw axes of the body), then translation
    gtsam::Vector6 sigmas;
    const double tilt = c.edge_sigma_tilt_ + c.edge_sigma_tilt_per_m_ * d;
    const double xy = c.edge_sigma_xy_ + c.edge_sigma_xy_per_m_ * d;
    sigmas << tilt, tilt, c.edge_sigma_yaw_ + c.edge_sigma_yaw_per_m_ * d, xy, xy, c.edge_sigma_z_ + c.edge_sigma_z_per_m_ * d;
    m.pending_factors_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(id - 1), key(id), relative, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
    // Initial value: previous optimised pose composed with the PF relative motion
    const gtsam::Pose3 previous_estimate = m.estimate_.exists(key(id - 1)) ? m.estimate_.at<gtsam::Pose3>(key(id - 1)) : m.pending_values_.at<gtsam::Pose3>(key(id - 1));
    m.pending_values_.insert(key(id), previous_estimate.compose(relative));
    ++m.stats_.pf_edges_;
  }
  m.pf_poses_.push_back(pf_pose);
  m.edge_reference_ = pf_pose;
  ++m.stats_.nodes_;
}

void PoseGraph::addAttitude(size_t id, float roll, float pitch)
{
  auto& m = *impl_;
  // Up direction of the map expressed in the body frame: R^T z with R = Rz(yaw) Ry(pitch) Rx(roll)
  const gtsam::Rot3 tilt = gtsam::Rot3::Ypr(0.0, pitch, roll);
  const gtsam::Unit3 up_in_body(tilt.unrotate(gtsam::Point3(0.0, 0.0, 1.0)));
  m.pending_factors_.emplace_shared<gtsam::Pose3AttitudeFactor>(key(id), gtsam::Unit3(0.0, 0.0, 1.0), gtsam::noiseModel::Isotropic::Sigma(2, m.config_.attitude_sigma_), up_in_body);
  ++m.stats_.attitude_factors_;
}

void PoseGraph::addGnss(size_t id, const Eigen::Vector3d& position, double sigma_xy, double sigma_z)
{
  auto& m = *impl_;
  const auto gaussian = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sigma_xy, sigma_xy, sigma_z));
  const auto robust = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(m.config_.gnss_huber_k_), gaussian);
  const Eigen::Vector3f& arm = m.config_.gnss_lever_arm_;
  m.pending_factors_.emplace_shared<gtsam::GPSFactorArm>(key(id), gtsam::Point3(position), gtsam::Point3(arm.x(), arm.y(), arm.z()), robust);
  m.gnss_.push_back({ id, position, sigma_xy, sigma_z });
  ++m.stats_.gnss_factors_;
}

void PoseGraph::addLoop(size_t from, size_t to, const Pose& relative, double variance)
{
  addLoop(from, to, relative, std::sqrt(variance), std::sqrt(variance));
}

void PoseGraph::addLoop(size_t from, size_t to, const Pose& relative, double sigma_rotation, double sigma_translation)
{
  auto& m = *impl_;
  if (from >= m.pf_poses_.size() || to >= m.pf_poses_.size() || from == to)
  {
    throw std::invalid_argument("PoseGraph::addLoop: unknown keyframe");
  }
  // Pose3 tangent order: rotation, then translation
  gtsam::Vector6 sigmas;
  sigmas << sigma_rotation, sigma_rotation, sigma_rotation, sigma_translation, sigma_translation, sigma_translation;
  m.pending_factors_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(key(from), key(to), toGtsam(relative), gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  m.loops_.push_back({ from, to });
  ++m.stats_.loop_factors_;
}

void PoseGraph::setEdgeReference(const Pose& pose)
{
  impl_->edge_reference_ = pose;
}

void PoseGraph::update()
{
  auto& m = *impl_;
  if (m.pending_factors_.empty() && m.pending_values_.empty())
  {
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  m.isam_.update(m.pending_factors_, m.pending_values_);
  m.pending_factors_.resize(0);
  m.pending_values_.clear();
  m.estimate_ = m.isam_.calculateEstimate();
  m.stats_.error_ = static_cast<float>(m.isam_.getFactorsUnsafe().error(m.estimate_));
  m.stats_.last_update_ms_ = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

size_t PoseGraph::size() const
{
  return impl_->pf_poses_.size();
}

Pose PoseGraph::estimate(size_t id) const
{
  const auto& m = *impl_;
  if (m.estimate_.exists(key(id)))
  {
    return fromGtsam(m.estimate_.at<gtsam::Pose3>(key(id)));
  }
  return m.pf_poses_.at(id);
}

std::vector<Pose> PoseGraph::estimates() const
{
  std::vector<Pose> poses;
  poses.reserve(size());
  for (size_t id = 0; id < size(); ++id)
  {
    poses.push_back(estimate(id));
  }
  return poses;
}

const std::vector<GnssFactorInfo>& PoseGraph::gnssFactors() const
{
  return impl_->gnss_;
}

const std::vector<LoopFactorInfo>& PoseGraph::loopFactors() const
{
  return impl_->loops_;
}

const PoseGraphStats& PoseGraph::getStats() const
{
  return impl_->stats_;
}

}  // namespace vineslam_core
