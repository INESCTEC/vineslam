/**
 * @file pose_graph.cpp
 * @brief Keyframe pose graph with GTSAM/iSAM2 (see pose_graph.h)
 */

#include <vineslam_core/backend/pose_graph.h>

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <Eigen/Dense>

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

const gtsam::Key ALIGNMENT = gtsam::Symbol('a', 0);

/** @brief GNSS antenna position in ENU: A (map -> ENU) applied to the antenna of keyframe X */
class AlignedGnssFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>
{
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>;
  using Base::evaluateError;

  AlignedGnssFactor(gtsam::Key alignment, gtsam::Key pose, const gtsam::Point3& measured, const gtsam::Point3& arm, const gtsam::SharedNoiseModel& model) : Base(model, alignment, pose), measured_(measured), arm_(arm)
  {
  }

  gtsam::Vector evaluateError(const gtsam::Pose3& a, const gtsam::Pose3& x, gtsam::OptionalMatrixType Ha, gtsam::OptionalMatrixType Hx) const override
  {
    gtsam::Matrix36 H_antenna;
    gtsam::Matrix33 H_point;
    const gtsam::Point3 antenna = x.transformFrom(arm_, Hx ? gtsam::OptionalJacobian<3, 6>(H_antenna) : gtsam::OptionalJacobian<3, 6>());
    const gtsam::Point3 enu = a.transformFrom(antenna, Ha ? gtsam::OptionalJacobian<3, 6>(*Ha) : gtsam::OptionalJacobian<3, 6>(), Hx ? gtsam::OptionalJacobian<3, 3>(H_point) : gtsam::OptionalJacobian<3, 3>());
    if (Hx)
    {
      *Hx = H_point * H_antenna;
    }
    return enu - measured_;
  }

private:
  gtsam::Point3 measured_, arm_;
};

double yawOf(const gtsam::Rot3& r)
{
  return std::atan2(r.r1().y(), r.r1().x());
}

/** @brief Dual-antenna heading: yaw in ENU of the keyframe (A composed with X) */
class AlignedHeadingFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>
{
public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3>;
  using Base::evaluateError;

  AlignedHeadingFactor(gtsam::Key alignment, gtsam::Key pose, double yaw, const gtsam::SharedNoiseModel& model) : Base(model, alignment, pose), yaw_(yaw)
  {
  }

  gtsam::Vector evaluateError(const gtsam::Pose3& a, const gtsam::Pose3& x, gtsam::OptionalMatrixType Ha, gtsam::OptionalMatrixType Hx) const override
  {
    auto error = [this](const gtsam::Pose3& aa, const gtsam::Pose3& xx) { return gtsam::Vector1(std::remainder(yawOf(aa.rotation() * xx.rotation()) - yaw_, 2.0 * M_PI)); };
    if (Ha)
    {
      *Ha = gtsam::numericalDerivative21<gtsam::Vector1, gtsam::Pose3, gtsam::Pose3>(error, a, x);
    }
    if (Hx)
    {
      *Hx = gtsam::numericalDerivative22<gtsam::Vector1, gtsam::Pose3, gtsam::Pose3>(error, a, x);
    }
    return error(a, x);
  }

private:
  double yaw_;
};

struct PendingGnss
{
  size_t id_;
  Eigen::Vector3d position_;
  double sigma_xy_, sigma_z_;
};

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
  // Alignment: GNSS factors and headings waiting for its initialisation
  std::vector<PendingGnss> pending_gnss_;
  std::vector<std::pair<size_t, double>> pending_headings_;

  gtsam::Pose3 currentPose(size_t id) const
  {
    if (estimate_.exists(key(id)))
    {
      return estimate_.at<gtsam::Pose3>(key(id));
    }
    if (pending_values_.exists(key(id)))
    {
      return pending_values_.at<gtsam::Pose3>(key(id));
    }
    return toGtsam(pf_poses_.at(id));
  }

  gtsam::Point3 arm() const
  {
    return gtsam::Point3(config_.gnss_lever_arm_.x(), config_.gnss_lever_arm_.y(), config_.gnss_lever_arm_.z());
  }

  gtsam::SharedNoiseModel gnssNoise(double sigma_xy, double sigma_z) const
  {
    const auto gaussian = gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sigma_xy, sigma_xy, sigma_z));
    return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(config_.gnss_huber_k_), gaussian);
  }

  void addAlignedGnss(const PendingGnss& g)
  {
    pending_factors_.emplace_shared<AlignedGnssFactor>(ALIGNMENT, key(g.id_), gtsam::Point3(g.position_), arm(), gnssNoise(g.sigma_xy_, g.sigma_z_));
  }

  void addAlignedHeading(size_t id, double yaw)
  {
    pending_factors_.emplace_shared<AlignedHeadingFactor>(ALIGNMENT, key(id), yaw, gtsam::noiseModel::Isotropic::Sigma(1, config_.heading_sigma_));
  }

  /**
   * Initial map -> ENU transform once it is observable: from a heading (yaw) and a fix, or from the
   * fixes spread over alignment_min_track_ (2D least squares: yaw and x/y; z the mean offset). The
   * transform then enters the graph with a prior on its roll/pitch only, with every waiting factor.
   */
  void tryInitializeAlignment()
  {
    if (pending_gnss_.empty())
    {
      return;
    }
    std::vector<Eigen::Vector3d> map_points, enu_points;
    double spread = 0.0;
    for (const auto& g : pending_gnss_)
    {
      map_points.push_back(currentPose(g.id_).transformFrom(arm()));
      enu_points.push_back(g.position_);
      spread = std::max(spread, (g.position_ - pending_gnss_.front().position_).head<2>().norm());
    }
    double yaw = 0.0;
    if (spread >= config_.alignment_min_track_)
    {
      Eigen::Vector2d mean_map = Eigen::Vector2d::Zero(), mean_enu = Eigen::Vector2d::Zero();
      for (size_t i = 0; i < map_points.size(); ++i)
      {
        mean_map += map_points[i].head<2>();
        mean_enu += enu_points[i].head<2>();
      }
      mean_map /= static_cast<double>(map_points.size());
      mean_enu /= static_cast<double>(map_points.size());
      double sxx = 0.0, sxy = 0.0;  // cross-covariance terms: cos and sin of the rotation
      for (size_t i = 0; i < map_points.size(); ++i)
      {
        const Eigen::Vector2d a = map_points[i].head<2>() - mean_map, b = enu_points[i].head<2>() - mean_enu;
        sxx += a.dot(b);
        sxy += a.x() * b.y() - a.y() * b.x();
      }
      yaw = std::atan2(sxy, sxx);
    }
    else if (!pending_headings_.empty())
    {
      const auto& h = pending_headings_.front();
      yaw = std::remainder(h.second - yawOf(currentPose(h.first).rotation()), 2.0 * M_PI);
    }
    else
    {
      return;
    }
    const gtsam::Rot3 rotation = gtsam::Rot3::Yaw(yaw);
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < map_points.size(); ++i)
    {
      translation += enu_points[i] - rotation.matrix() * map_points[i];
    }
    translation /= static_cast<double>(map_points.size());
    const gtsam::Pose3 initial(rotation, gtsam::Point3(translation));
    gtsam::Vector6 sigmas;
    sigmas << config_.alignment_sigma_tilt_, config_.alignment_sigma_tilt_, M_PI, 1e4, 1e4, 1e4;
    pending_factors_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(ALIGNMENT, initial, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
    pending_values_.insert(ALIGNMENT, initial);
    for (const auto& g : pending_gnss_)
    {
      addAlignedGnss(g);
    }
    for (const auto& h : pending_headings_)
    {
      addAlignedHeading(h.first, h.second);
    }
    pending_gnss_.clear();
    pending_headings_.clear();
    stats_.aligned_ = true;
  }

  explicit Impl(const PoseGraphConfig& config) : config_(config), isam_(isamParams(config))
  {
  }

  /**
   * With the alignment: the map -> ENU transform is relinearized from 0.001 rad / 1 cm (the default
   * 0.1 for every variable would keep it at its first estimate, from the first 10 m of track, while
   * every GNSS factor's Jacobian depends on it)
   */
  static gtsam::ISAM2Params isamParams(const PoseGraphConfig& config)
  {
    gtsam::ISAM2Params params;
    if (config.gnss_alignment_)
    {
      gtsam::FastMap<char, gtsam::Vector> thresholds;
      thresholds['x'] = gtsam::Vector6::Constant(0.1);
      thresholds['a'] = (gtsam::Vector6() << 0.001, 0.001, 0.001, 0.01, 0.01, 0.01).finished();
      params.relinearizeThreshold = thresholds;
    }
    return params;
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
  if (m.config_.gnss_alignment_)
  {
    const PendingGnss g{ id, position, sigma_xy, sigma_z };
    if (m.stats_.aligned_)
    {
      m.addAlignedGnss(g);
    }
    else
    {
      m.pending_gnss_.push_back(g);
    }
  }
  else
  {
    m.pending_factors_.emplace_shared<gtsam::GPSFactorArm>(key(id), gtsam::Point3(position), m.arm(), m.gnssNoise(sigma_xy, sigma_z));
  }
  m.gnss_.push_back({ id, position, sigma_xy, sigma_z });
  ++m.stats_.gnss_factors_;
}

void PoseGraph::addHeading(size_t id, double yaw_enu)
{
  auto& m = *impl_;
  if (!m.config_.gnss_alignment_)
  {
    return;
  }
  if (m.stats_.aligned_)
  {
    m.addAlignedHeading(id, yaw_enu);
  }
  else
  {
    m.pending_headings_.emplace_back(id, yaw_enu);
  }
  ++m.stats_.heading_factors_;
}

bool PoseGraph::alignment(Pose& map_to_enu) const
{
  const auto& m = *impl_;
  if (!m.config_.gnss_alignment_)
  {
    map_to_enu = Pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    return true;
  }
  if (m.estimate_.exists(ALIGNMENT))
  {
    map_to_enu = fromGtsam(m.estimate_.at<gtsam::Pose3>(ALIGNMENT));
    return true;
  }
  return false;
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
  if (m.config_.gnss_alignment_ && !m.stats_.aligned_)
  {
    m.tryInitializeAlignment();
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
