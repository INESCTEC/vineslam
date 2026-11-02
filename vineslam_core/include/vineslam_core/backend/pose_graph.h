/**
 * @file pose_graph.h
 * @brief Keyframe pose graph optimised with iSAM2 (Fase 2, F2.2)
 *
 * One Pose3 per keyframe. Factors:
 *  - prior on the first keyframe;
 *  - particle filter edges between consecutive keyframes (relative pose of the PF estimates), with
 *    a diagonal noise growing with the distance travelled;
 *  - attitude: gravity direction in the body frame from the IMU (roll/pitch only);
 *  - GNSS: antenna position, with lever arm and Huber kernel. Either the map frame is the ENU frame
 *    of the datum, or (PoseGraphConfig::gnss_alignment_) the map frame is the robot's start frame
 *    and one more variable, the map -> ENU transform, is estimated from all the fixes;
 *  - heading: dual-antenna yaw in ENU (only with the alignment);
 *  - loop closures: relative pose between two keyframes from a scan registration (v3 S7).
 *
 * Only built with GTSAM (CMake option VINESLAM_WITH_GTSAM). The header has no GTSAM types, so
 * callers only need the definition to link it.
 */

#pragma once

#include <vineslam_core/data_structures/geometry/pose.h>

#include <Eigen/Core>

#include <cstddef>
#include <memory>
#include <vector>

namespace vineslam_core
{

/** @brief Noise of the pose graph factors */
struct PoseGraphConfig
{
  // Particle filter edges: sigma = base + per_m * distance between the keyframes
  float edge_sigma_xy_ = 0.02f;            ///< [m]
  float edge_sigma_xy_per_m_ = 0.01f;      ///< [m/m]
  float edge_sigma_z_ = 0.02f;             ///< [m]
  float edge_sigma_z_per_m_ = 0.01f;       ///< [m/m]
  float edge_sigma_tilt_ = 0.0035f;        ///< roll/pitch [rad] (0.2 deg)
  float edge_sigma_tilt_per_m_ = 0.0035f;  ///< [rad/m]
  float edge_sigma_yaw_ = 0.0017f;         ///< [rad] (0.1 deg)
  float edge_sigma_yaw_per_m_ = 0.0035f;   ///< [rad/m] (0.2 deg/m)
  // Prior on the first keyframe
  float prior_sigma_position_ = 0.01f;  ///< [m]
  float prior_sigma_angle_ = 0.0017f;   ///< [rad]
  // Attitude (gravity) factors
  float attitude_sigma_ = 0.0087f;  ///< [rad] (0.5 deg)
  // GNSS factors
  float gnss_huber_k_ = 1.345f;                               ///< Huber threshold in units of sigma
  Eigen::Vector3f gnss_lever_arm_ = Eigen::Vector3f::Zero();  ///< Antenna position in the body frame [m]
  // Map -> ENU alignment (the map frame is the start frame; the fixes and headings are in ENU)
  bool gnss_alignment_ = false;
  float alignment_min_track_ = 10.0f;     ///< Horizontal spread of the fixes before the alignment is estimated without heading [m]
  float alignment_sigma_tilt_ = 0.0001f;  ///< Prior on the alignment roll/pitch [rad]: both frames have z up (gravity), only yaw and translation are free
  float heading_sigma_ = 0.035f;          ///< Dual-antenna heading [rad] (2 deg)
};

/** @brief Counters of PoseGraph */
struct PoseGraphStats
{
  size_t nodes_ = 0;
  size_t pf_edges_ = 0;
  size_t attitude_factors_ = 0;
  size_t gnss_factors_ = 0;
  size_t loop_factors_ = 0;
  size_t heading_factors_ = 0;
  bool aligned_ = false;  ///< gnss_alignment_: the map -> ENU transform is in the graph
  float last_update_ms_ = 0.0f;
  float error_ = 0.0f;  ///< Total (whitened, robust) error of the graph after the last update
};

/** @brief A GNSS factor, for visualisation */
struct GnssFactorInfo
{
  size_t keyframe_ = 0;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();  ///< Antenna position, ENU [m] (the map frame without the alignment)
  double sigma_xy_ = 0.0;
  double sigma_z_ = 0.0;
};

/** @brief A loop closure factor, for visualisation */
struct LoopFactorInfo
{
  size_t from_ = 0;  ///< Older keyframe
  size_t to_ = 0;    ///< Newer keyframe
};

/**
 * @class PoseGraph
 * @brief Keyframe pose graph (iSAM2)
 */
class PoseGraph
{
public:
  explicit PoseGraph(const PoseGraphConfig& config = PoseGraphConfig{});
  ~PoseGraph();
  PoseGraph(const PoseGraph&) = delete;
  PoseGraph& operator=(const PoseGraph&) = delete;

  /**
   * @brief Adds keyframe id (ids must be consecutive from 0) with the PF pose as initial value; a
   *        prior for the first one, a PF edge from the previous one otherwise
   */
  void addKeyframe(size_t id, const Pose& pf_pose);

  /** @brief Gravity factor on keyframe id from the IMU roll/pitch [rad] */
  void addAttitude(size_t id, float roll, float pitch);

  /**
   * @brief GNSS factor on keyframe id: antenna position in ENU (the map frame without the alignment)
   * @param sigma_z Vertical sigma [m]; e.g. a very large value when the receiver gives no altitude
   *
   * With the alignment the factors wait until it can be initialised: fixes spread over
   * alignment_min_track_, or one fix and a heading; they then all enter the graph.
   */
  void addGnss(size_t id, const Eigen::Vector3d& position, double sigma_xy, double sigma_z);

  /** @brief Dual-antenna heading of keyframe id (yaw in ENU [rad]); only with the alignment */
  void addHeading(size_t id, double yaw_enu);

  /** @brief Map -> ENU transform (identity without the alignment); false until it is estimated */
  bool alignment(Pose& map_to_enu) const;

  /**
   * @brief Loop closure: pose of keyframe `to` relative to keyframe `from` (T_from^-1 T_to)
   * @param variance Variance of every component (rotation [rad^2] and translation [m^2])
   */
  void addLoop(size_t from, size_t to, const Pose& relative, double variance);

  /** @brief As addLoop(), with separate rotation [rad] and translation [m] sigmas */
  void addLoop(size_t from, size_t to, const Pose& relative, double sigma_rotation, double sigma_translation);

  /**
   * @brief Pose the next PF edge starts from (default: the PF pose of the last keyframe)
   *
   * After the particles are re-anchored by the graph correction, the next keyframe's PF pose is
   * relative to the corrected pose of the last keyframe, not to its original PF pose; without this
   * the correction would be counted twice.
   */
  void setEdgeReference(const Pose& pose);

  /** @brief Incremental iSAM2 update with the factors added since the last one */
  void update();

  size_t size() const;

  /** @brief Optimised pose of keyframe id (its PF pose before the first update) */
  Pose estimate(size_t id) const;

  /** @brief Optimised poses of all keyframes, by id */
  std::vector<Pose> estimates() const;

  const std::vector<GnssFactorInfo>& gnssFactors() const;
  const std::vector<LoopFactorInfo>& loopFactors() const;

  const PoseGraphStats& getStats() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace vineslam_core
