/**
 * @file deskewer.h
 * @brief Motion compensation (deskewing) of LiDAR scans from body angular/linear velocity
 */

#pragma once

#include <vineslam_core/data_structures/geometry/point.h>

#include <Eigen/Geometry>

#include <deque>
#include <string>
#include <vector>

namespace vineslam_core
{

struct DeskewerConfig
{
  /** @brief Time resolution of the pose look-up table used for the points [s] */
  double lut_resolution_ = 0.001;

  /** @brief A velocity source is used only if it has a sample within this time of the scan [s] */
  double max_sample_gap_ = 0.2;

  /** @brief Velocity samples older than this w.r.t. the newest one are dropped [s] */
  double max_history_ = 2.0;

  /**
   * @brief Largest plausible span of the per-point times of a scan [s]
   *
   * Above it the times are corrupted (e.g. a system clock jump in the middle of a scan gives a
   * span of hours) and the scan is not deskewed: the pose table would need span / lut_resolution
   * entries (a 15 h span is ~14 GB)
   */
  double max_scan_span_ = 1.0;
};

/** @brief Which motion was compensated for a scan */
enum class DeskewSource
{
  NONE,                      ///< no recent velocity samples: points unchanged
  ROTATION,                  ///< angular velocity only (e.g. no odometry)
  TRANSLATION,               ///< linear velocity only (e.g. no IMU and no odometry yaw rate)
  ROTATION_AND_TRANSLATION,  ///< both
  INVALID_TIMES              ///< per-point times span more than max_scan_span_: points unchanged
};

std::string toString(DeskewSource source);

/**
 * @brief Re-expresses every point of a scan in the sensor frame at the scan stamp
 *
 * The robot motion during the scan is integrated from body-frame (base_link) velocity
 * samples: angular velocity (e.g. bias-corrected gyro, or odometry yaw rate) and linear
 * velocity (e.g. wheel odometry). Each source is optional; whatever is available and recent
 * is used, and the source actually used is returned so the caller can report it. Velocities
 * are linearly interpolated between samples and held constant beyond them.
 *
 * For a point measured at time t in the sensor frame L(t), its coordinates in L(stamp) are
 *   p_stamp = T_LB * T_B(stamp <- t) * T_BL * p_t
 * so the sensor lever arm w.r.t. base_link is taken into account.
 */
class Deskewer
{
public:
  explicit Deskewer(const DeskewerConfig& config = DeskewerConfig());

  /** @brief Pose of the sensor in base_link (p_base = base_to_sensor * p_sensor) */
  void setBaseToSensor(const Eigen::Isometry3d& base_to_sensor);

  /** @brief Add an angular velocity sample in base_link [rad/s]; timestamps must increase */
  void addAngularVelocity(double timestamp, const Eigen::Vector3d& angular_velocity);

  /** @brief Add a linear velocity sample in base_link [m/s]; timestamps must increase */
  void addLinearVelocity(double timestamp, const Eigen::Vector3d& linear_velocity);

  /**
   * @brief Deskew a scan in place
   * @param points Points in the sensor frame (invalid points are left untouched)
   * @param relative_times Per-point time relative to stamp [s] (same size as points)
   * @param stamp Scan stamp [s] (the instant the points are re-expressed at)
   * @return Motion actually compensated
   */
  DeskewSource deskew(std::vector<Point>& points, const std::vector<double>& relative_times, double stamp) const;

  /** @brief Configuration in use */
  const DeskewerConfig& config() const
  {
    return config_;
  }

private:
  struct Sample
  {
    double t;
    Eigen::Vector3d value;
  };

  static void add(std::deque<Sample>& samples, double timestamp, const Eigen::Vector3d& value, double max_history);
  static bool covers(const std::deque<Sample>& samples, double t_begin, double t_end, double max_gap);
  static Eigen::Vector3d valueAt(const std::deque<Sample>& samples, double t);

  DeskewerConfig config_;
  Eigen::Isometry3d base_to_sensor_ = Eigen::Isometry3d::Identity();
  std::deque<Sample> angular_;
  std::deque<Sample> linear_;
};

}  // namespace vineslam_core
