/**
 * @file localization_health.h
 * @brief How much the navigation can trust the localization (v3 localization, L6)
 *
 * The particle spread is not a confidence once the scan-to-map corrections move the particles
 * rigidly (it stays at millimetres with metres of error). The level comes instead from the
 * registration of each scan against the map:
 *  - residual: mean point-to-plane distance after the registration (median over residual_window_):
 *    the scan no longer fits the map where the pose is wrong;
 *  - overlap: share of the scan's surfaces matched in the map (median over overlap_window_): the map
 *    around the robot is thin, the registration holds less;
 *  - time since the last applied correction, counted by the caller while the robot moves (a parked
 *    robot does not degrade): the pose lives on the odometry alone (corrections rejected, filter
 *    multimodal, no map);
 *  - time since the last LiDAR update.
 * A level stays until its conditions have been clear for hold_ seconds. Thresholds from vineyard dataset A
 * 2019 (B localized in the map of A: lost from 633 s, ERROR from 632 s, no ERROR while good; A in its
 * own map: no ERROR), see docs/CHANGELOG.md; to be validated on other sites and seasons.
 */

#pragma once

#include <deque>
#include <string>
#include <utility>

namespace vineslam_core
{

/** @brief Thresholds of LocalizationHealth (times in seconds of the input stamps) */
struct LocalizationHealthConfig
{
  float warn_residual_ = 0.12f;  ///< [m]
  float error_residual_ = 0.15f;
  float residual_window_ = 2.0f;
  float warn_overlap_ = 0.2f;  ///< Matched / scan surfaces
  float overlap_window_ = 5.0f;
  float warn_since_correction_ = 2.0f;
  float error_since_correction_ = 5.0f;
  float error_since_lidar_ = 1.0f;
  float hold_ = 5.0f;
};

enum class HealthLevel
{
  OK = 0,
  WARN = 1,
  ERROR = 2
};

/** @brief Localization confidence level from the scan-to-map registrations (see the file comment) */
class LocalizationHealth
{
public:
  explicit LocalizationHealth(const LocalizationHealthConfig& config = LocalizationHealthConfig());

  /** @brief One scan-to-map registration (optimised, whether its correction was applied or not) */
  void addRegistration(double stamp, float residual, float overlap);

  /**
   * @brief Level at stamp
   * @param since_lidar Time since the last update with a LiDAR scan, < 0: none yet
   * @param since_correction Time moving since the last applied scan-to-map correction, < 0: none yet
   */
  HealthLevel update(double stamp, double since_lidar, double since_correction);

  HealthLevel level() const
  {
    return level_;
  }
  /** @brief The conditions behind the level (empty when OK) */
  const std::string& reason() const
  {
    return reason_;
  }
  /** @brief Filtered values of the last update(), < 0 when there is no registration in the window */
  float residual() const
  {
    return residual_;
  }
  float overlap() const
  {
    return overlap_;
  }
  const LocalizationHealthConfig& config() const
  {
    return config_;
  }

private:
  static float windowMedian(std::deque<std::pair<double, float>>& values, double stamp, double window);

  LocalizationHealthConfig config_;
  std::deque<std::pair<double, float>> residuals_, overlaps_;
  HealthLevel level_ = HealthLevel::OK;
  std::string reason_;
  float residual_ = -1.0f, overlap_ = -1.0f;
  double last_error_ = -1e18, last_warn_ = -1e18;
  std::string error_reason_, warn_reason_;
};

/** @brief "OK", "WARN", "ERROR" */
const char* toString(HealthLevel level);

}  // namespace vineslam_core
