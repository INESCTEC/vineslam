#pragma once

#include <cstddef>
#include <deque>

namespace vineslam_ros::monitor
{

/// IMU tilt bias seen through the scan-to-map corrections (M2a). In localization the map is the reference:
/// the IMU attitude sets roll / pitch at every prediction, so if the IMU mounting is wrong every scan is
/// corrected back by about the same roll / pitch. A persistent median correction over a time window means
/// the IMU disagrees with the map (e.g. the UM7 of the test robot rotated ~10 deg on 2026-11-06: corrections
/// of 6-8 deg on every scan; 0.2-0.5 deg with the right mounting). Terrain and noise give zero-median
/// corrections and do not trigger it.
class TiltBiasDetector
{
public:
  struct Config
  {
    double window_s_ = 60.0;        ///< corrections taken into account [s]
    size_t min_corrections_ = 100;  ///< fewer: no decision
    double warn_deg_ = 2.0;         ///< |median roll| or |median pitch| above: biased
    double clear_deg_ = 1.0;        ///< both below: no longer biased (hysteresis)
  };

  enum class Change
  {
    NONE,
    DETECTED,
    CLEARED
  };

  explicit TiltBiasDetector(const Config& config);

  /// One scan-to-map correction [deg] at time t [s]
  void add(double t, double droll_deg, double dpitch_deg);
  /// Drops the corrections older than the window before `t` and updates the state
  Change update(double t);

  bool biased() const;
  size_t size() const;
  /// Median roll / pitch correction over the window [deg] (NaN when empty)
  double medianRoll() const;
  double medianPitch() const;

private:
  struct Correction
  {
    double t_, roll_, pitch_;
  };
  double median(bool roll) const;

  Config config_;
  std::deque<Correction> corrections_;
  bool biased_ = false;
};

}  // namespace vineslam_ros::monitor
