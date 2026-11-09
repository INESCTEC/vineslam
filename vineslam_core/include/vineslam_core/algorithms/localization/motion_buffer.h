/**
 * @file motion_buffer.h
 * @brief Short history of dead-reckoning poses for temporal alignment of sensor data
 */

#pragma once

#include <vineslam_core/data_structures/geometry/tf.h>

#include <deque>

namespace vineslam_core
{

/**
 * @brief Timestamped planar dead-reckoning poses (x, y, yaw) over a short time window
 *
 * Used to express data captured at one instant (e.g. a LiDAR scan) in the robot frame at
 * another instant (e.g. the particle filter update), using the relative motion between
 * them. Only the relative motion is used, so the drift of the dead reckoning does not
 * matter as long as the window is short. Roll/pitch/z changes are neglected.
 */
class MotionBuffer
{
public:
  /**
   * @param max_age Poses older than (newest timestamp - max_age) are dropped [s]
   */
  explicit MotionBuffer(double max_age = 2.0);

  /**
   * @brief Append a pose; timestamps must be strictly increasing (others are ignored)
   */
  void add(double timestamp, double x, double y, double yaw);

  /**
   * @brief Transform that maps points in the robot frame at t_from to the robot frame at t_to
   * @return false if any of the two instants is outside the buffered window
   */
  bool relativeTransform(double t_from, double t_to, Tf& transform) const;

  bool empty() const;
  double oldest() const;
  double newest() const;
  void clear();

private:
  struct Sample
  {
    double t, x, y, yaw;  // yaw is unwrapped (continuous) to allow interpolation
  };

  bool interpolate(double t, Sample& sample) const;

  double max_age_;
  std::deque<Sample> samples_;
};

}  // namespace vineslam_core
