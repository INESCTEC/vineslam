#pragma once

#include <vineslam_core/data_structures/geometry/pose.h>
#include <vineslam_core/data_structures/geometry/tf.h>

namespace vineslam_core
{

/**
 * @brief Accumulates incremental transformations for odometry tracking
 *
 * This class manages the accumulation of relative transformations between
 * consecutive frames, maintaining both the cumulative pose and tracking
 * the last increment for velocity model predictions.
 */
class TransformAccumulator
{
public:
  /**
   * @brief Default constructor
   *
   * Initializes with identity transforms
   */
  TransformAccumulator();

  /**
   * @brief Add an incremental transformation
   *
   * Composes the new increment with the accumulated transform:
   * T_accumulated_new = T_accumulated_old * T_increment
   *
   * @param increment The incremental pose transformation from previous to current frame
   */
  void addIncrement(const Pose& increment);

  /**
   * @brief Get the accumulated transformation
   *
   * Returns the cumulative transformation from the initial frame
   * to the current frame.
   *
   * @return Pose The accumulated pose
   */
  Pose getAccumulated() const;

  /**
   * @brief Get the last incremental transformation
   *
   * Returns the most recent increment, useful for constant velocity
   * motion models.
   *
   * @return Pose The last increment added
   */
  Pose getLastIncrement() const;

  /**
   * @brief Reset accumulation to identity
   *
   * Clears all accumulated transforms and resets to initial state
   */
  void reset();

  /**
   * @brief Check if any transforms have been accumulated
   *
   * @return bool True if at least one increment has been added
   */
  bool isInitialized() const;

  /**
   * @brief Get the number of increments accumulated
   *
   * @return size_t Number of addIncrement() calls since last reset
   */
  size_t getIncrementCount() const;

private:
  Pose accumulated_;        ///< Cumulative transformation from start
  Pose last_increment_;     ///< Most recent increment for velocity model
  size_t increment_count_;  ///< Number of increments added
  bool initialized_;        ///< Whether any increments have been added

  /**
   * @brief Compose two poses using proper transformation composition
   *
   * Computes T_result = T_p1 * T_p2 by converting to transformation
   * matrices and performing matrix multiplication.
   *
   * @param p1 First pose (applied first)
   * @param p2 Second pose (applied second)
   * @return Pose Composed pose
   */
  Pose composePoses(const Pose& p1, const Pose& p2) const;
};

}  // namespace vineslam_core
