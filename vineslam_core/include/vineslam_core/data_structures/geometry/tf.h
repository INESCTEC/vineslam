/**
 * @file tf.h
 * @brief Definition of the Tf structure for representing rigid body transformations (rotation + translation).
 */

#pragma once

#include <array>

namespace vineslam_core
{
/**
 * @brief Transformation structure storing a 3x3 rotation matrix and a 3D translation vector.
 */
struct Tf
{
  /**
   * @brief Default constructor. Initializes as identity transformation.
   */
  Tf();

  /**
   * @brief Construct a transformation from rotation and translation arrays.
   * @param m_R 3x3 rotation matrix (row-major order).
   * @param m_t 3D translation vector.
   */
  Tf(const std::array<float, 9>& m_R, const std::array<float, 3>& m_t);

  /**
   * @brief Compute the inverse of the current transformation.
   * @return Inverse transformation.
   */
  Tf inverse();

  /**
   * @brief Compute the transpose of the rotation matrix.
   * @return Transposed rotation matrix (3x3).
   */
  std::array<float, 9> transposeRotation();

  /**
   * @brief Compose two transformations.
   * @param m_tf Transformation to apply after the current one.
   * @return Result of the composition.
   */
  Tf operator*(const Tf& m_tf);

  /**
   * @brief Create a unitary (identity) transformation.
   * @return Identity transformation.
   */
  static Tf unitary();

  /// Rotation matrix (3x3) stored in row-major order.
  std::array<float, 9> R_array_{};

  /// Translation vector (3D).
  std::array<float, 3> t_array_{};
};

}  // namespace vineslam_core
