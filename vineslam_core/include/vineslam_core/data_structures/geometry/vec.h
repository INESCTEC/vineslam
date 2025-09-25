/**
 * @file vec.h
 * @brief Definition of the Vec class for 3D vector operations.
 */

#pragma once

#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <vineslam_core/utils/constants.h>

#include <array>
#include <cmath>
#include <eigen3/Eigen/Dense>

namespace vineslam_core
{
/**
 * @brief 3D vector class extending Point with vector algebra operations.
 */
class Vec : public Point
{
public:
  /**
   * @brief Default constructor. Initializes all components to zero.
   */
  Vec() = default;

  /**
   * @brief Construct a vector from three components.
   * @param a X component.
   * @param b Y component.
   * @param c Z component.
   */
  Vec(const float& a, const float& b, const float& c);

  /**
   * @brief Construct a vector from two points (p2 - p1).
   * @param pt2 Second point.
   * @param pt1 First point.
   */
  Vec(const Point& pt2, const Point& pt1);

  /**
   * @brief Cross product between two vectors.
   * @param other Other vector.
   * @return Cross product result (orthogonal vector).
   */
  Vec cross(const Vec& other);

  /**
   * @brief Dot product between two vectors.
   * @param other Other vector.
   * @return Dot product (scalar).
   */
  float dot(const Vec& other);

  /**
   * @brief Normalize this vector in place.
   */
  void normalize();

  /**
   * @brief Compute the Euclidean norm of this vector.
   * @return Vector magnitude.
   */
  float norm();

  /**
   * @brief Multiply vector by a homogeneous transformation.
   * @param tf Transformation to apply.
   * @return Transformed vector (without translation).
   */
  Vec operator*(const Tf& tf) const;

  /**
   * @brief Compute a rotation matrix that aligns this vector with another.
   *
   * Implements the algorithm from:
   * https://math.stackexchange.com/a/897677
   *
   * @param v Target vector.
   * @return Rotation matrix (3x3) stored in row-major order.
   */
  std::array<float, 9> rotation(Vec v);

private:
};

}  // namespace vineslam_core
