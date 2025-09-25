/**
 * @file point.h
 * @brief Definition of the Point structure for 2D/3D point operations in VINESLAM.
 */

#pragma once

#include <vineslam_core/utils/constants.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <eigen3/Eigen/Dense>

namespace vineslam_core
{

/**
 * @brief 3D point with optional intensity information and basic geometric operations.
 */
struct Point
{
  Point();
  explicit Point(const float& x, const float& y, const float& z = 0.0f);
  Point(const float& x, const float& y, const float& z, const float& intensity);
  Point(const Point& other);

  Point& operator=(const Point& other);

  Point operator+(const Point& other) const;
  Point operator-(const Point& other) const;
  Point operator/(const float& scalar) const;
  Point operator*(const float& scalar) const;
  Point operator*(const Tf& tf) const;

  bool operator==(const Point& other) const;
  bool operator!=(const Point& other) const;

  /**
   * @brief Euclidean distance between two points in 3D.
   * @param other Other point.
   * @return Distance value.
   */
  float distance(const Point& other) const;

  /**
   * @brief Squared Euclidean distance in 3D (faster than distance()).
   * @param other Other point.
   * @return Squared distance value.
   */
  float sqDistance(const Point& other) const;

  /**
   * @brief Euclidean distance in XY plane.
   * @param other Other point.
   * @return Distance in XY.
   */
  float distanceXY(const Point& other) const;

  /**
   * @brief Squared Euclidean distance in XY plane.
   * @param other Other point.
   * @return Squared distance in XY.
   */
  float sqDistanceXY(const Point& other) const;

  /**
   * @brief 3D point norm.
   * @return Euclidean norm in 3D.
   */
  float norm3D() const;

  /**
   * @brief 2D point norm.
   * @return Euclidean norm in XY.
   */
  float norm2D() const;

  /**
   * @brief Convert point to 2D Eigen vector.
   * @return Eigen::VectorXf of size 2.
   */
  Eigen::VectorXf toEig2D() const;

  /**
   * @brief Convert point to 3D Eigen vector.
   * @return Eigen::VectorXf of size 3.
   */
  Eigen::VectorXf toEig3D() const;

  float x_{ 0.0f };
  float y_{ 0.0f };
  float z_{ 0.0f };
  float intensity_{ 0.0f };  ///< Used for feature extraction purposes.
};

}  // namespace vineslam_core
