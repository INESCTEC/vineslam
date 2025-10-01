/**
 * @file pose.h
 * @brief Definition of the Pose structure for 2D/3D pose operations in VINESLAM.
 */

#pragma once

#include <array>
#include <vector>
#include <eigen3/Eigen/Dense>

#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <vineslam_core/data_structures/gaussian.h>
#include <vineslam_core/utils/constants.h>

namespace vineslam_core
{
/**
 * @brief Representation of a robot pose in 2D/3D with uncertainty.
 *
 * A pose contains Cartesian coordinates (x, y, z), Euler angles
 * (roll, pitch, yaw), and optional Gaussian uncertainty information.
 */
struct Pose
{
  /// Default constructor
  Pose();

  /// Construct with 3D values
  Pose(const float& x, const float& y, const float& z, const float& R, const float& P, const float& Y);

  /// Construct with 2D values (z=0, R=0, P=0)
  Pose(const float& x, const float& y, const float& Y);

  /// Construct with another pose
  Pose(const Pose& other);

  /// Construct from a set of poses (mean + covariance estimation)
  explicit Pose(const std::vector<Pose>& poses);

  /// Construct from homogeneous transformation matrix [R|t]
  Pose(std::array<float, 9> Rot, std::array<float, 3> trans);

  /// Assignment operator
  Pose& operator=(const Pose& other);

  /// Addition operator
  Pose operator+(const Pose& other) const;

  /// Subtraction operator
  Pose operator-(const Pose& other) const;

  /// Division by scalar operator
  Pose operator/(const float& val) const;

  /// Normalize pose angles into [-pi, pi]
  void normalize();

  /// 2D Euclidean norm of the position
  float norm2D() const;

  /// 3D Euclidean norm of the position
  float norm3D() const;

  /// Set Gaussian noise distribution characterizing the pose
  void setDist(const Gaussian<Point, Point>& other);

  /// Get Cartesian coordinates as a Point
  Point getXYZ() const;

  /// Get the Gaussian distribution
  void getDist(Gaussian<Point, Point>& dist) const;

  /// 3D Euclidean distance to another pose
  float distance(const Pose& other) const;

  /// 2D Euclidean distance to another pose
  float distanceXY(const Pose& other) const;

  /// Convert Euler angles to rotation matrix
  void toRotMatrix(std::array<float, 9>& m_rot) const;

  /// Convert pose to homogeneous transformation matrix
  Tf toTf() const;

  /// Convert pose to Eigen 6D vector (x, y, z, R, P, Y)
  Eigen::VectorXf toEig3D() const;

  /// Convert pose to Eigen 3D vector (x, y, Y)
  Eigen::VectorXf toEig2D() const;

  /// Cartesian coordinates
  float x_{};
  float y_{};
  float z_{};

  /// Euler angles (roll, pitch, yaw)
  float R_{};
  float P_{};
  float Y_{};

  /// Gaussian uncertainty distribution
  Gaussian<Point, Point> gaussian_dist_;
};

}  // namespace vineslam_core
