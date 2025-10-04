/**
 * @file feature.h
 * @brief Definitions of point cloud feature structures for VINESLAM.
 */

#pragma once

#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/geometry/vec.h>

#include <vector>
#include <cmath>

/**
 * @namespace vineslam_core
 * @brief Core functionalities for the VINESLAM project.
 */
namespace vineslam_core
{

/**
 * @brief Basic feature structure representing a 3D point with an ID.
 */
struct Feature
{
  Feature() = default;
  explicit Feature(const Point& m_pos);
  Feature(const int& m_id, const Point& m_pos);

  bool operator==(const Feature& m_feature) const;

  int id_{};
  Point pos_;
};

/**
 * @brief Point cloud medium-level corner feature.
 */
struct Corner : public Feature
{
  Corner() = default;
  Corner(const Point& l_pt, const int& l_which_plane, const int& l_id = 0);

  int n_observations_{};
  int which_plane_{};  ///< Plane identifier where the corner belongs.
};

/**
 * @brief Point cloud medium-level planar feature.
 */
struct Planar : public Feature
{
  Planar() = default;
  Planar(const Point& l_pt, const int& l_which_plane, const int& l_id = 0);

  int n_observations_{};
  int which_plane_{};  ///< Plane identifier where the planar feature belongs.
};

/**
 * @brief Temporary struct representing a plane point before corner extraction.
 */
struct PlanePoint : public Corner
{
  PlanePoint() = default;
  PlanePoint(const Point& l_pt, const int& l_which_plane);
  explicit PlanePoint(const Corner& l_corner);
};

/**
 * @brief Point cloud medium-level plane feature.
 */
struct Plane
{
  Plane() = default;
  Plane(const float& l_a, const float& l_b, const float& l_c, const float& l_d, const std::vector<Point>& l_points);

  /**
   * @brief Defines a local reference frame for the plane.
   */
  void setLocalRefFrame();

  /**
   * @brief Computes the distance from a point to the plane.
   * @param point Input point.
   * @return Distance from the point to the plane.
   */
  float point2Plane(const Point& point) const;

  int id_{};                     ///< Plane identifier.
  float a_{}, b_{}, c_{}, d_{};  ///< Plane Hessian coefficients.
  std::vector<Point> points_;    ///< Points belonging to the plane.
  std::vector<Point> indexes_;   ///< Indices of points projected into the range image.
  Point centroid_{};             ///< Plane centroid.
  Tf local_ref_;                 ///< Local reference frame.
  Tf inv_local_ref_;             ///< Inverse local reference frame.
};

/**
 * @brief Point cloud medium-level semi-plane feature.
 */
struct SemiPlane : public Plane
{
  SemiPlane() = default;
  SemiPlane(const Plane& l_plane, const std::vector<Point>& l_extremas);

  /**
   * @brief Computes the semi-plane area using the Shoelace formula.
   */
  void setArea();

  /**
   * @brief Transforms the semi-plane to its local reference frame and computes the area.
   */
  void transformAndSetArea();

  int n_occurences_{};
  int n_correspondences_{};
  std::vector<Point> extremas_;  ///< Extremal points of the semi-plane.
  float area_{};
  Point normal_;
};

}  // namespace vineslam_core
