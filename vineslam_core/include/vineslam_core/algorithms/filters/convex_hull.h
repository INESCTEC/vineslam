/**
 * @file convex_hull.h
 * @brief Provides utilities for computing convex hulls and intersections of 3D planes and semi-planes.
 */

#pragma once

#include <vector>
#include <cmath>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/geometries/adapted/boost_tuple.hpp>

#include <vineslam_core/data_structures/features/feature.h>
#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/utils/math_utils.h>

BOOST_GEOMETRY_REGISTER_BOOST_TUPLE_CS(cs::cartesian)

namespace vineslam_core
{

/**
 * @brief Utility class implementing a convex hull and polygon intersection algorithms.
 */
struct ConvexHull
{
  /**
   * @brief Orders points counter-clockwise.
   * @param pts Points to sort.
   */
  static void orderCounterClockWise(std::vector<Point>& pts);

  /**
   * @brief Computes intersection of two line segments in 2D.
   * @param l1p1 Line 1 start.
   * @param l1p2 Line 1 end.
   * @param l2p1 Line 2 start.
   * @param l2p2 Line 2 end.
   * @param isct Intersection point (if exists).
   * @return true if intersection exists.
   */
  static bool intersectPolygonLines(const Point& l1p1, const Point& l1p2, const Point& l2p1, const Point& l2p2, Point& isct);

  /**
   * @brief Checks if a point lies inside a semi-plane polygon.
   * @param test Point to check.
   * @param poly SemiPlane polygon.
   * @return true if inside.
   */
  static bool isPointInsidePolygon(const Point& test, const SemiPlane& poly);

  /**
   * @brief Computes intersection points of a line segment with a polygon.
   */
  static void getIntersectionPoints(const Point& l1p1, const Point& l1p2, const SemiPlane& poly, std::vector<Point>& isct);

  /**
   * @brief Computes intersection of two polygons (semi-planes).
   */
  static bool polygonIntersection(const SemiPlane& S1, const SemiPlane& S2, std::vector<Point>& isct);

  /**
   * @brief Processes a 3D plane to extract its semi-plane extremas (convex hull).
   * @param plane Input 3D plane.
   * @param semi_plane Output semi-plane.
   * @return true if processing successful.
   */
  static bool process(const Plane& plane, SemiPlane& semi_plane);
};

/**
 * @brief Faster convex hull implementation using Boost.Geometry.
 */
struct QuickConvexHull
{
  typedef boost::geometry::model::point<double, 3, boost::geometry::cs::cartesian> boost_point;
  typedef boost::geometry::model::multi_point<boost_point> boost_polygon;

  /**
   * @brief Computes convex hull of a plane using Boost.Geometry.
   */
  static bool quickConvexHull(const Plane& plane, SemiPlane& semi_plane);

  /**
   * @brief Processes a plane and extracts its convex hull as semi-plane extremas.
   */
  static bool process(const Plane& plane, SemiPlane& semi_plane);
};

}  // namespace vineslam_core
