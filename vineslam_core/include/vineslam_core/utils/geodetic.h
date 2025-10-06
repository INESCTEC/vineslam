/**
 * @file geodetic.h
 * @brief Geodetic coordinate conversions: Geodetic ↔ ECEF ↔ NED/ENU.
 */

#pragma once

#include <cmath>
#include <iostream>

#include <vineslam_core/data_structures/geometry/point.h>
#include <vineslam_core/data_structures/geometry/tf.h>
#include <vineslam_core/utils/constants.h>

// WGS84 Parameters
#define WGS84_A 6378137.0     // major axis
#define WGS84_E 0.0818191908  // first eccentricity

// UTM Parameters
#define UTM_K0 0.9996               // scale factor
#define UTM_E2 (WGS84_E * WGS84_E)  // e^2

namespace vineslam_core
{

/**
 * @brief Converts geodetic coordinates to local NED/ENU and ECEF.
 *
 * Provides methods to convert between:
 * - Geodetic (latitude, longitude, altitude)
 * - ECEF (Earth-Centered, Earth-Fixed)
 * - Local NED/ENU frames
 */
struct Geodetic
{
  /**
   * @brief Construct a Geodetic object with initial coordinates.
   * @param latitude Latitude in degrees.
   * @param longitude Longitude in degrees.
   * @param altitude Altitude in meters.
   */
  Geodetic(const double& latitude, const double& longitude, const double& altitude);

  /// Convert geodetic to local ENU
  void geodetic2enu(const double& latitude, const double& longitude, const double& altitude, double& e, double& n, double& u);

  /// Convert geodetic to local NED
  void geodetic2ned(const double& latitude, const double& longitude, const double& altitude, double& n, double& e, double& d);

  /// Convert geodetic to ECEF coordinates
  void geodetic2ecef(const double& latitude, const double& longitude, const double& altitude, double& x, double& y, double& z);

  /// Convert ECEF coordinates to local NED
  void ecef2ned(const double& x, const double& y, const double& z, double& n, double& e, double& d);

  /// Convert polar coordinates to UTM
  static void polar2utm(const double& latitude, const double& longitude, double& uth_north, double& utm_east, std::string& utm_zone);

  /// Convert UTM coordinates to polar coordinates
  static void utm2polar(const double& uth_north, const double& utm_east, const std::string& utm_zone, double& latitude, double& longitude);

private:
  /// Computes rotation matrix from ECEF to NED at given latitude/longitude
  Tf n_re(const double& lat_radians, const double& lon_radians);

  /// Initial ECEF coordinates
  double initial_ecef_x_;
  double initial_ecef_y_;
  double initial_ecef_z_;

  /// Rotation matrix from ECEF to NED
  Tf ecef_to_ned_matrix;

  /// WGS-84 constants
  double k_semimajor_axis_;
  double k_first_eccentricity_squared_;
};

}  // namespace vineslam_core
