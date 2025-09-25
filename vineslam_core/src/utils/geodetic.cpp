#include <vineslam_core/utils/geodetic.h>

namespace vineslam_core
{

Geodetic::Geodetic(const double& latitude, const double& longitude, const double& altitude)
{
  // Set WGS-84 constants
  k_semimajor_axis_ = 6378137.0;
  k_first_eccentricity_squared_ = 6.69437999014 * 0.001;

  // Convert inputs to radians
  double lat_rad = latitude * constants::DEGREE_TO_RAD;
  double lon_rad = longitude * constants::DEGREE_TO_RAD;

  // Initialize ECEF coordinates
  geodetic2ecef(latitude, longitude, altitude, initial_ecef_x_, initial_ecef_y_, initial_ecef_z_);

  // Compute ECEF to NED rotation
  double phi_p = std::atan2(initial_ecef_z_, std::sqrt(initial_ecef_x_ * initial_ecef_x_ + initial_ecef_y_ * initial_ecef_y_));
  ecef_to_ned_matrix = n_re(phi_p, lon_rad);
}

void Geodetic::geodetic2enu(const double& latitude, const double& longitude, const double& altitude, double& e, double& n, double& u)
{
  double x, y, z;
  double d;
  geodetic2ecef(latitude, longitude, altitude, x, y, z);
  ecef2ned(x, y, z, n, e, d);
  u = -d;
}

void Geodetic::geodetic2ned(const double& latitude, const double& longitude, const double& altitude, double& n, double& e, double& d)
{
  double x, y, z;
  geodetic2ecef(latitude, longitude, altitude, x, y, z);
  ecef2ned(x, y, z, n, e, d);
}

void Geodetic::geodetic2ecef(const double& latitude, const double& longitude, const double& altitude, double& x, double& y, double& z)
{
  double lat_rad = latitude * constants::DEGREE_TO_RAD;
  double lon_rad = longitude * constants::DEGREE_TO_RAD;
  double xi = std::sqrt(1 - k_first_eccentricity_squared_ * std::sin(lat_rad) * std::sin(lat_rad));

  x = (k_semimajor_axis_ / xi + altitude) * std::cos(lat_rad) * std::cos(lon_rad);
  y = (k_semimajor_axis_ / xi + altitude) * std::cos(lat_rad) * std::sin(lon_rad);
  z = (k_semimajor_axis_ / xi * (1 - k_first_eccentricity_squared_) + altitude) * std::sin(lat_rad);
}

void Geodetic::ecef2ned(const double& x, const double& y, const double& z, double& n, double& e, double& d)
{
  Point vect;
  vect.x_ = x - initial_ecef_x_;
  vect.y_ = y - initial_ecef_y_;
  vect.z_ = z - initial_ecef_z_;

  Point ret = vect * ecef_to_ned_matrix;
  n = ret.x_;
  e = ret.y_;
  d = -ret.z_;
}

Tf Geodetic::n_re(const double& lat_radians, const double& lon_radians)
{
  double s_lat = std::sin(lat_radians);
  double s_lon = std::sin(lon_radians);
  double c_lat = std::cos(lat_radians);
  double c_lon = std::cos(lon_radians);

  Tf ret = Tf::unitary();
  ret.R_array_[0] = -s_lat * c_lon;
  ret.R_array_[1] = -s_lat * s_lon;
  ret.R_array_[2] = c_lat;
  ret.R_array_[3] = -s_lon;
  ret.R_array_[4] = c_lon;
  ret.R_array_[5] = 0.0;
  ret.R_array_[6] = c_lat * c_lon;
  ret.R_array_[7] = c_lat * s_lon;
  ret.R_array_[8] = s_lat;

  return ret;
}

}  // namespace vineslam_core
