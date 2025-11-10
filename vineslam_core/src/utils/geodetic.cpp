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

void Geodetic::polar2utm(const double& latitude, const double& longitude, double& utm_north, double& utm_east, std::string& utm_zone)
{
  auto UTMLetterDesignator = [](float latitude) {
    if ((84 >= latitude) && (latitude >= 72))
      return 'X';
    else if ((72 > latitude) && (latitude >= 64))
      return 'W';
    else if ((64 > latitude) && (latitude >= 56))
      return 'V';
    else if ((56 > latitude) && (latitude >= 48))
      return 'U';
    else if ((48 > latitude) && (latitude >= 40))
      return 'T';
    else if ((40 > latitude) && (latitude >= 32))
      return 'S';
    else if ((32 > latitude) && (latitude >= 24))
      return 'R';
    else if ((24 > latitude) && (latitude >= 16))
      return 'Q';
    else if ((16 > latitude) && (latitude >= 8))
      return 'P';
    else if ((8 > latitude) && (latitude >= 0))
      return 'N';
    else if ((0 > latitude) && (latitude >= -8))
      return 'M';
    else if ((-8 > latitude) && (latitude >= -16))
      return 'L';
    else if ((-16 > latitude) && (latitude >= -24))
      return 'K';
    else if ((-24 > latitude) && (latitude >= -32))
      return 'J';
    else if ((-32 > latitude) && (latitude >= -40))
      return 'H';
    else if ((-40 > latitude) && (latitude >= -48))
      return 'G';
    else if ((-48 > latitude) && (latitude >= -56))
      return 'F';
    else if ((-56 > latitude) && (latitude >= -64))
      return 'E';
    else if ((-64 > latitude) && (latitude >= -72))
      return 'D';
    else if ((-72 > latitude) && (latitude >= -80))
      return 'C';
    else
      return 'Z';
  };

  double a = WGS84_A;
  double ecc_squared = UTM_E2;
  double k0 = UTM_K0;

  double longiture_origin;
  double ecc_prime_squared;
  double N, T, C, A, M;

  // Make sure the longitude is between -180.00 .. 179.9
  double long_tmp = (longitude + 180.0f) - static_cast<int>((longitude + 180.0f) / 360.0f) * 360.0f - 180.0f;

  double lat_rad = latitude * constants::DEGREE_TO_RAD;
  double long_rad = long_tmp * constants::DEGREE_TO_RAD;
  double long_origin_rad;

  int zone_number = static_cast<int>((long_tmp + 180.0f) / 6.0f) + 1.0f;

  if (latitude >= 56.0 && latitude < 64.0 && long_tmp >= 3.0 && long_tmp < 12.0)
    zone_number = 32;

  // Special zones for Svalbard
  if (latitude >= 72.0 && latitude < 84.0)
  {
    if (long_tmp >= 0.0 && long_tmp < 9.0)
      zone_number = 31;
    else if (long_tmp >= 9.0 && long_tmp < 21.0)
      zone_number = 33;
    else if (long_tmp >= 21.0 && long_tmp < 33.0)
      zone_number = 35;
    else if (long_tmp >= 33.0 && long_tmp < 42.0)
      zone_number = 37;
  }
  // +3 puts origin in middle of zone
  longiture_origin = (zone_number - 1.0f) * 6.0f - 180.0f + 3.0f;
  long_origin_rad = longiture_origin * constants::DEGREE_TO_RAD;

  // Compute the UTM Zone from the latitude and longitude
  char zone_buf[] = { 0, 0, 0, 0 };
  snprintf(zone_buf, sizeof(zone_buf), "%hu%c", zone_number, UTMLetterDesignator(latitude));
  utm_zone = std::string(zone_buf);

  ecc_prime_squared = (ecc_squared) / (1.0f - ecc_squared);

  N = a / sqrt(1.0f - ecc_squared * sin(lat_rad) * sin(lat_rad));
  T = tan(lat_rad) * tan(lat_rad);
  C = ecc_prime_squared * cos(lat_rad) * cos(lat_rad);
  A = cos(lat_rad) * (long_rad - long_origin_rad);

  M = a * ((1.0f - ecc_squared / 4.0f - 3.0f * ecc_squared * ecc_squared / 64.0f - 5.0f * ecc_squared * ecc_squared * ecc_squared / 256.0f) * lat_rad -
           (3.0f * ecc_squared / 8.0f + 3.0f * ecc_squared * ecc_squared / 32.0f + 45.0f * ecc_squared * ecc_squared * ecc_squared / 1024.0f) * sin(2.0f * lat_rad) +
           (15.0f * ecc_squared * ecc_squared / 256.0f + 45.0f * ecc_squared * ecc_squared * ecc_squared / 1024.0f) * sin(4.0f * lat_rad) - (35.0f * ecc_squared * ecc_squared * ecc_squared / 3072.0f) * sin(6.0f * lat_rad));

  utm_east = static_cast<double>(k0 * N * (A + (1.0f - T + C) * A * A * A / 6.0f + (5.0f - 18.0f * T + T * T + 72.0f * C - 58.0f * ecc_prime_squared) * A * A * A * A * A / 120.0f) + 500000.0);

  utm_north = static_cast<double>(k0 * (M + N * tan(lat_rad) * (A * A / 2.0f + (5.0f - T + 9.0f * C + 4.0f * C * C) * A * A * A * A / 24.0f + (61.0f - 58.0f * T + T * T + 600.0f * C - 330.0f * ecc_prime_squared) * A * A * A * A * A * A / 720.0f)));

  if (latitude < 0)
  {
    // 10000000 meter offset for southern hemisphere
    utm_north += 10000000.0;
  }
}

void Geodetic::utm2polar(const double& utm_north, const double& utm_east, const std::string& utm_zone, double& latitude, double& longitude)
{
  double k0 = UTM_K0;
  double a = WGS84_A;
  double ecc_squared = UTM_E2;
  double ecc_primed_squared;
  double e1 = (1 - sqrt(1 - ecc_squared)) / (1 + sqrt(1 - ecc_squared));
  double N1, T1, C1, R1, D, M;
  double long_origin;
  double mu, phi1_rad;
  double x, y;
  int zone_number;
  char* zone_letter;

  x = utm_east - 500000.0;  // remove 500,000 meter offset for longitude
  y = utm_north;

  zone_number = strtoul(utm_zone.c_str(), &zone_letter, 10);
  if ((*zone_letter - 'N') < 0)
  {
    // remove 10,000,000 meter offset used for southern hemisphere
    y -= 10000000.0;
  }

  // +3 puts origin in middle of zone
  long_origin = (zone_number - 1) * 6 - 180 + 3;
  ecc_primed_squared = (ecc_squared) / (1.0f - ecc_squared);

  M = y / k0;
  mu = M / (a * (1.0f - ecc_squared / 4.0f - 3.0f * ecc_squared * ecc_squared / 64.0f - 5.0f * ecc_squared * ecc_squared * ecc_squared / 256.0f));

  phi1_rad = mu + ((3.0f * e1 / 2.0f - 27.0f * e1 * e1 * e1 / 32.0f) * sin(2.0f * mu) + (21.0f * e1 * e1 / 16.0f - 55.0f * e1 * e1 * e1 * e1 / 32.0f) * sin(4.0f * mu) + (151.0f * e1 * e1 * e1 / 96.0f) * sin(6.0f * mu));

  N1 = a / sqrt(1.0f - ecc_squared * sin(phi1_rad) * sin(phi1_rad));
  T1 = tan(phi1_rad) * tan(phi1_rad);
  C1 = ecc_primed_squared * cos(phi1_rad) * cos(phi1_rad);
  R1 = a * (1.0f - ecc_squared) / pow(1.0f - ecc_squared * sin(phi1_rad) * sin(phi1_rad), 1.5);
  D = x / (N1 * k0);

  latitude = phi1_rad - ((N1 * tan(phi1_rad) / R1) * (D * D / 2.0f - (5.0f + 3.0f * T1 + 10.0f * C1 - 4.0f * C1 * C1 - 9.0f * ecc_primed_squared) * D * D * D * D / 24.0f +
                                                      (61.0f + 90.0f * T1 + 298.0f * C1 + 45.0f * T1 * T1 - 252.0f * ecc_primed_squared - 3.0f * C1 * C1) * D * D * D * D * D * D / 720.0f));

  latitude = latitude * constants::RAD_TO_DEGREE;

  longitude = ((D - (1.0f + 2.0f * T1 + C1) * D * D * D / 6.0f + (5.0f - 2.0f * C1 + 28.0f * T1 - 3.0f * C1 * C1 + 8.0f * ecc_primed_squared + 24.0f * T1 * T1) * D * D * D * D * D / 120.0f) / cos(phi1_rad));
  longitude = long_origin + longitude * constants::RAD_TO_DEGREE;
}

}  // namespace vineslam_core
