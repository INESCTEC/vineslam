#include <vineslam_core/data_structures/geometry/point.h>
#include <cmath>

namespace vineslam_core
{

Point::Point() = default;

Point::Point(const float& x, const float& y, const float& z) : x_(x), y_(y), z_(z), intensity_(0.0f)
{
}

Point::Point(const float& x, const float& y, const float& z, const float& intensity) : x_(x), y_(y), z_(z), intensity_(intensity)
{
}

Point::Point(const Point& other) : x_(other.x_), y_(other.y_), z_(other.z_), intensity_(other.intensity_)
{
}

Point& Point::operator=(const Point& other)
{
  x_ = other.x_;
  y_ = other.y_;
  z_ = other.z_;
  intensity_ = other.intensity_;
  return *this;
}

Point Point::operator+(const Point& other) const
{
  return { x_ + other.x_, y_ + other.y_, z_ + other.z_, intensity_ };
}

Point Point::operator-(const Point& other) const
{
  return { x_ - other.x_, y_ - other.y_, z_ - other.z_, intensity_ };
}

Point Point::operator/(const float& scalar) const
{
  return { x_ / scalar, y_ / scalar, z_ / scalar, intensity_ };
}

Point Point::operator*(const float& scalar) const
{
  return { x_ * scalar, y_ * scalar, z_ * scalar, intensity_ };
}

Point Point::operator*(const Tf& tf) const
{
  Point res;
  res.x_ = x_ * tf.R_array_[0] + y_ * tf.R_array_[1] + z_ * tf.R_array_[2] + tf.t_array_[0];
  res.y_ = x_ * tf.R_array_[3] + y_ * tf.R_array_[4] + z_ * tf.R_array_[5] + tf.t_array_[1];
  res.z_ = x_ * tf.R_array_[6] + y_ * tf.R_array_[7] + z_ * tf.R_array_[8] + tf.t_array_[2];
  res.intensity_ = intensity_;
  return res;
}

bool Point::operator==(const Point& other) const
{
  return (x_ == other.x_ && y_ == other.y_ && z_ == other.z_);
}

bool Point::operator!=(const Point& other) const
{
  return !(*this == other);
}

float Point::distance(const Point& other) const
{
  float dx = x_ - other.x_;
  float dy = y_ - other.y_;
  float dz = z_ - other.z_;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

float Point::sqDistance(const Point& other) const
{
  float dx = x_ - other.x_;
  float dy = y_ - other.y_;
  float dz = z_ - other.z_;
  return dx * dx + dy * dy + dz * dz;
}

float Point::distanceXY(const Point& other) const
{
  float dx = x_ - other.x_;
  float dy = y_ - other.y_;
  return std::sqrt(dx * dx + dy * dy);
}

float Point::sqDistanceXY(const Point& other) const
{
  float dx = x_ - other.x_;
  float dy = y_ - other.y_;
  return dx * dx + dy * dy;
}

float Point::norm3D() const
{
  return std::sqrt(x_ * x_ + y_ * y_ + z_ * z_);
}

float Point::norm2D() const
{
  return std::sqrt(x_ * x_ + y_ * y_);
}

Eigen::VectorXf Point::toEig2D() const
{
  Eigen::VectorXf vec(2);
  vec << x_, y_;
  return vec;
}

Eigen::VectorXf Point::toEig3D() const
{
  Eigen::VectorXf vec(3);
  vec << x_, y_, z_;
  return vec;
}

}  // namespace vineslam_core
