#include <vineslam_core/algorithms/lidar_processing/point_time.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace vineslam_core
{

namespace
{

size_t datatypeSize(uint8_t datatype)
{
  switch (datatype)
  {
    case point_field_type::INT8:
    case point_field_type::UINT8:
      return 1;
    case point_field_type::INT16:
    case point_field_type::UINT16:
      return 2;
    case point_field_type::INT32:
    case point_field_type::UINT32:
    case point_field_type::FLOAT32:
      return 4;
    case point_field_type::FLOAT64:
      return 8;
    default:
      return 0;
  }
}

bool isFloatingPoint(uint8_t datatype)
{
  return datatype == point_field_type::FLOAT32 || datatype == point_field_type::FLOAT64;
}

template <typename T>
T readAs(const uint8_t* src, bool swap)
{
  uint8_t bytes[sizeof(T)];
  std::memcpy(bytes, src, sizeof(T));
  if (swap)
  {
    std::reverse(bytes, bytes + sizeof(T));
  }
  T value;
  std::memcpy(&value, bytes, sizeof(T));
  return value;
}

bool hostIsBigEndian()
{
  const uint16_t probe = 1;
  uint8_t first;
  std::memcpy(&first, &probe, 1);
  return first == 0;
}

}  // namespace

const std::vector<std::string>& knownPointTimeFields()
{
  static const std::vector<std::string> fields = { "time", "t", "timestamp", "time_stamp", "offset_time", "time_offset" };
  return fields;
}

bool selectPointTimeField(const std::vector<PointFieldInfo>& fields, const std::string& requested, PointFieldInfo& selected)
{
  auto find = [&](const std::string& name) {
    for (const auto& field : fields)
    {
      if (field.name == name && datatypeSize(field.datatype) > 0)
      {
        selected = field;
        return true;
      }
    }
    return false;
  };

  if (requested != "auto")
  {
    return find(requested);
  }
  for (const auto& name : knownPointTimeFields())
  {
    if (find(name))
    {
      return true;
    }
  }
  return false;
}

bool readScalarField(const uint8_t* data, size_t data_size, size_t n_points, size_t point_step, const PointFieldInfo& field, bool big_endian, std::vector<double>& values)
{
  const size_t size = datatypeSize(field.datatype);
  if (size == 0 || point_step == 0 || field.offset + size > point_step || n_points * point_step > data_size)
  {
    return false;
  }

  const bool swap = big_endian != hostIsBigEndian();
  values.resize(n_points);
  for (size_t i = 0; i < n_points; ++i)
  {
    const uint8_t* src = data + i * point_step + field.offset;
    switch (field.datatype)
    {
      case point_field_type::INT8:
        values[i] = static_cast<int8_t>(*src);
        break;
      case point_field_type::UINT8:
        values[i] = *src;
        break;
      case point_field_type::INT16:
        values[i] = readAs<int16_t>(src, swap);
        break;
      case point_field_type::UINT16:
        values[i] = readAs<uint16_t>(src, swap);
        break;
      case point_field_type::INT32:
        values[i] = readAs<int32_t>(src, swap);
        break;
      case point_field_type::UINT32:
        values[i] = readAs<uint32_t>(src, swap);
        break;
      case point_field_type::FLOAT32:
        values[i] = readAs<float>(src, swap);
        break;
      case point_field_type::FLOAT64:
        values[i] = readAs<double>(src, swap);
        break;
    }
  }
  return true;
}

double pointTimeUnitScale(PointTimeUnit unit, uint8_t datatype)
{
  switch (unit)
  {
    case PointTimeUnit::SECONDS:
      return 1.0;
    case PointTimeUnit::MILLISECONDS:
      return 1e-3;
    case PointTimeUnit::MICROSECONDS:
      return 1e-6;
    case PointTimeUnit::NANOSECONDS:
      return 1e-9;
    case PointTimeUnit::AUTO:
    default:
      return isFloatingPoint(datatype) ? 1.0 : 1e-9;
  }
}

PointTimeReference toSecondsRelativeToStamp(std::vector<double>& values, PointTimeUnit unit, PointTimeReference reference, uint8_t datatype, double stamp)
{
  const double scale = pointTimeUnitScale(unit, datatype);
  for (auto& v : values)
  {
    v *= scale;
  }

  if (reference == PointTimeReference::AUTO)
  {
    // Relative offsets are below a second; absolute times are epoch-like
    reference = PointTimeReference::RELATIVE_TO_STAMP;
    if (!values.empty())
    {
      std::vector<double> sorted = values;
      std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
      if (std::abs(sorted[sorted.size() / 2]) > 1e6)
      {
        reference = PointTimeReference::ABSOLUTE;
      }
    }
  }

  if (reference == PointTimeReference::ABSOLUTE)
  {
    for (auto& v : values)
    {
      v -= stamp;
    }
  }
  return reference;
}

void estimatePointTimesFromAzimuth(const std::vector<Point>& points, size_t row_length, double scan_period, bool clockwise, bool stamp_at_scan_end, std::vector<double>& times)
{
  times.assign(points.size(), 0.0);
  auto finite = [](const Point& p) { return std::isfinite(p.x_) && std::isfinite(p.y_) && std::isfinite(p.z_); };
  auto first = std::find_if(points.begin(), points.end(), finite);
  if (first == points.end())
  {
    return;
  }

  const double two_pi = 2.0 * M_PI;
  const double direction = clockwise ? -1.0 : 1.0;
  double start_azimuth = std::atan2(first->y_, first->x_);
  auto fractionOf = [&](const Point& p) {
    double f = std::fmod(direction * (std::atan2(p.y_, p.x_) - start_azimuth), two_pi);
    return (f < 0.0 ? f + two_pi : f) / two_pi;
  };

  // Layout: if the first row covers a small azimuth range it is a single firing and the whole
  // cloud is one firing sequence; otherwise each row is one revolution
  if (row_length == 0 || row_length > points.size())
  {
    row_length = points.size();
  }
  if (row_length < points.size())
  {
    double spread = 0.0;
    for (size_t i = 0; i < row_length; ++i)
    {
      if (finite(points[i]))
      {
        const double f = fractionOf(points[i]);
        spread = std::max(spread, std::min(f, 1.0 - f));
      }
    }
    if (spread < 10.0 / 360.0)
    {
      row_length = points.size();
    }
  }

  // Leading invalid points (no returns at the start of the revolution) keep their slots in dense
  // clouds: move the start azimuth back by the part of the revolution they cover
  const size_t first_index = static_cast<size_t>(first - points.begin()) % row_length;
  start_azimuth -= direction * two_pi * static_cast<double>(first_index) / static_cast<double>(row_length);

  for (size_t i = 0; i < points.size(); ++i)
  {
    if (!finite(points[i]))
    {
      continue;
    }
    // Expected progress from the position in the firing sequence; pick the revolution
    // (-1, 0, +1) of the azimuth fraction closest to it (handles the cut angle and >360 deg scans)
    const double expected = static_cast<double>(i % row_length) / static_cast<double>(row_length);
    double fraction = fractionOf(points[i]);
    double best = fraction;
    for (double k : { -1.0, 1.0 })
    {
      if (std::abs(fraction + k - expected) < std::abs(best - expected))
      {
        best = fraction + k;
      }
    }
    times[i] = (stamp_at_scan_end ? best - 1.0 : best) * scan_period;
  }
}

}  // namespace vineslam_core
