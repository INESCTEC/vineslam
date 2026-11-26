#include <vineslam_core/algorithms/lidar_processing/deskewer.h>

#include <algorithm>
#include <cmath>

namespace vineslam_core
{

std::string toString(DeskewSource source)
{
  switch (source)
  {
    case DeskewSource::ROTATION:
      return "rotation";
    case DeskewSource::TRANSLATION:
      return "translation";
    case DeskewSource::ROTATION_AND_TRANSLATION:
      return "rotation+translation";
    case DeskewSource::INVALID_TIMES:
      return "invalid times";
    case DeskewSource::NONE:
    default:
      return "none";
  }
}

Deskewer::Deskewer(const DeskewerConfig& config) : config_(config)
{
}

void Deskewer::setBaseToSensor(const Eigen::Isometry3d& base_to_sensor)
{
  base_to_sensor_ = base_to_sensor;
}

void Deskewer::addAngularVelocity(double timestamp, const Eigen::Vector3d& angular_velocity)
{
  add(angular_, timestamp, angular_velocity, config_.max_history_);
}

void Deskewer::addLinearVelocity(double timestamp, const Eigen::Vector3d& linear_velocity)
{
  add(linear_, timestamp, linear_velocity, config_.max_history_);
}

void Deskewer::add(std::deque<Sample>& samples, double timestamp, const Eigen::Vector3d& value, double max_history)
{
  if (!samples.empty() && timestamp <= samples.back().t)
  {
    return;
  }
  samples.push_back({ timestamp, value });
  while (samples.size() > 2 && samples.front().t < timestamp - max_history)
  {
    samples.pop_front();
  }
}

bool Deskewer::covers(const std::deque<Sample>& samples, double t_begin, double t_end, double max_gap)
{
  if (samples.empty())
  {
    return false;
  }
  // Recent enough on both sides of the scan window (constant extrapolation beyond the samples)
  return samples.back().t >= t_end - max_gap && samples.front().t <= t_begin + max_gap;
}

Eigen::Vector3d Deskewer::valueAt(const std::deque<Sample>& samples, double t)
{
  if (t <= samples.front().t)
  {
    return samples.front().value;
  }
  if (t >= samples.back().t)
  {
    return samples.back().value;
  }
  auto it = std::lower_bound(samples.begin(), samples.end(), t, [](const Sample& s, double value) { return s.t < value; });
  const Sample& b = *it;
  const Sample& a = *(it - 1);
  const double w = (t - a.t) / (b.t - a.t);
  return (1.0 - w) * a.value + w * b.value;
}

DeskewSource Deskewer::deskew(std::vector<Point>& points, const std::vector<double>& relative_times, double stamp) const
{
  if (points.empty() || relative_times.size() != points.size())
  {
    return DeskewSource::NONE;
  }

  double t_min = 0.0, t_max = 0.0;  // the stamp itself is always in the table
  for (size_t i = 0; i < points.size(); ++i)
  {
    if (std::isfinite(points[i].x_) && std::isfinite(relative_times[i]))
    {
      t_min = std::min(t_min, relative_times[i]);
      t_max = std::max(t_max, relative_times[i]);
    }
  }

  // Corrupted times (e.g. a clock jump during the scan): the pose table would not fit in memory
  if (!(t_max - t_min <= config_.max_scan_span_))
  {
    return DeskewSource::INVALID_TIMES;
  }

  const bool use_rotation = covers(angular_, stamp + t_min, stamp + t_max, config_.max_sample_gap_);
  const bool use_translation = covers(linear_, stamp + t_min, stamp + t_max, config_.max_sample_gap_);
  if (!use_rotation && !use_translation)
  {
    return DeskewSource::NONE;
  }

  // Body poses P(t) = T_W_B(t) on a regular grid from t_min (P = identity), integrated forward
  // with the body-frame velocities evaluated at the middle of each step
  const double dt = config_.lut_resolution_;
  const size_t n = static_cast<size_t>(std::ceil((t_max - t_min) / dt)) + 1;
  std::vector<Eigen::Isometry3d> poses(n, Eigen::Isometry3d::Identity());
  for (size_t k = 1; k < n; ++k)
  {
    const double t_mid = stamp + t_min + (static_cast<double>(k) - 0.5) * dt;
    const Eigen::Vector3d w = use_rotation ? valueAt(angular_, t_mid) : Eigen::Vector3d::Zero();
    const Eigen::Vector3d v = use_translation ? valueAt(linear_, t_mid) : Eigen::Vector3d::Zero();
    Eigen::Isometry3d step = Eigen::Isometry3d::Identity();
    if (w.norm() > 1e-12)
    {
      step.linear() = Eigen::AngleAxisd(w.norm() * dt, w.normalized()).toRotationMatrix();
    }
    step.translation() = v * dt;
    poses[k] = poses[k - 1] * step;
  }

  // Index of a relative time in the table (nearest node)
  auto index = [&](double t) { return std::min(n - 1, static_cast<size_t>(std::lround((t - t_min) / dt))); };
  const Eigen::Isometry3d stamp_inverse = poses[index(0.0)].inverse();
  const Eigen::Isometry3d sensor_to_base = base_to_sensor_.inverse();

  // Per table node: T_LB * T_B(stamp <- t) * T_BL
  std::vector<Eigen::Isometry3d> corrections(n);
  for (size_t k = 0; k < n; ++k)
  {
    corrections[k] = sensor_to_base * stamp_inverse * poses[k] * base_to_sensor_;
  }

  for (size_t i = 0; i < points.size(); ++i)
  {
    Point& p = points[i];
    if (!std::isfinite(p.x_) || !std::isfinite(p.y_) || !std::isfinite(p.z_) || !std::isfinite(relative_times[i]))
    {
      continue;
    }
    const Eigen::Vector3d q = corrections[index(relative_times[i])] * Eigen::Vector3d(p.x_, p.y_, p.z_);
    p.x_ = static_cast<float>(q.x());
    p.y_ = static_cast<float>(q.y());
    p.z_ = static_cast<float>(q.z());
  }

  if (use_rotation && use_translation)
  {
    return DeskewSource::ROTATION_AND_TRANSLATION;
  }
  return use_rotation ? DeskewSource::ROTATION : DeskewSource::TRANSLATION;
}

}  // namespace vineslam_core
