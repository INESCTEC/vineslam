#include <vineslam_core/algorithms/localization/motion_buffer.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace vineslam_core
{

MotionBuffer::MotionBuffer(double max_age) : max_age_(max_age)
{
}

void MotionBuffer::add(double timestamp, double x, double y, double yaw)
{
  if (!samples_.empty())
  {
    if (timestamp <= samples_.back().t)
    {
      return;
    }
    // Keep yaw continuous so that linear interpolation never crosses the +-pi wrap
    const double prev = samples_.back().yaw;
    yaw = prev + std::remainder(yaw - prev, 2.0 * M_PI);
  }
  samples_.push_back({ timestamp, x, y, yaw });

  while (samples_.size() > 2 && samples_.front().t < timestamp - max_age_)
  {
    samples_.pop_front();
  }
}

bool MotionBuffer::interpolate(double t, Sample& sample) const
{
  if (samples_.empty() || t < samples_.front().t || t > samples_.back().t)
  {
    return false;
  }
  auto it = std::lower_bound(samples_.begin(), samples_.end(), t, [](const Sample& s, double value) { return s.t < value; });
  if (it->t == t || it == samples_.begin())
  {
    sample = *it;
    return true;
  }
  const Sample& b = *it;
  const Sample& a = *(it - 1);
  const double w = (t - a.t) / (b.t - a.t);
  sample = { t, a.x + w * (b.x - a.x), a.y + w * (b.y - a.y), a.yaw + w * (b.yaw - a.yaw) };
  return true;
}

bool MotionBuffer::relativeTransform(double t_from, double t_to, Tf& transform) const
{
  Sample from, to;
  if (!interpolate(t_from, from) || !interpolate(t_to, to))
  {
    return false;
  }

  // p_to = R(-yaw_to) * (R(yaw_from) * p_from + t_from - t_to)
  const double dyaw = from.yaw - to.yaw;
  const double c = std::cos(to.yaw), s = std::sin(to.yaw);
  const double dx = from.x - to.x, dy = from.y - to.y;
  const double cd = std::cos(dyaw), sd = std::sin(dyaw);

  const std::array<float, 9> R = { static_cast<float>(cd), static_cast<float>(-sd), 0.0f, static_cast<float>(sd), static_cast<float>(cd), 0.0f, 0.0f, 0.0f, 1.0f };
  const std::array<float, 3> t = { static_cast<float>(c * dx + s * dy), static_cast<float>(-s * dx + c * dy), 0.0f };
  transform = Tf(R, t);
  return true;
}

bool MotionBuffer::empty() const
{
  return samples_.empty();
}

double MotionBuffer::oldest() const
{
  return samples_.empty() ? 0.0 : samples_.front().t;
}

double MotionBuffer::newest() const
{
  return samples_.empty() ? 0.0 : samples_.back().t;
}

void MotionBuffer::clear()
{
  samples_.clear();
}

}  // namespace vineslam_core
