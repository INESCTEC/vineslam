#include <vineslam_ros/monitor/tilt_bias.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace vineslam_ros::monitor
{

TiltBiasDetector::TiltBiasDetector(const Config& config) : config_(config)
{
}

void TiltBiasDetector::add(double t, double droll_deg, double dpitch_deg)
{
  if (std::isfinite(droll_deg) && std::isfinite(dpitch_deg))
  {
    corrections_.push_back({ t, droll_deg, dpitch_deg });
  }
}

TiltBiasDetector::Change TiltBiasDetector::update(double t)
{
  while (!corrections_.empty() && corrections_.front().t_ < t - config_.window_s_)
  {
    corrections_.pop_front();
  }
  if (corrections_.size() < config_.min_corrections_)
  {
    return Change::NONE;  // too few to decide (robot parked, no map): keep the state
  }
  const double roll = std::abs(medianRoll());
  const double pitch = std::abs(medianPitch());
  if (!biased_ && (roll > config_.warn_deg_ || pitch > config_.warn_deg_))
  {
    biased_ = true;
    return Change::DETECTED;
  }
  if (biased_ && roll < config_.clear_deg_ && pitch < config_.clear_deg_)
  {
    biased_ = false;
    return Change::CLEARED;
  }
  return Change::NONE;
}

bool TiltBiasDetector::biased() const
{
  return biased_;
}

size_t TiltBiasDetector::size() const
{
  return corrections_.size();
}

double TiltBiasDetector::medianRoll() const
{
  return median(true);
}

double TiltBiasDetector::medianPitch() const
{
  return median(false);
}

double TiltBiasDetector::median(bool roll) const
{
  if (corrections_.empty())
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::vector<double> v;
  v.reserve(corrections_.size());
  for (const auto& c : corrections_)
  {
    v.push_back(roll ? c.roll_ : c.pitch_);
  }
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + static_cast<long>(mid), v.end());
  return v[mid];
}

}  // namespace vineslam_ros::monitor
