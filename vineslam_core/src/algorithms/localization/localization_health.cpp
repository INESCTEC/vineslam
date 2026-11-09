/**
 * @file localization_health.cpp
 * @brief Localization confidence level (see localization_health.h)
 */

#include <vineslam_core/algorithms/localization/localization_health.h>

#include <algorithm>
#include <cstdio>
#include <vector>

namespace vineslam_core
{

namespace
{

void append(std::string& reasons, const char* format, double a, double b)
{
  char text[96];
  std::snprintf(text, sizeof(text), format, a, b);
  reasons += reasons.empty() ? "" : "; ";
  reasons += text;
}

}  // namespace

LocalizationHealth::LocalizationHealth(const LocalizationHealthConfig& config) : config_(config)
{
}

void LocalizationHealth::addRegistration(double stamp, float residual, float overlap)
{
  residuals_.emplace_back(stamp, residual);
  overlaps_.emplace_back(stamp, overlap);
}

float LocalizationHealth::windowMedian(std::deque<std::pair<double, float>>& values, double stamp, double window)
{
  while (!values.empty() && values.front().first < stamp - window)
  {
    values.pop_front();
  }
  if (values.empty())
  {
    return -1.0f;
  }
  std::vector<float> v;
  v.reserve(values.size());
  for (const auto& s : values)
  {
    v.push_back(s.second);
  }
  // Upper median for an even count
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

HealthLevel LocalizationHealth::update(double stamp, double since_lidar, double since_correction)
{
  residual_ = windowMedian(residuals_, stamp, config_.residual_window_);
  overlap_ = windowMedian(overlaps_, stamp, config_.overlap_window_);

  std::string error, warn;
  if (since_lidar < 0.0)
  {
    append(warn, "no LiDAR scan yet", 0.0, 0.0);
  }
  else if (since_lidar > config_.error_since_lidar_)
  {
    append(error, "no LiDAR scan for %.1f s (> %.1f s)", since_lidar, config_.error_since_lidar_);
  }
  if (residual_ > config_.error_residual_)
  {
    append(error, "scan does not fit the map: residual %.3f m (> %.3f m)", residual_, config_.error_residual_);
  }
  else if (residual_ > config_.warn_residual_)
  {
    append(warn, "poor fit to the map: residual %.3f m (> %.3f m)", residual_, config_.warn_residual_);
  }
  if (overlap_ >= 0.0f && overlap_ < config_.warn_overlap_)
  {
    append(warn, "little map around the robot: overlap %.2f (< %.2f)", overlap_, config_.warn_overlap_);
  }
  if (since_correction < 0.0)
  {
    if (since_lidar >= 0.0)
    {
      append(warn, "not yet registered against the map", 0.0, 0.0);
    }
  }
  else if (since_correction > config_.error_since_correction_)
  {
    append(error, "no map correction for %.1f s (> %.1f s)", since_correction, config_.error_since_correction_);
  }
  else if (since_correction > config_.warn_since_correction_)
  {
    append(warn, "no map correction for %.1f s (> %.1f s)", since_correction, config_.warn_since_correction_);
  }

  if (!error.empty())
  {
    last_error_ = stamp;
    error_reason_ = error;
  }
  if (!error.empty() || !warn.empty())
  {
    last_warn_ = stamp;
    warn_reason_ = error.empty() ? warn : error;
  }
  if (stamp - last_error_ < config_.hold_)
  {
    level_ = HealthLevel::ERROR;
    reason_ = error.empty() ? "recovering (" + error_reason_ + ")" : error;
  }
  else if (stamp - last_warn_ < config_.hold_)
  {
    level_ = HealthLevel::WARN;
    reason_ = warn.empty() ? "recovering (" + warn_reason_ + ")" : warn;
  }
  else
  {
    level_ = HealthLevel::OK;
    reason_.clear();
  }
  return level_;
}

const char* toString(HealthLevel level)
{
  switch (level)
  {
    case HealthLevel::OK:
      return "OK";
    case HealthLevel::WARN:
      return "WARN";
    case HealthLevel::ERROR:
      return "ERROR";
  }
  return "ERROR";
}

}  // namespace vineslam_core
