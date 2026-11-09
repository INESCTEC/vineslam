/**
 * @file ring_geometry.cpp
 * @brief Ring geometry measured from the clouds (see ring_geometry.h)
 */

#include <vineslam_core/algorithms/lidar_processing/ring_geometry.h>

#include <algorithm>
#include <cmath>
#include <numeric>

namespace vineslam_core
{

RingSource resolveRingSource(const std::string& requested, bool has_ring_field, uint32_t cloud_height, bool& ok)
{
  ok = true;
  if (requested == "field")
  {
    ok = has_ring_field;
    return ok ? RingSource::FIELD : RingSource::ELEVATION;
  }
  if (requested == "organized")
  {
    ok = cloud_height > 1;
    return ok ? RingSource::ORGANIZED : RingSource::ELEVATION;
  }
  if (requested == "auto")
  {
    if (has_ring_field)
    {
      return RingSource::FIELD;
    }
    return cloud_height > 1 ? RingSource::ORGANIZED : RingSource::ELEVATION;
  }
  ok = requested == "elevation";
  return RingSource::ELEVATION;
}

OrganizedLayout detectOrganizedLayout(const std::vector<Point>& points, int rings, float& spread_slowest, float& spread_fastest)
{
  auto spread = [&](OrganizedLayout layout) {
    std::vector<std::vector<float>> elevations(static_cast<size_t>(rings));
    for (size_t i = 0; i < points.size(); ++i)
    {
      const Point& p = points[i];
      const float horizontal = std::hypot(p.x_, p.y_);
      if (!std::isfinite(p.x_) || !std::isfinite(p.y_) || !std::isfinite(p.z_) || horizontal < 0.5f)
      {
        continue;
      }
      const int ring = organizedRing(i, points.size(), rings, layout);
      if (ring >= 0 && ring < rings)
      {
        elevations[ring].push_back(std::atan2(p.z_, horizontal));
      }
    }
    // Median over the rings of the interquartile range of their elevations
    std::vector<float> iqr;
    for (auto& e : elevations)
    {
      if (e.size() < 4)
      {
        continue;
      }
      std::sort(e.begin(), e.end());
      iqr.push_back(e[3 * e.size() / 4] - e[e.size() / 4]);
    }
    if (iqr.empty())
    {
      return INFINITY;
    }
    std::nth_element(iqr.begin(), iqr.begin() + iqr.size() / 2, iqr.end());
    return iqr[iqr.size() / 2];
  };
  spread_slowest = spread(OrganizedLayout::RING_SLOWEST);
  spread_fastest = spread(OrganizedLayout::RING_FASTEST);
  return spread_fastest < spread_slowest ? OrganizedLayout::RING_FASTEST : OrganizedLayout::RING_SLOWEST;
}

RingCalibrator::RingCalibrator(int scans) : scans_required_(std::max(1, scans))
{
}

void RingCalibrator::add(const std::vector<Point>& points, const std::vector<int>& rings)
{
  constexpr size_t MAX_SAMPLES_PER_SCAN = 200;  // per ring
  std::vector<size_t> taken(samples_.size(), 0);
  for (size_t i = 0; i < points.size() && i < rings.size(); ++i)
  {
    const int ring = rings[i];
    const Point& p = points[i];
    const float horizontal = std::hypot(p.x_, p.y_);
    if (ring < 0 || horizontal < 0.5f)  // too close: elevation dominated by noise
    {
      continue;
    }
    if (static_cast<size_t>(ring) >= samples_.size())
    {
      samples_.resize(ring + 1);
      taken.resize(ring + 1, 0);
    }
    if (taken[ring]++ % 4 == 0 && taken[ring] / 4 < MAX_SAMPLES_PER_SCAN)
    {
      samples_[ring].push_back(std::atan2(p.z_, horizontal));
    }
  }
  ++scans_added_;
}

RingGeometry RingCalibrator::geometry(float ground_max_elevation) const
{
  RingGeometry g;
  g.rings_ = static_cast<int>(samples_.size());
  g.ring_to_row_.assign(samples_.size(), -1);

  // Median elevation of every ring that was seen
  std::vector<std::pair<float, int>> by_elevation;
  for (size_t ring = 0; ring < samples_.size(); ++ring)
  {
    if (samples_[ring].empty())
    {
      continue;
    }
    std::vector<float> s = samples_[ring];
    std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
    by_elevation.emplace_back(s[s.size() / 2], static_cast<int>(ring));
  }
  std::sort(by_elevation.begin(), by_elevation.end());

  g.rings_ = static_cast<int>(by_elevation.size());
  for (size_t row = 0; row < by_elevation.size(); ++row)
  {
    g.ring_to_row_[by_elevation[row].second] = static_cast<int>(row);
    g.elevations_.push_back(by_elevation[row].first);
    g.ground_rows_ += by_elevation[row].first < ground_max_elevation ? 1 : 0;
  }
  if (g.rings_ > 1)
  {
    g.ang_res_y_ = (g.elevations_.back() - g.elevations_.front()) / static_cast<float>(g.rings_ - 1);
  }
  return g;
}

}  // namespace vineslam_core
