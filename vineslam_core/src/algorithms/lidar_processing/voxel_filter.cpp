/**
 * @file voxel_filter.cpp
 * @brief Voxel filter of the planar features (see voxel_filter.h)
 */

#include <vineslam_core/algorithms/lidar_processing/voxel_filter.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>

namespace vineslam_core
{

std::vector<Planar> voxelFilter(const std::vector<Planar>& planars, float voxel_size, size_t max_points)
{
  std::vector<Planar> filtered;
  if (voxel_size <= 0.0f)
  {
    filtered = planars;
  }
  else
  {
    struct Voxel
    {
      double x_ = 0.0, y_ = 0.0, z_ = 0.0;
      size_t n_ = 0;
      std::vector<size_t> members_;
    };
    std::vector<Voxel> voxels;
    std::unordered_map<uint64_t, size_t> index;
    index.reserve(planars.size());
    for (size_t i = 0; i < planars.size(); ++i)
    {
      const Point& p = planars[i].pos_;
      if (!std::isfinite(p.x_) || !std::isfinite(p.y_) || !std::isfinite(p.z_))
      {
        continue;
      }
      // 21 bits per axis: +-1048576 voxels, i.e. +-200 km at 0.2 m
      auto cell = [&](float v) { return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v / voxel_size)) & 0x1FFFFF); };
      const uint64_t key = (cell(p.x_) << 42) | (cell(p.y_) << 21) | cell(p.z_);
      const auto it = index.emplace(key, voxels.size()).first;
      if (it->second == voxels.size())
      {
        voxels.emplace_back();
      }
      Voxel& v = voxels[it->second];
      v.x_ += p.x_;
      v.y_ += p.y_;
      v.z_ += p.z_;
      ++v.n_;
      v.members_.push_back(i);
    }
    filtered.reserve(voxels.size());
    for (const Voxel& v : voxels)
    {
      const double cx = v.x_ / v.n_, cy = v.y_ / v.n_, cz = v.z_ / v.n_;
      size_t best = v.members_.front();
      double best_d = std::numeric_limits<double>::max();
      for (size_t i : v.members_)
      {
        const Point& p = planars[i].pos_;
        const double d = (p.x_ - cx) * (p.x_ - cx) + (p.y_ - cy) * (p.y_ - cy) + (p.z_ - cz) * (p.z_ - cz);
        if (d < best_d)
        {
          best_d = d;
          best = i;
        }
      }
      filtered.push_back(planars[best]);
    }
  }
  if (max_points == 0 || filtered.size() <= max_points)
  {
    return filtered;
  }
  // Uniform subsampling: every k-th, with a fractional step
  std::vector<Planar> capped;
  capped.reserve(max_points);
  const double step = static_cast<double>(filtered.size()) / static_cast<double>(max_points);
  for (size_t k = 0; k < max_points; ++k)
  {
    capped.push_back(filtered[static_cast<size_t>(k * step)]);
  }
  return capped;
}

}  // namespace vineslam_core
