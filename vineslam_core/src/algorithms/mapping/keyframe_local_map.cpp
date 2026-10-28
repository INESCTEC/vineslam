/**
 * @file keyframe_local_map.cpp
 * @brief Local map of the latest keyframes (see keyframe_local_map.h)
 */

#include <vineslam_core/algorithms/mapping/keyframe_local_map.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace vineslam_core
{

std::vector<Eigen::Vector3f> voxelCentroids(const std::vector<Eigen::Vector3f>& points, float leaf)
{
  std::vector<Eigen::Vector3f> out;
  if (points.empty() || leaf <= 0.0f)
  {
    return points;
  }
  const float inv = 1.0f / leaf;
  Eigen::Vector3f lo = points.front(), hi = lo;
  for (const auto& p : points)
  {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  // pcl::VoxelGrid: integer voxel coordinates floor(p / leaf), linear index over the bounding box
  const int64_t min_x = static_cast<int64_t>(std::floor(lo.x() * inv)), min_y = static_cast<int64_t>(std::floor(lo.y() * inv)), min_z = static_cast<int64_t>(std::floor(lo.z() * inv));
  const int64_t div_x = static_cast<int64_t>(std::floor(hi.x() * inv)) - min_x + 1;
  const int64_t div_y = static_cast<int64_t>(std::floor(hi.y() * inv)) - min_y + 1;
  std::vector<std::pair<int64_t, size_t>> index(points.size());
  for (size_t i = 0; i < points.size(); ++i)
  {
    const Eigen::Vector3f& p = points[i];
    const int64_t ix = static_cast<int64_t>(std::floor(p.x() * inv)) - min_x;
    const int64_t iy = static_cast<int64_t>(std::floor(p.y() * inv)) - min_y;
    const int64_t iz = static_cast<int64_t>(std::floor(p.z() * inv)) - min_z;
    index[i] = { ix + iy * div_x + iz * div_x * div_y, i };
  }
  std::sort(index.begin(), index.end());
  for (size_t i = 0; i < index.size();)
  {
    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    size_t j = i;
    for (; j < index.size() && index[j].first == index[i].first; ++j)
    {
      sum += points[index[j].second];
    }
    out.push_back(sum / static_cast<float>(j - i));
    i = j;
  }
  return out;
}

void VoxelMapAccumulator::add(const std::vector<Eigen::Vector3f>& points)
{
  const float inv = 1.0f / leaf_;
  for (const auto& p : points)
  {
    // 21 bits per axis
    auto cell = [&](float v) { return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v * inv)) & 0x1FFFFF); };
    Voxel& v = voxels_[(cell(p.x()) << 42) | (cell(p.y()) << 21) | cell(p.z())];
    v.sum_ += p.cast<double>();
    ++v.n_;
  }
}

std::vector<Eigen::Vector3f> VoxelMapAccumulator::points() const
{
  std::vector<Eigen::Vector3f> out;
  out.reserve(voxels_.size());
  for (const auto& kv : voxels_)
  {
    out.push_back((kv.second.sum_ / static_cast<double>(kv.second.n_)).cast<float>());
  }
  return out;
}

KeyframeLocalMap::KeyframeLocalMap(const KeyframeLocalMapConfig& config) : config_(config)
{
}

void KeyframeLocalMap::addKeyframe(const Eigen::Isometry3f& pose, std::vector<Eigen::Vector3f> corners, std::vector<Eigen::Vector3f> surfaces)
{
  keyframes_.push_back({ pose, std::move(corners), std::move(surfaces) });
  while (keyframes_.size() > config_.keyframes_)
  {
    keyframes_.pop_front();
  }
}

void KeyframeLocalMap::build(const std::vector<Source>& keyframes)
{
  std::vector<Eigen::Vector3f> corners, surfaces;
  for (const auto& k : keyframes)
  {
    for (const auto& p : *k.corners_)
    {
      corners.push_back(k.pose_ * p);
    }
    for (const auto& p : *k.surfaces_)
    {
      surfaces.push_back(k.pose_ * p);
    }
    if (k.outliers_)
    {
      for (const auto& p : *k.outliers_)
      {
        surfaces.push_back(k.pose_ * p);
      }
    }
  }
  corner_tree_.build(voxelCentroids(corners, config_.corner_leaf_));
  surface_tree_.build(voxelCentroids(surfaces, config_.surface_leaf_));
}

std::vector<Eigen::Vector3f> KeyframeLocalMap::points() const
{
  std::vector<Eigen::Vector3f> out = surface_tree_.points();
  out.insert(out.end(), corner_tree_.points().begin(), corner_tree_.points().end());
  return out;
}

void KeyframeLocalMap::build()
{
  std::vector<Eigen::Vector3f> corners, surfaces;
  for (const auto& k : keyframes_)
  {
    for (const auto& p : k.corners_)
    {
      corners.push_back(k.pose_ * p);
    }
    for (const auto& p : k.surfaces_)
    {
      surfaces.push_back(k.pose_ * p);
    }
  }
  corner_tree_.build(voxelCentroids(corners, config_.corner_leaf_));
  surface_tree_.build(voxelCentroids(surfaces, config_.surface_leaf_));
}

}  // namespace vineslam_core
