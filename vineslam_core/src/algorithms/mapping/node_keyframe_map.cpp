/**
 * @file node_keyframe_map.cpp
 * @brief Keyframe map of one topological node (see node_keyframe_map.h)
 */

#include <vineslam_core/algorithms/mapping/node_keyframe_map.h>

#include <cstring>
#include <fstream>
#include <stdexcept>

namespace vineslam_core
{

namespace
{

constexpr char MAGIC[8] = { 'V', 'S', 'N', 'D', 'M', 'A', 'P', '1' };

void writeCloud(std::ofstream& out, const std::vector<Eigen::Vector3f>& cloud)
{
  const uint32_t n = static_cast<uint32_t>(cloud.size());
  out.write(reinterpret_cast<const char*>(&n), sizeof(n));
  for (const auto& p : cloud)
  {
    const float xyz[3] = { p.x(), p.y(), p.z() };
    out.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
  }
}

bool readCloud(std::ifstream& in, std::vector<Eigen::Vector3f>& cloud)
{
  uint32_t n = 0;
  if (!in.read(reinterpret_cast<char*>(&n), sizeof(n)))
  {
    return false;
  }
  cloud.clear();
  cloud.reserve(n);
  for (uint32_t i = 0; i < n; ++i)
  {
    float xyz[3];
    if (!in.read(reinterpret_cast<char*>(xyz), sizeof(xyz)))
    {
      return false;
    }
    cloud.emplace_back(xyz[0], xyz[1], xyz[2]);
  }
  return true;
}

}  // namespace

std::string NodeKeyframeMap::path(const std::string& folder, uint32_t node)
{
  return folder + "keyframe_map_" + std::to_string(node) + ".bin";
}

void NodeKeyframeMap::write(const std::string& path) const
{
  std::ofstream out(path, std::ios::binary);
  if (!out)
  {
    throw std::runtime_error("cannot write " + path);
  }
  out.write(MAGIC, sizeof(MAGIC));
  out.write(reinterpret_cast<const char*>(&node_), sizeof(node_));
  writeCloud(out, corners_);
  writeCloud(out, surfaces_);
  if (!out)
  {
    throw std::runtime_error("cannot write " + path);
  }
}

bool NodeKeyframeMap::read(const std::string& path)
{
  std::ifstream in(path, std::ios::binary);
  char magic[sizeof(MAGIC)];
  if (!in || !in.read(magic, sizeof(magic)) || std::memcmp(magic, MAGIC, sizeof(MAGIC)) != 0)
  {
    return false;
  }
  return in.read(reinterpret_cast<char*>(&node_), sizeof(node_)) && readCloud(in, corners_) && readCloud(in, surfaces_);
}

}  // namespace vineslam_core
