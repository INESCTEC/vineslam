/**
 * @file keyframe_cloud_store.cpp
 * @brief Keyframe scans per topological node (see keyframe_cloud_store.h)
 *
 * File format (little endian): "VSKFCLD2", uint32 keyframes; per keyframe: uint64 id, then the
 * dense corners, surfaces and outliers (uint32 n, n x 3 float), the corners and planars (uint32 n, n x
 * {x, y, z, intensity float, which_plane int32, id int32}) and the ground points (uint32 n,
 * n x {x, y, z, intensity float}).
 */

#include <vineslam_core/algorithms/mapping/keyframe_cloud_store.h>

#include <cstring>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace vineslam_core
{

namespace
{

constexpr char MAGIC[8] = { 'V', 'S', 'K', 'F', 'C', 'L', 'D', '2' };

template <typename T>
void put(std::ofstream& out, const T& v)
{
  out.write(reinterpret_cast<const char*>(&v), sizeof(T));
}

template <typename T>
bool get(std::ifstream& in, T& v)
{
  in.read(reinterpret_cast<char*>(&v), sizeof(T));
  return static_cast<bool>(in);
}

void putVectors(std::ofstream& out, const std::vector<Eigen::Vector3f>& v)
{
  put(out, static_cast<uint32_t>(v.size()));
  for (const auto& p : v)
  {
    put(out, p.x());
    put(out, p.y());
    put(out, p.z());
  }
}

bool getVectors(std::ifstream& in, std::vector<Eigen::Vector3f>& v)
{
  uint32_t n = 0;
  if (!get(in, n))
  {
    return false;
  }
  v.resize(n);
  for (auto& p : v)
  {
    float x, y, z;
    if (!get(in, x) || !get(in, y) || !get(in, z))
    {
      return false;
    }
    p = Eigen::Vector3f(x, y, z);
  }
  return true;
}

void putPoint(std::ofstream& out, const Point& p)
{
  put(out, p.x_);
  put(out, p.y_);
  put(out, p.z_);
  put(out, p.intensity_);
}

bool getPoint(std::ifstream& in, Point& p)
{
  return get(in, p.x_) && get(in, p.y_) && get(in, p.z_) && get(in, p.intensity_);
}

template <typename F>
void putFeatures(std::ofstream& out, const std::vector<F>& v)
{
  put(out, static_cast<uint32_t>(v.size()));
  for (const auto& f : v)
  {
    putPoint(out, f.pos_);
    put(out, static_cast<int32_t>(f.which_plane_));
    put(out, static_cast<int32_t>(f.id_));
  }
}

template <typename F>
bool getFeatures(std::ifstream& in, std::vector<F>& v)
{
  uint32_t n = 0;
  if (!get(in, n))
  {
    return false;
  }
  v.resize(n);
  for (auto& f : v)
  {
    int32_t which_plane = 0, id = 0;
    if (!getPoint(in, f.pos_) || !get(in, which_plane) || !get(in, id))
    {
      return false;
    }
    f.which_plane_ = which_plane;
    f.id_ = id;
  }
  return true;
}

}  // namespace

KeyframeCloudStore::KeyframeCloudStore(const std::string& folder) : folder_(folder)
{
}

bool KeyframeCloudStore::add(uint32_t node, float node_x, float node_y, KeyframeClouds clouds)
{
  if (isOnFile(node))
  {
    return false;
  }
  centres_[node] = Eigen::Vector2f(node_x, node_y);
  const size_t id = clouds.id_;
  resident_[node][id] = std::move(clouds);
  return true;
}

const KeyframeClouds* KeyframeCloudStore::find(uint32_t node, size_t id) const
{
  const auto n = resident_.find(node);
  if (n == resident_.end())
  {
    return nullptr;
  }
  const auto k = n->second.find(id);
  return k == n->second.end() ? nullptr : &k->second;
}

const std::unordered_map<size_t, KeyframeClouds>* KeyframeCloudStore::node(uint32_t node) const
{
  const auto n = resident_.find(node);
  return n == resident_.end() ? nullptr : &n->second;
}

KeyframeCloudStore::Detached KeyframeCloudStore::detach(uint32_t node)
{
  Detached d;
  d.node_ = node;
  auto n = resident_.find(node);
  if (n == resident_.end())
  {
    return d;
  }
  d.clouds_.reserve(n->second.size());
  for (auto& kv : n->second)
  {
    d.clouds_.push_back(std::move(kv.second));
  }
  resident_.erase(n);
  on_file_.insert(node);
  std::lock_guard<std::mutex> lock(pending_mtx_);
  pending_.insert(node);
  return d;
}

void KeyframeCloudStore::writeAndRelease(Detached& detached)
{
  writeFile(path(detached.node_), detached.clouds_);
  detached.clouds_.clear();
  detached.clouds_.shrink_to_fit();
  std::lock_guard<std::mutex> lock(pending_mtx_);
  pending_.erase(detached.node_);
}

bool KeyframeCloudStore::isWritePending(uint32_t node) const
{
  std::lock_guard<std::mutex> lock(pending_mtx_);
  return pending_.count(node) > 0;
}

bool KeyframeCloudStore::load(uint32_t node)
{
  if (!isOnFile(node) || isWritePending(node))
  {
    return false;
  }
  std::vector<KeyframeClouds> clouds;
  if (!readFile(path(node), clouds))
  {
    return false;
  }
  auto& resident = resident_[node];
  for (auto& c : clouds)
  {
    const size_t id = c.id_;
    resident[id] = std::move(c);
  }
  on_file_.erase(node);
  return true;
}

size_t KeyframeCloudStore::residentKeyframes() const
{
  size_t n = 0;
  for (const auto& kv : resident_)
  {
    n += kv.second.size();
  }
  return n;
}

std::string KeyframeCloudStore::path(uint32_t node) const
{
  return folder_ + "keyframes_" + std::to_string(node) + ".bin";
}

void KeyframeCloudStore::writeFile(const std::string& path, const std::vector<KeyframeClouds>& clouds)
{
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out)
  {
    throw std::runtime_error("cannot write " + path);
  }
  out.write(MAGIC, sizeof(MAGIC));
  put(out, static_cast<uint32_t>(clouds.size()));
  for (const auto& c : clouds)
  {
    put(out, static_cast<uint64_t>(c.id_));
    putVectors(out, c.dense_corners_);
    putVectors(out, c.dense_surfaces_);
    putVectors(out, c.dense_outliers_);
    putFeatures(out, c.corners_);
    putFeatures(out, c.planars_);
    put(out, static_cast<uint32_t>(c.ground_.size()));
    for (const auto& p : c.ground_)
    {
      putPoint(out, p);
    }
  }
  if (!out)
  {
    throw std::runtime_error("failed writing " + path);
  }
}

bool KeyframeCloudStore::readFile(const std::string& path, std::vector<KeyframeClouds>& clouds)
{
  std::ifstream in(path, std::ios::binary);
  char magic[sizeof(MAGIC)];
  in.read(magic, sizeof(magic));
  uint32_t n = 0;
  if (!in || std::memcmp(magic, MAGIC, sizeof(MAGIC)) != 0 || !get(in, n))
  {
    return false;
  }
  clouds.resize(n);
  for (auto& c : clouds)
  {
    uint64_t id = 0;
    uint32_t ng = 0;
    if (!get(in, id) || !getVectors(in, c.dense_corners_) || !getVectors(in, c.dense_surfaces_) || !getVectors(in, c.dense_outliers_) || !getFeatures(in, c.corners_) || !getFeatures(in, c.planars_) || !get(in, ng))
    {
      return false;
    }
    c.id_ = static_cast<size_t>(id);
    c.ground_.resize(ng);
    for (auto& p : c.ground_)
    {
      if (!getPoint(in, p))
      {
        return false;
      }
    }
  }
  return true;
}

}  // namespace vineslam_core
