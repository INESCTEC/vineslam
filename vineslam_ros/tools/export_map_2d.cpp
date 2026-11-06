/**
 * @file export_map_2d.cpp
 * @brief Writes the 2D map (map_2d/: map.yaml + map.pgm, ROS map_server format) of a saved VineSLAM map
 *
 * The SLAM writes map_2d/ itself when it saves the map; this tool rebuilds it for a map saved
 * before that, or with other parameters, from the same inputs: the keyframe poses (keyframes.txt,
 * final poses in the map frame) and the keyframe scans (nodes/keyframes_<node>.bin). The map frame
 * is the ENU frame of a GNSS datum only when the SLAM aligned it; pass --datum to write it.
 *
 * Usage:
 *   export_map_2d <map folder> [--output <dir>] [--resolution m] [--obstacle-min-height m]
 *                 [--obstacle-max-height m] [--ground-search-radius m] [--min-obstacle-points n]
 *                 [--trajectory-free-radius m] [--datum <lat> <lon> <alt>]
 *
 * Defaults: the map_2d.* defaults of config/slam.yaml; output <map folder>/map_2d.
 */

#include <vineslam_core/algorithms/mapping/map_2d.h>
#include <vineslam_core/serialization/map_2d_writer.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

int usage(const char* prog)
{
  std::cerr << "Usage: " << prog
            << " <map folder> [--output <dir>] [--resolution m] [--obstacle-min-height m] [--obstacle-max-height m]\n"
               "       [--ground-search-radius m] [--min-obstacle-points n] [--trajectory-free-radius m] [--datum <lat> <lon> <alt>]\n";
  return 2;
}

/** keyframes.txt: "# ..." header, then "id stamp x y z roll pitch yaw node" per keyframe */
bool readKeyframePoses(const std::string& path, std::unordered_map<size_t, Eigen::Isometry3f>& poses, std::string& error)
{
  std::ifstream in(path);
  if (!in)
  {
    error = "cannot read " + path;
    return false;
  }
  std::string line;
  size_t n = 0;
  while (std::getline(in, line))
  {
    ++n;
    if (line.empty() || line[0] == '#')
    {
      continue;
    }
    std::istringstream ss(line);
    size_t id = 0;
    double stamp = 0.0;
    float x = 0, y = 0, z = 0, roll = 0, pitch = 0, yaw = 0;
    if (!(ss >> id >> stamp >> x >> y >> z >> roll >> pitch >> yaw))
    {
      error = path + ":" + std::to_string(n) + ": malformed line";
      return false;
    }
    // Same convention as the SLAM (Rz(yaw) Ry(pitch) Rx(roll))
    Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
    T.linear() = (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()) * Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) * Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX())).toRotationMatrix();
    T.translation() = Eigen::Vector3f(x, y, z);
    poses[id] = T;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 2)
  {
    return usage(argv[0]);
  }
  std::string folder = argv[1];
  if (!folder.empty() && folder.back() != '/')
  {
    folder += '/';
  }
  std::string output = folder + "map_2d";
  vineslam_core::Map2DConfig config;
  vineslam_core::Map2DDatum datum;
  for (int i = 2; i < argc; ++i)
  {
    const std::string a = argv[i];
    auto next = [&](int k = 1) -> bool { return i + k < argc; };
    if (a == "--output" && next())
    {
      output = argv[++i];
    }
    else if (a == "--resolution" && next())
    {
      config.resolution_ = std::stof(argv[++i]);
    }
    else if (a == "--obstacle-min-height" && next())
    {
      config.obstacle_min_height_ = std::stof(argv[++i]);
    }
    else if (a == "--obstacle-max-height" && next())
    {
      config.obstacle_max_height_ = std::stof(argv[++i]);
    }
    else if (a == "--ground-search-radius" && next())
    {
      config.ground_search_radius_ = std::stof(argv[++i]);
    }
    else if (a == "--min-obstacle-points" && next())
    {
      config.min_obstacle_points_ = static_cast<uint32_t>(std::stoul(argv[++i]));
    }
    else if (a == "--trajectory-free-radius" && next())
    {
      config.trajectory_free_radius_ = std::stof(argv[++i]);
    }
    else if (a == "--datum" && next(3))
    {
      datum.valid_ = true;
      datum.latitude_ = std::stod(argv[++i]);
      datum.longitude_ = std::stod(argv[++i]);
      datum.altitude_ = std::stod(argv[++i]);
    }
    else
    {
      std::cerr << "Unknown or incomplete argument: " << a << "\n";
      return usage(argv[0]);
    }
  }

  std::string error;
  std::unordered_map<size_t, Eigen::Isometry3f> poses;
  if (!readKeyframePoses(folder + "keyframes.txt", poses, error))
  {
    std::cerr << "Error: " << error << "\n";
    return 1;
  }
  std::vector<std::string> files;
  std::error_code ec;
  for (const auto& e : std::filesystem::directory_iterator(folder + "nodes", ec))
  {
    const std::string name = e.path().filename().string();
    if (e.is_regular_file() && name.rfind("keyframes_", 0) == 0 && e.path().extension() == ".bin")
    {
      files.push_back(e.path().string());
    }
  }
  if (ec)
  {
    std::cerr << "Error: cannot list " << folder << "nodes: " << ec.message() << "\n";
    return 1;
  }
  std::sort(files.begin(), files.end());
  if (files.empty())
  {
    std::cerr << "Error: no keyframe scans (nodes/keyframes_<node>.bin) in " << folder << "\n";
    return 1;
  }

  vineslam_core::Map2D map;
  if (!vineslam_core::buildMap2DFromKeyframeFiles(files, poses, config, map, &error) || !vineslam_core::writeMap2D(output, map, datum, &error))
  {
    std::cerr << "Error: " << error << "\n";
    return 1;
  }
  size_t free_cells = 0, occupied = 0;
  for (const auto c : map.cells_)
  {
    free_cells += c == vineslam_core::Map2DCell::FREE;
    occupied += c == vineslam_core::Map2DCell::OCCUPIED;
  }
  std::printf("2D map written to %s: %ux%u cells at %.2f m (%.1f x %.1f m, origin %.2f %.2f), %zu free, %zu occupied; %zu keyframes, %zu files%s\n", output.c_str(), map.width_, map.height_, map.resolution_, map.width_ * map.resolution_,
              map.height_ * map.resolution_, map.origin_x_, map.origin_y_, free_cells, occupied, poses.size(), files.size(), datum.valid_ ? ", with datum" : "");
  return 0;
}
