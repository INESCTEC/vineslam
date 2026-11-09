#include <vineslam_core/serialization/map_2d_writer.h>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <system_error>

namespace vineslam_core
{

namespace
{

constexpr uint8_t PGM_FREE = 254;
constexpr uint8_t PGM_OCCUPIED = 0;
constexpr uint8_t PGM_UNKNOWN = 205;

bool writeAtomically(const std::filesystem::path& path, const std::string& content, std::string* error)
{
  const std::filesystem::path tmp = path.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    if (!out)
    {
      if (error)
      {
        *error = "cannot write " + tmp.string();
      }
      return false;
    }
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
  if (ec)
  {
    if (error)
    {
      *error = "cannot rename " + tmp.string() + " to " + path.string() + ": " + ec.message();
    }
    return false;
  }
  return true;
}

}  // namespace

bool writeMap2D(const std::string& folder, const Map2D& map, const Map2DDatum& datum, std::string* error)
{
  if (map.width_ == 0 || map.height_ == 0 || map.cells_.size() != static_cast<size_t>(map.width_) * map.height_ || !(map.resolution_ > 0.0f))
  {
    if (error)
    {
      *error = "empty or inconsistent 2D map";
    }
    return false;
  }
  std::error_code ec;
  std::filesystem::create_directories(folder, ec);
  if (ec)
  {
    if (error)
    {
      *error = "cannot create " + folder + ": " + ec.message();
    }
    return false;
  }

  std::string pgm = "P5\n" + std::to_string(map.width_) + " " + std::to_string(map.height_) + "\n255\n";
  const size_t header = pgm.size();
  pgm.resize(header + map.cells_.size());
  for (size_t i = 0; i < map.cells_.size(); ++i)
  {
    const Map2DCell c = map.cells_[i];
    pgm[header + i] = static_cast<char>(c == Map2DCell::OCCUPIED ? PGM_OCCUPIED : (c == Map2DCell::FREE ? PGM_FREE : PGM_UNKNOWN));
  }

  std::ostringstream yaml;
  yaml << "image: map.pgm\n"
       << "mode: trinary\n"
       << std::setprecision(6) << "resolution: " << map.resolution_ << "\n"
       << std::fixed << std::setprecision(4) << "origin: [" << map.origin_x_ << ", " << map.origin_y_ << ", 0.0]\n"
       << "negate: 0\n"
       << "occupied_thresh: 0.65\n"
       << "free_thresh: 0.196\n";
  if (datum.valid_)
  {
    yaml << std::setprecision(10) << "datum_latitude: " << datum.latitude_ << "\n"
         << "datum_longitude: " << datum.longitude_ << "\n"
         << std::setprecision(3) << "datum_altitude: " << datum.altitude_ << "\n";
  }

  const std::filesystem::path dir(folder);
  return writeAtomically(dir / "map.pgm", pgm, error) && writeAtomically(dir / "map.yaml", yaml.str(), error);
}

}  // namespace vineslam_core
