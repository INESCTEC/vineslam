#include <vineslam_core/serialization/occupancy_map_parser.h>

namespace vineslam_core
{
OccupancyMapParser::OccupancyMapParser(const Parameters& params)
{
  file_path_ = params.map_input_file_;
}

bool OccupancyMapParser::parseHeader(Parameters* params)
{
  std::ifstream xmlfile(file_path_);

  if (!xmlfile.is_open())
  {
    return false;
  }

  bool readinginfo = true;

  // Read xml header
  std::string tmp;
  std::getline(xmlfile, tmp);

  // Read map info
  while (readinginfo)
  {
    // Read entire line
    std::string line;
    std::getline(xmlfile, line);

    // Extract tag
    std::string tag = getTag(line);
    tag.erase(std::remove_if(tag.begin(), tag.end(), isspace), tag.end());

    if (tag == openTag(INFO) || tag == openTag(ORIGIN) || tag == openTag(DATUM))
    {
      continue;
    }
    else if (tag == openTag(LATITUDE))
    {
      params->map_datum_lat_ = getFloat(line);
    }
    else if (tag == openTag(LONGITUDE))
    {
      params->map_datum_long_ = getFloat(line);
    }
    else if (tag == openTag(ALTITUDE))
    {
      params->map_datum_alt_ = getFloat(line);
    }
    else if (tag == openTag(X_COORDINATE))
    {
      params->gridmap_origin_x_ = getFloat(line);
    }
    else if (tag == openTag(Y_COORDINATE))
    {
      params->gridmap_origin_y_ = getFloat(line);
    }
    else if (tag == openTag(Z_COORDINATE))
    {
      params->gridmap_origin_z_ = getFloat(line);
    }
    else if (tag == openTag((WIDTH)))
    {
      params->gridmap_width_ = getFloat(line);
    }
    else if (tag == openTag(HEIGHT))
    {
      params->gridmap_height_ = getFloat(line);
    }
    else if (tag == openTag(LENGHT))
    {
      params->gridmap_lenght_ = getFloat(line);
    }
    else if (tag == openTag(RESOLUTION))
    {
      params->gridmap_resolution_ = getFloat(line);
      readinginfo = false;
    }
  }

  return true;
}

bool OccupancyMapParser::parseFile(OccupancyMap* grid_map)
{
  std::ifstream xmlfile(file_path_);

  if (!xmlfile.is_open())
  {
    return false;
  }

  // Read map data, and fill the occupancy grid
  bool readingdata = true;
  int state = 0;
  int landmark_id;
  Corner corner;
  Planar planar;
  Point ground_pt;
  // ImageFeature surf_feature;
  SemiPlane semi_plane;
  Point pt;

  // Read map data
  while (readingdata)
  {
    // Read entire line
    std::string line;
    std::getline(xmlfile, line);

    // Extract tag
    std::string tag = getTag(line);
    tag.erase(std::remove_if(tag.begin(), tag.end(), isspace), tag.end());

    switch (state)
    {
      case 0:
        if (tag == openTag(CELL))  // new cell
        {
          state = 1;
        }
        else if (tag == openTag(PLANES))  // read planes
        {
          state = 11;
        }
        else if (tag == closeTag(DATA_))
        {
          readingdata = false;
        }
        break;
      case 1:  // reading cell position
        if (tag == openTag(Z_COORDINATE))
        {
          state = 4;
        }
        break;
      case 4:  // check if we're going to read or not a new corner
        if (tag == openTag(CTAG))
        {
          corner = Corner();
          state = 5;
        }
        else if (tag == closeTag(CORNERF))
          state = 6;
        break;
      case 5:  // read a new corner
        if (tag == openTag(X_COORDINATE))
        {
          corner.pos_.x_ = getFloat(line);
        }
        else if (tag == openTag(Y_COORDINATE))
        {
          corner.pos_.y_ = getFloat(line);
        }
        else if (tag == openTag(Z_COORDINATE))
        {
          corner.pos_.z_ = getFloat(line);
        }
        else if (tag == openTag(PLANE))
        {
          corner.which_plane_ = getInt(line);
        }
        else if (tag == closeTag(CTAG))
        {
          (*grid_map).directInsert(corner);
          state = 4;
        }
        break;
      case 6:  // check if we're going to read or not a new planar
        if (tag == openTag(PTAG))
        {
          planar = Planar();
          state = 7;
        }
        else if (tag == closeTag(PLANARF))
          state = 8;
        break;
      case 7:  // read a new planar
        if (tag == openTag(X_COORDINATE))
        {
          planar.pos_.x_ = getFloat(line);
        }
        else if (tag == openTag(Y_COORDINATE))
        {
          planar.pos_.y_ = getFloat(line);
        }
        else if (tag == openTag(Z_COORDINATE))
        {
          planar.pos_.z_ = getFloat(line);
        }
        else if (tag == openTag(PLANE))
        {
          planar.which_plane_ = getInt(line);
        }
        else if (tag == closeTag(PTAG))
        {
          (*grid_map).directInsert(planar);
          state = 6;
        }
        break;
      case 8:  // check if we're going to read or not a new ground point
        if (tag == openTag(GTAG))
        {
          ground_pt = Point();
          state = 9;
        }
        else if (tag == closeTag(GROUNDF))
          state = 0;
        break;
      case 9:  // read a new ground point
        if (tag == openTag(X_COORDINATE))
        {
          ground_pt.x_ = getFloat(line);
        }
        else if (tag == openTag(Y_COORDINATE))
        {
          ground_pt.y_ = getFloat(line);
        }
        else if (tag == openTag(Z_COORDINATE))
        {
          ground_pt.z_ = getFloat(line);
        }
        else if (tag == closeTag(GTAG))
        {
          (*grid_map).directInsert(ground_pt);
          state = 8;
        }
        break;
      case 11:  // we will start to read a plane
        if (tag == openTag(PLANE))
        {
          semi_plane = SemiPlane();
          state = 12;
        }
        else if (tag == closeTag(PLANES))
          state = 0;
        break;
      case 12:  // we are reading the general arguments of a plane  // TODO (André Aguiar): add support for planes serialization
        if (tag == openTag(COEF_A))
        {
          semi_plane.a_ = getFloat(line);
        }
        else if (tag == openTag(COEF_B))
        {
          semi_plane.b_ = getFloat(line);
        }
        else if (tag == openTag(COEF_C))
        {
          semi_plane.c_ = getFloat(line);
        }
        else if (tag == openTag(COEF_D))
        {
          semi_plane.d_ = getFloat(line);
        }
        else if (tag == openTag(CENTROID))
        {
          state = 13;
        }
        else if (tag == openTag(VINESLAM_POINT))
        {
          pt = Point();
          state = 14;
        }
        else if (tag == openTag(EXTREMA))
        {
          pt = Point();
          state = 15;
        }
        else if (tag == closeTag(PLANE))
        {
          grid_map->planes_.push_back(semi_plane);
          state = 11;
        }
        break;
      case 13:  // reading the plane centroid
        if (tag == openTag(X_COORDINATE))
        {
          semi_plane.centroid_.x_ = getFloat(line);
        }
        else if (tag == openTag(Y_COORDINATE))
        {
          semi_plane.centroid_.y_ = getFloat(line);
        }
        else if (tag == openTag(Z_COORDINATE))
        {
          semi_plane.centroid_.z_ = getFloat(line);
        }
        else if (tag == closeTag(CENTROID))
        {
          state = 12;
        }
        break;
      case 14:  // reading the plane points
        if (tag == openTag(X_COORDINATE))
        {
          pt.x_ = getFloat(line);
        }
        else if (tag == openTag(Y_COORDINATE))
        {
          pt.y_ = getFloat(line);
        }
        else if (tag == openTag(Z_COORDINATE))
        {
          pt.z_ = getFloat(line);
        }
        else if (tag == closeTag(VINESLAM_POINT))
        {
          semi_plane.points_.push_back(pt);
          state = 12;
        }
        break;
      case 15:  // reading the plane extremas
        if (tag == openTag(X_COORDINATE))
        {
          pt.x_ = getFloat(line);
        }
        else if (tag == openTag(Y_COORDINATE))
        {
          pt.y_ = getFloat(line);
        }
        else if (tag == openTag(Z_COORDINATE))
        {
          pt.z_ = getFloat(line);
        }
        else if (tag == closeTag(EXTREMA))
        {
          semi_plane.extremas_.push_back(pt);
          state = 12;
        }
        break;

      default:
        readingdata = false;
        break;
    }
  }

  return true;
}

std::string OccupancyMapParser::openTag(const std::string& m_tag)
{
  return '<' + m_tag + '>';
}

std::string OccupancyMapParser::closeTag(const std::string& m_tag)
{
  return "</" + m_tag + '>';
}

std::string OccupancyMapParser::getTag(const std::string& line)
{
  return line.substr(0, line.find('>') + 1);
}

float OccupancyMapParser::getFloat(const std::string& line)
{
  std::string sub_str = line.substr(line.find('>') + 1);
  auto last_it = sub_str.find('<');

  std::string val_str = sub_str.substr(0, last_it);

  double tmp = std::stod(val_str);
  if (std::abs(tmp) > std::numeric_limits<float>::min() && std::abs(tmp) < std::numeric_limits<float>::max())
  {
    return static_cast<float>(tmp);
  }
  else
  {
    return 0;
  }
}

int OccupancyMapParser::getInt(const std::string& line)
{
  std::string sub_str = line.substr(line.find('>') + 1);
  auto last_it = sub_str.find('<');

  std::string val_str = sub_str.substr(0, last_it);

  return std::stoi(val_str);
}

std::string OccupancyMapParser::getString(const std::string& line)
{
  std::string sub_str = line.substr(line.find('>') + 1);
  auto last_it = sub_str.find('<');

  return sub_str.substr(0, last_it);
}

}  // namespace vineslam_core
