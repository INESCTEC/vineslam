#include <vineslam_core/data_structures/maps/occupancy_map.h>

namespace vineslam_core
{
MapLayer::MapLayer(const Parameters& params, const Pose& origin_offset)
{
  // Read input parameters
  origin_.x_ = params.gridmap_origin_x_ + origin_offset.x_;
  origin_.y_ = params.gridmap_origin_y_ + origin_offset.y_;
  resolution_ = params.gridmap_resolution_;
  width_ = params.gridmap_width_;
  lenght_ = params.gridmap_lenght_;

  // Set the grid map size
  int map_size = static_cast<int>(std::round(((width_ + resolution_) / resolution_) * ((lenght_ + resolution_) / resolution_)));
  cell_vec_ = std::vector<Cell>(map_size);

  // Initialize number of features
  n_planar_features_ = 0;
  n_corner_features_ = 0;
  n_ground_plane_features_ = 0;
}

MapLayer::MapLayer(const MapLayer& grid_map)
{
  this->cell_vec_ = grid_map.cell_vec_;
  this->n_corner_features_ = grid_map.n_corner_features_;
  this->n_planar_features_ = grid_map.n_planar_features_;
  this->n_ground_plane_features_ = grid_map.n_ground_plane_features_;
  this->resolution_ = grid_map.resolution_;
  this->origin_ = grid_map.origin_;
  this->lenght_ = grid_map.lenght_;
  this->width_ = grid_map.width_;
  this->min_planar_obsvs_ = grid_map.min_planar_obsvs_;
  this->min_corner_obsvs_ = grid_map.min_corner_obsvs_;
  this->min_ground_plane_obsvs_ = grid_map.min_ground_plane_obsvs_;
}

MapLayer& MapLayer::operator=(const MapLayer& grid_map)
{
  this->cell_vec_ = grid_map.cell_vec_;
  this->n_corner_features_ = grid_map.n_corner_features_;
  this->n_planar_features_ = grid_map.n_planar_features_;
  this->n_ground_plane_features_ = grid_map.n_ground_plane_features_;
  this->resolution_ = grid_map.resolution_;
  this->origin_ = grid_map.origin_;
  this->lenght_ = grid_map.lenght_;
  this->width_ = grid_map.width_;
  this->min_planar_obsvs_ = grid_map.min_planar_obsvs_;
  this->min_corner_obsvs_ = grid_map.min_corner_obsvs_;
  this->min_ground_plane_obsvs_ = grid_map.min_ground_plane_obsvs_;

  return *this;
}

Cell& MapLayer::operator()(int i, int j)
{
  // Verify validity of indexing
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << msg;
    std::cout << "Returning last grid element ..." << std::endl;
#endif

    return cell_vec_[cell_vec_.size() - 1];
  }

  // Compute indexes having into account that grid map considers negative values
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));

  return cell_vec_[idx];
}

// 2D grid map access given a Feature/Landmark location
Cell& MapLayer::operator()(float i, float j)
{
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(i / resolution_ + .49));
  int l_j = static_cast<int>(std::round(j / resolution_ + .49));

  return (*this)(l_i, l_j);
}

const CellData* MapLayer::cellData(int i, int j) const
{
  // Same index arithmetic as operator()(int, int), but checking both axes (no row wrap-around)
  const int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  const int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  const int cols = static_cast<int>(std::round(width_ / resolution_ + .49));
  if (l_i < 0 || l_j < 0 || l_i >= cols)
  {
    return nullptr;
  }
  const size_t index = static_cast<size_t>(l_i + l_j * cols);
  return index < cell_vec_.size() ? cell_vec_[index].data : nullptr;
}

// Check out of bounds indexing
void MapLayer::check(const int& i, const int& j)
{
  // Compute indexes having into account that grid map considers negative values
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int index = l_i + (l_j * static_cast<int>(std::round(width_ / resolution_ + .49)));

  // Trough exception if out of bounds indexing
  if (index > (static_cast<int>(cell_vec_.size()) - 1) || index < 0)
    throw "Exception: Access to grid map out of bounds\n";
}

std::vector<Corner> MapLayer::getCorners() const
{
  std::vector<Corner> out_corners;
  for (const auto& i : corner_set_)
  {
    // Safety checks
    if (i >= cell_vec_.size())
      continue;
    if (cell_vec_[i].data == nullptr)
      continue;
    if (cell_vec_[i].data->corner_features_ == nullptr)
      continue;

    for (const auto& corner : *cell_vec_[i].data->corner_features_)
      out_corners.push_back(corner);
  }

  return out_corners;
}

std::vector<Planar> MapLayer::getPlanars() const
{
  std::vector<Planar> out_planars;
  for (const auto& i : planar_set_)
  {
    // Safety checks
    if (i >= cell_vec_.size())
      continue;
    if (cell_vec_[i].data == nullptr)
      continue;
    if (cell_vec_[i].data->planar_features_ == nullptr)
      continue;

    for (const auto& planar : *cell_vec_[i].data->planar_features_)
      out_planars.push_back(planar);
  }

  return out_planars;
}

std::vector<Point> MapLayer::getGroundPoints() const
{
  std::vector<Point> out_ground_points;
  for (const auto& i : ground_plane_set_)
  {
    // Safety checks
    if (i >= cell_vec_.size())
      continue;
    if (cell_vec_[i].data == nullptr)
      continue;
    if (cell_vec_[i].data->ground_plane_features_ == nullptr)
      continue;

    for (const auto& point : *cell_vec_[i].data->ground_plane_features_)
      out_ground_points.push_back(point);
  }

  return out_ground_points;
}

bool MapLayer::isInside(const float& i, const float& j)
{
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(i / resolution_ + .49));
  int l_j = static_cast<int>(std::round(j / resolution_ + .49));

  // Compute indexes having into account that grid map considers negative values
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int ll_i = l_i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int ll_j = l_j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int index = ll_i + (ll_j * static_cast<int>(std::round(width_ / resolution_ + .49)));

  if (index > (static_cast<int>(cell_vec_.size()) - 1) || index < 0)
  {
    return false;
  }
  else
  {
    return true;
  }
}

bool MapLayer::insert(const Corner& l_feature, const int& i, const int& j)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::insert(Corner) --- " << msg;
#endif
    return false;
  }

  // Check if memory for cell is already allocated
  Cell* c = &(*this)(i, j);
  if (c->data == nullptr)
  {
    c->data = new CellData();
  }

  // Check if cell already has some corner feature
  if (c->data->corner_features_ == nullptr)
  {
    c->data->corner_features_ = new std::vector<Corner>();
    c->data->candidate_corner_features_ = new std::vector<Corner>();
  }

  if (c->data->candidate_corner_features_->size() < min_corner_obsvs_ - 1)  // insert a candidate (not enough
                                                                            // observations yet)
  {
    c->data->candidate_corner_features_->push_back(l_feature);

    return false;
  }
  else if (c->data->candidate_corner_features_->size() == min_corner_obsvs_ - 1)  // we reached the minimum
                                                                                  // number of observations
  {
    c->data->candidate_corner_features_->push_back(l_feature);

    // Compute the mean of the candidates
    uint32_t n_candidates = c->data->candidate_corner_features_->size();
    Point l_pt(0, 0, 0);
    for (uint32_t k = 0; k < n_candidates; ++k)
    {
      Corner c1 = (*c->data->candidate_corner_features_)[k];

      l_pt.x_ += c1.pos_.x_;
      l_pt.y_ += c1.pos_.y_;
      l_pt.z_ += c1.pos_.z_;
      l_pt.intensity_ += c1.pos_.intensity_;
    }
    l_pt.x_ /= n_candidates;
    l_pt.y_ /= n_candidates;
    l_pt.z_ /= n_candidates;
    l_pt.intensity_ /= n_candidates;

    // Insert it in the map
    Corner l_corner(l_pt, 0);
    //    c->data->corner_features_->push_back(l_corner);
    c->data->corner_features_->push_back(l_feature);
    n_corner_features_++;
  }
  else if (c->data->candidate_corner_features_->size() >= min_corner_obsvs_)  // normal insertion after
                                                                              // reaching the minimum number
                                                                              // of observations
  {
    c->data->corner_features_->push_back(l_feature);
    n_corner_features_++;
  }

  // Mark cell as occupied in pointer array
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));
  corner_set_.insert(idx);

  return true;
}

bool MapLayer::insert(const Corner& l_feature)
{
  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(l_feature.pos_.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(l_feature.pos_.y_ / resolution_ + .49));

  return insert(l_feature, l_i, l_j);
}

bool MapLayer::directInsert(const Corner& l_feature, const int& i, const int& j)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::insert(Corner) --- " << msg;
#endif
    return false;
  }

  // Check if memory for cell is already allocated
  Cell* c = &(*this)(i, j);
  if (c->data == nullptr)
  {
    c->data = new CellData();
  }

  // Check if cell already has some corner feature
  if (c->data->corner_features_ == nullptr)
  {
    c->data->corner_features_ = new std::vector<Corner>();
    c->data->candidate_corner_features_ = new std::vector<Corner>();
  }

  c->data->corner_features_->push_back(l_feature);
  n_corner_features_++;

  // Mark cell as occupied in pointer array
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));
  corner_set_.insert(idx);

  return true;
}

bool MapLayer::directInsert(const Corner& l_feature)
{
  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(l_feature.pos_.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(l_feature.pos_.y_ / resolution_ + .49));

  return directInsert(l_feature, l_i, l_j);
}

bool MapLayer::insert(const Planar& l_feature, const int& i, const int& j)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::insert(Planar) --- " << msg;
#endif
    return false;
  }

  // Check if memory for cell is already allocated
  Cell* c = &(*this)(i, j);
  if (c->data == nullptr)
  {
    c->data = new CellData();
  }

  // Check if cell already has some planar feature
  if (c->data->planar_features_ == nullptr)
  {
    c->data->planar_features_ = new std::vector<Planar>();
    c->data->candidate_planar_features_ = new std::vector<Planar>();
  }

  if (c->data->candidate_planar_features_->size() < min_planar_obsvs_ - 1)  // insert a candidate (not enough
                                                                            // observations yet)
  {
    c->data->candidate_planar_features_->push_back(l_feature);

    return false;
  }
  else if (c->data->candidate_planar_features_->size() == min_planar_obsvs_ - 1)  // we reached the minimum
                                                                                  // number of observations
  {
    c->data->candidate_planar_features_->push_back(l_feature);

    // Compute the mean of the candidates
    uint32_t n_candidates = c->data->candidate_planar_features_->size();
    Point l_pt(0, 0, 0);
    for (uint32_t k = 0; k < n_candidates; ++k)
    {
      Planar p1 = (*c->data->candidate_planar_features_)[k];

      l_pt.x_ += p1.pos_.x_;
      l_pt.y_ += p1.pos_.y_;
      l_pt.z_ += p1.pos_.z_;
      l_pt.intensity_ += p1.pos_.intensity_;
    }
    l_pt.x_ /= n_candidates;
    l_pt.y_ /= n_candidates;
    l_pt.z_ /= n_candidates;
    l_pt.intensity_ /= n_candidates;

    // Insert it in the map
    Planar l_planar(l_pt, 0);
    //    c->data->planar_features_->push_back(l_planar);
    c->data->planar_features_->push_back(l_feature);
    n_planar_features_++;
  }
  else if (c->data->candidate_planar_features_->size() >= min_planar_obsvs_)  // normal insertion after reaching
                                                                              // the minimum number of
                                                                              // observations
  {
    c->data->planar_features_->push_back(l_feature);
    n_planar_features_++;
  }

  // Mark cell as occupied in pointer array
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));
  planar_set_.insert(idx);

  return true;
}

bool MapLayer::insert(const Planar& l_feature)
{
  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(l_feature.pos_.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(l_feature.pos_.y_ / resolution_ + .49));

  return insert(l_feature, l_i, l_j);
}

bool MapLayer::directInsert(const Planar& l_feature, const int& i, const int& j)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::insert(Planar) --- " << msg;
#endif
    return false;
  }

  // Check if memory for cell is already allocated
  Cell* c = &(*this)(i, j);
  if (c->data == nullptr)
  {
    c->data = new CellData();
  }

  // Check if cell already has some planar feature
  if (c->data->planar_features_ == nullptr)
  {
    c->data->planar_features_ = new std::vector<Planar>();
    c->data->candidate_planar_features_ = new std::vector<Planar>();
  }

  c->data->planar_features_->push_back(l_feature);
  n_planar_features_++;

  // Mark cell as occupied in pointer array
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));
  planar_set_.insert(idx);

  return true;
}

bool MapLayer::directInsert(const Planar& l_feature)
{
  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(l_feature.pos_.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(l_feature.pos_.y_ / resolution_ + .49));

  return directInsert(l_feature, l_i, l_j);
}

bool MapLayer::insert(const Point& l_feature, const int& i, const int& j)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::insert(Ground Plane) --- " << msg;
#endif
    return false;
  }

  // Check if memory for cell is already allocated
  Cell* c = &(*this)(i, j);
  if (c->data == nullptr)
  {
    c->data = new CellData();
  }

  // Check if cell already has some planar feature
  if (c->data->ground_plane_features_ == nullptr)
  {
    c->data->ground_plane_features_ = new std::vector<Point>();
    c->data->candidate_ground_plane_features_ = new std::vector<Point>();
  }

  if (c->data->candidate_ground_plane_features_->size() < min_ground_plane_obsvs_ - 1)  // insert a candidate (not enough
                                                                                        // observations yet)
  {
    c->data->candidate_ground_plane_features_->push_back(l_feature);

    return false;
  }
  else if (c->data->candidate_ground_plane_features_->size() == min_ground_plane_obsvs_ - 1)  // we reached the minimum
                                                                                              // number of observations
  {
    c->data->candidate_ground_plane_features_->push_back(l_feature);

    // Compute the mean of the candidates
    uint32_t n_candidates = c->data->candidate_ground_plane_features_->size();
    Point l_pt(0, 0, 0);
    for (uint32_t k = 0; k < n_candidates; ++k)
    {
      Point p1 = (*c->data->candidate_ground_plane_features_)[k];

      l_pt.x_ += p1.x_;
      l_pt.y_ += p1.y_;
      l_pt.z_ += p1.z_;
    }
    l_pt.x_ /= n_candidates;
    l_pt.y_ /= n_candidates;
    l_pt.z_ /= n_candidates;

    // Insert it in the map
    c->data->ground_plane_features_->push_back(l_feature);
    n_ground_plane_features_++;
  }
  else if (c->data->candidate_ground_plane_features_->size() >= min_ground_plane_obsvs_)  // normal insertion after reaching
                                                                                          // the minimum number of
                                                                                          // observations
  {
    c->data->ground_plane_features_->push_back(l_feature);
    n_ground_plane_features_++;
  }

  // Mark cell as occupied in pointer array
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));
  ground_plane_set_.insert(idx);

  return true;
}

bool MapLayer::insert(const Point& l_feature)
{
  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(l_feature.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(l_feature.y_ / resolution_ + .49));

  return insert(l_feature, l_i, l_j);
}

bool MapLayer::directInsert(const Point& l_feature, const int& i, const int& j)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::insert(Planar) --- " << msg;
#endif
    return false;
  }

  // Check if memory for cell is already allocated
  Cell* c = &(*this)(i, j);
  if (c->data == nullptr)
  {
    c->data = new CellData();
  }

  // Check if cell already has some planar feature
  if (c->data->ground_plane_features_ == nullptr)
  {
    c->data->ground_plane_features_ = new std::vector<Point>();
    c->data->candidate_ground_plane_features_ = new std::vector<Point>();
  }

  c->data->ground_plane_features_->push_back(l_feature);
  n_ground_plane_features_++;

  // Mark cell as occupied in pointer array
  int l_i = i - static_cast<int>(std::round(origin_.x_ / resolution_ + .49));
  int l_j = j - static_cast<int>(std::round(origin_.y_ / resolution_ + .49));
  int idx = l_i + l_j * static_cast<int>(std::round(width_ / resolution_ + .49));
  ground_plane_set_.insert(idx);

  return true;
}

bool MapLayer::directInsert(const Point& l_feature)
{
  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(l_feature.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(l_feature.y_ / resolution_ + .49));

  return directInsert(l_feature, l_i, l_j);
}

bool MapLayer::update(const Corner& old_corner, const Corner& new_corner)
{
  // Compute grid coordinates for the floating point old Landmark location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(old_corner.pos_.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(old_corner.pos_.y_ / resolution_ + .49));

  // Access cell of old corner
  Cell l_cell = (*this)(l_i, l_j);
  std::vector<Corner>* l_corners = nullptr;
  if (l_cell.data != nullptr)
  {
    l_corners = l_cell.data->corner_features_;
  }

  if (l_corners != nullptr)
  {
    // Find the corner and update it
    for (size_t i = 0; i < l_corners->size(); i++)
    {
      Corner l_corner = (*l_corners)[i];

      if (std::fabs(l_corner.pos_.x_ - old_corner.pos_.x_) < 1e-5 && std::fabs(l_corner.pos_.y_ - old_corner.pos_.y_) < 1e-5 && std::fabs(l_corner.pos_.z_ - old_corner.pos_.z_) < 1e-5)
      {
        // Check if new corner lies on the same cell of the source one
        int new_l_i = static_cast<int>(std::round(new_corner.pos_.x_ / resolution_ + .49));
        int new_l_j = static_cast<int>(std::round(new_corner.pos_.y_ / resolution_ + .49));

        if (new_l_i != l_i || new_l_j != l_j)
        {
          (*this)(l_i, l_j).data->corner_features_->erase((*this)(l_i, l_j).data->corner_features_->begin() + i);
          insert(new_corner);
        }
        else
        {
          (*(*this)(l_i, l_j).data->corner_features_)[i] = new_corner;
        }

        return true;
      }
    }
  }

#if VERBOSE == 1
  std::cout << "WARNING (MapLayer::update): Trying to update a corner that is "
               "not on the map... "
            << std::endl;
#endif
  return false;
}

bool MapLayer::update(const Planar& old_planar, const Planar& new_planar)
{
  // Compute grid coordinates for the floating point old Landmark location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(old_planar.pos_.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(old_planar.pos_.y_ / resolution_ + .49));

  // Access cell of old planar
  Cell l_cell = (*this)(l_i, l_j);
  std::vector<Planar>* l_planars = nullptr;
  if (l_cell.data != nullptr)
  {
    l_planars = l_cell.data->planar_features_;
  }

  if (l_planars != nullptr)
  {
    // Find the planar and update it
    for (size_t i = 0; i < l_planars->size(); i++)
    {
      Planar l_planar = (*l_planars)[i];

      if (std::fabs(l_planar.pos_.x_ - old_planar.pos_.x_) < 1e-5 && std::fabs(l_planar.pos_.y_ - old_planar.pos_.y_) < 1e-5 && std::fabs(l_planar.pos_.z_ - old_planar.pos_.z_) < 1e-5)
      {
        // Check if new planar lies on the same cell of the source one
        int new_l_i = static_cast<int>(std::round(new_planar.pos_.x_ / resolution_ + .49));
        int new_l_j = static_cast<int>(std::round(new_planar.pos_.y_ / resolution_ + .49));

        if (new_l_i != l_i || new_l_j != l_j)
        {
          (*this)(l_i, l_j).data->planar_features_->erase((*this)(l_i, l_j).data->planar_features_->begin() + i);
          insert(new_planar);
        }
        else
        {
          (*(*this)(l_i, l_j).data->planar_features_)[i] = new_planar;
        }

        return true;
      }
    }
  }

#if VERBOSE == 1
  std::cout << "WARNING (MapLayer::update): Trying to update a planar that is "
               "not on the map... "
            << std::endl;
#endif
  return false;
}

bool MapLayer::update(const Point& old_ground_point, const Point& new_ground_point)
{
  // Compute grid coordinates for the floating point old Landmark location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(old_ground_point.x_ / resolution_ + .49));
  int l_j = static_cast<int>(std::round(old_ground_point.y_ / resolution_ + .49));

  // Access cell of old planar
  Cell l_cell = (*this)(l_i, l_j);
  std::vector<Point>* l_ground_points = nullptr;
  if (l_cell.data != nullptr)
  {
    l_ground_points = l_cell.data->ground_plane_features_;
  }

  if (l_ground_points != nullptr)
  {
    // Find the planar and update it
    for (size_t i = 0; i < l_ground_points->size(); i++)
    {
      Point l_ground_point = (*l_ground_points)[i];

      if (std::fabs(l_ground_point.x_ - old_ground_point.x_) < 1e-5 && std::fabs(l_ground_point.y_ - old_ground_point.y_) < 1e-5 && std::fabs(l_ground_point.z_ - old_ground_point.z_) < 1e-5)
      {
        // Check if new planar lies on the same cell of the source one
        int new_l_i = static_cast<int>(std::round(new_ground_point.x_ / resolution_ + .49));
        int new_l_j = static_cast<int>(std::round(new_ground_point.y_ / resolution_ + .49));

        if (new_l_i != l_i || new_l_j != l_j)
        {
          (*this)(l_i, l_j).data->ground_plane_features_->erase((*this)(l_i, l_j).data->ground_plane_features_->begin() + i);
          insert(new_ground_point);
        }
        else
        {
          (*(*this)(l_i, l_j).data->ground_plane_features_)[i] = new_ground_point;
        }

        return true;
      }
    }
  }

#if VERBOSE == 1
  std::cout << "WARNING (MapLayer::update): Trying to update a ground point that is "
               "not on the map... "
            << std::endl;
#endif
  return false;
}

void MapLayer::downsampleCorners()
{
  for (const auto& i : corner_set_)
  {
    if (cell_vec_[i].data == nullptr)
    {
      continue;
    }
    std::vector<Corner>* l_corners = cell_vec_[i].data->corner_features_;
    if (l_corners == nullptr)
    {
      continue;
    }

    auto size = static_cast<float>(l_corners->size());
    if (size == 0)
      continue;
    Point l_pt(0, 0, 0);
    for (const auto& corner : *l_corners)
    {
      l_pt.x_ += corner.pos_.x_;
      l_pt.y_ += corner.pos_.y_;
      l_pt.z_ += corner.pos_.z_;
    }
    l_pt.x_ /= size;
    l_pt.y_ /= size;
    l_pt.z_ /= size;

    cell_vec_[i].data->corner_features_->clear();
    Corner c(l_pt, 0);
    *(cell_vec_[i].data->corner_features_) = { c };
  }
}

void MapLayer::downsamplePlanars()
{
  for (const auto& i : planar_set_)
  {
    if (cell_vec_[i].data == nullptr)
    {
      continue;
    }
    std::vector<Planar>* l_planars = cell_vec_[i].data->planar_features_;
    if (l_planars == nullptr)
    {
      continue;
    }

    auto size = static_cast<float>(l_planars->size());
    if (size == 0)
      continue;
    Point l_pt(0, 0, 0);
    for (const auto& planar : *l_planars)
    {
      l_pt.x_ += planar.pos_.x_;
      l_pt.y_ += planar.pos_.y_;
      l_pt.z_ += planar.pos_.z_;
    }
    l_pt.x_ /= size;
    l_pt.y_ /= size;
    l_pt.z_ /= size;

    cell_vec_[i].data->planar_features_->clear();
    Planar p(l_pt, 0);
    *(cell_vec_[i].data->planar_features_) = { p };
  }
}

void MapLayer::downsampleGroundPoints()
{
  for (const auto& i : ground_plane_set_)
  {
    if (cell_vec_[i].data == nullptr)
    {
      continue;
    }
    std::vector<Point>* l_ground_points = cell_vec_[i].data->ground_plane_features_;
    if (l_ground_points == nullptr)
    {
      continue;
    }

    auto size = static_cast<float>(l_ground_points->size());
    if (size == 0)
      continue;
    Point l_pt(0, 0, 0);
    for (const auto& point : *l_ground_points)
    {
      l_pt.x_ += point.x_;
      l_pt.y_ += point.y_;
      l_pt.z_ += point.z_;
    }
    l_pt.x_ /= size;
    l_pt.y_ /= size;
    l_pt.z_ /= size;

    cell_vec_[i].data->ground_plane_features_->clear();
    *(cell_vec_[i].data->ground_plane_features_) = { l_pt };
  }
}

void MapLayer::clear()
{
  // Clear feature counts
  n_corner_features_ = 0;
  n_planar_features_ = 0;
  n_ground_plane_features_ = 0;

  // Clear the index sets
  corner_set_.clear();
  planar_set_.clear();
  ground_plane_set_.clear();

  // Clear feature vectors in each cell (but keep memory allocated)
  for (auto& cell : cell_vec_)
  {
    if (cell.data != nullptr)
    {
      // Clear corner features
      if (cell.data->corner_features_ != nullptr)
      {
        cell.data->corner_features_->clear();
      }

      if (cell.data->candidate_corner_features_ != nullptr)
      {
        cell.data->candidate_corner_features_->clear();
      }

      // Clear planar features
      if (cell.data->planar_features_ != nullptr)
      {
        cell.data->planar_features_->clear();
      }

      if (cell.data->candidate_planar_features_ != nullptr)
      {
        cell.data->candidate_planar_features_->clear();
      }

      // Clear ground plane features
      if (cell.data->ground_plane_features_ != nullptr)
      {
        cell.data->ground_plane_features_->clear();
      }

      if (cell.data->candidate_ground_plane_features_ != nullptr)
      {
        cell.data->candidate_ground_plane_features_->clear();
      }
    }
  }
}

bool MapLayer::getAdjacent(const int& i, const int& j, const int& layers, std::vector<Cell>& adjacent)
{
  try
  {
    check(i, j);
  }
  catch (char const* msg)
  {
#if VERBOSE == 1
    std::cout << "MapLayer::GetAdjacent() --- " << msg;
#endif
    return false;
  }

  if (layers == 1 || layers == 2)
  {
    // Compute bottom and upper bounds of indexes
    int i_min = (layers == 1) ? i - 1 : i - 2;
    int i_max = (layers == 1) ? i + 1 : i + 2;
    int j_min = (layers == 1) ? j - 1 : j - 2;
    int j_max = (layers == 1) ? j + 1 : j + 2;

    // Resize the input array
    size_t size = (layers == 1) ? 8 : 24;
    adjacent.resize(size);

    // Find and store adjacent cells
    int idx = 0;
    for (int n = i_min; n <= i_max; n++)
    {
      for (int m = j_min; m <= j_max; m++)
      {
        if (n <= (origin_.x_ + width_) / resolution_ && n >= origin_.x_ / resolution_ && m <= (origin_.y_ + lenght_) / resolution_ && m >= origin_.y_ / resolution_ && !(n == i && m == j))
        {
          adjacent[idx] = (*this)(n, m);
          idx++;
        }
        else
        {
          adjacent[idx] = Cell();
          continue;
        }
      }
    }
    return true;
  }
  else
  {
#if VERBOSE == 1
    std::cout << "WARNING: Invalid number of adjacent layers. Only 1 or 2 adjacent "
                 "layers are supported.";
#endif
    return false;
  }
}

bool MapLayer::getAdjacent(const float& i, const float& j, const int& layers, std::vector<Cell>& adjacent)
{
  // Compute grid coordinates for the floating point Feature/Landmark location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int l_i = static_cast<int>(std::round(i / resolution_ + .49));
  int l_j = static_cast<int>(std::round(j / resolution_ + .49));

  return getAdjacent(l_i, l_j, layers, adjacent);
}

bool MapLayer::findNearest(const Corner& input, Corner& nearest, float& sdist)
{
  if (n_corner_features_ == 0)
  {
    return false;
  }

  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int i = static_cast<int>(std::round(input.pos_.x_ / resolution_ + .49));
  int j = static_cast<int>(std::round(input.pos_.y_ / resolution_ + .49));

  // Enumerator used to go through the nearest neighbor search
  enum moves
  {
    ORIGIN,
    RIGHT,
    DOWN,
    LEFT,
    UP,
    DONE
  };
  moves move = ORIGIN;

  // Target cell current index
  int l_i, l_j;
  // level of search (level = 1 means searching on adjacent cells)
  int level = 0;
  // iterator to move into the desired next cell
  int it = 0;
  // distance checker
  sdist = std::numeric_limits<float>::max();
  // booleans for stop criteria
  bool found_solution;
  bool valid_iteration;

  do
  {
    valid_iteration = false;
    found_solution = false;
    do
    {
      switch (move)
      {
        case ORIGIN:
          try
          {
            check(i, j);
          }
          catch (char const* msg)
          {
#if VERBOSE == 1
            std::cout << "MapLayer::findNearest(Corner) --- " << msg;
#endif
            return false;
          }

          // Set cell indexes where to find correspondences
          l_i = i;
          l_j = j;
          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // End search if we found a correspondence in the source cell
          move = DONE;
          break;
        case RIGHT:
          // Compute cell indexes
          l_i = i - level + it;
          l_j = j + level;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = DOWN;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Found solution if there is any feature in the target cell
          if (l_i == i + level)
          {
            move = DOWN;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case DOWN:
          // Compute cell indexes
          l_i = i + level;
          l_j = j + level - it;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = LEFT;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          if (l_j == j - level)
          {
            move = LEFT;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case LEFT:
          // Compute cell indexes
          l_i = i + level - it;
          l_j = j - level;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = UP;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          if (l_i == i - level)
          {
            move = UP;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case UP:
          // Compute cell indexes
          l_i = i - level;
          l_j = j - level + it;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            it = 0;
            move = DONE;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          // The '-1' is to not repeat the first iterator (started on RIGHT)
          if (l_j == j + level - 1)
          {
            move = DONE;
            it = 0;
          }
          else
          {
            it++;
          }
          break;
        case DONE:
          move = RIGHT;
          it = 0;
          continue;
      }

      std::vector<Corner>* l_corners = nullptr;
      if ((*this)(l_i, l_j).data != nullptr)
      {
        l_corners = (*this)(l_i, l_j).data->corner_features_;
      }
      if (l_corners != nullptr)
      {
        // Found solution if there is any feature in the target cell
        found_solution = found_solution | !l_corners->empty();

        // ------- Use euclidean distance to find correspondences
        // ------- Grid map is used to limit the search space
        for (const auto& feature : *l_corners)
        {
          float dist = input.pos_.distance(feature.pos_);
          if (dist < sdist)
          {
            sdist = dist;
            nearest = feature;
          }
        }
      }

      // ---------------------------------------------------------------------------

    } while (move != DONE);

    level++;
  } while (level < 2 && valid_iteration && !found_solution);

  return found_solution;
}

bool MapLayer::findNearest(const Planar& input, Planar& nearest, float& sdist)
{
  if (n_planar_features_ == 0)
  {
    return false;
  }

  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int i = static_cast<int>(std::round(input.pos_.x_ / resolution_ + .49));
  int j = static_cast<int>(std::round(input.pos_.y_ / resolution_ + .49));

  // Enumerator used to go through the nearest neighbor search
  enum moves
  {
    ORIGIN,
    RIGHT,
    DOWN,
    LEFT,
    UP,
    DONE
  };
  moves move = ORIGIN;

  // Target cell current index
  int l_i, l_j;
  // level of search (level = 1 means searching on adjacent cells)
  int level = 0;
  // iterator to move into the desired next cell
  int it = 0;
  // distance checker
  sdist = std::numeric_limits<float>::max();
  // booleans for stop criteria
  bool found_solution;
  bool valid_iteration;

  do
  {
    valid_iteration = false;
    found_solution = false;
    do
    {
      switch (move)
      {
        case ORIGIN:
          try
          {
            check(i, j);
          }
          catch (char const* msg)
          {
#if VERBOSE == 1
            std::cout << "MapLayer::findNearest(Planar) --- " << msg;
#endif
            return false;
          }

          // Set cell indexes where to find correspondences
          l_i = i;
          l_j = j;
          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // End search if we found a correspondence in the source cell
          move = DONE;
          break;
        case RIGHT:
          // Compute cell indexes
          l_i = i - level + it;
          l_j = j + level;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = DOWN;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Found solution if there is any feature in the target cell
          if (l_i == i + level)
          {
            move = DOWN;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case DOWN:
          // Compute cell indexes
          l_i = i + level;
          l_j = j + level - it;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = LEFT;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          if (l_j == j - level)
          {
            move = LEFT;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case LEFT:
          // Compute cell indexes
          l_i = i + level - it;
          l_j = j - level;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = UP;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          if (l_i == i - level)
          {
            move = UP;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case UP:
          // Compute cell indexes
          l_i = i - level;
          l_j = j - level + it;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            it = 0;
            move = DONE;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          // The '-1' is to not repeat the first iterator (started on RIGHT)
          if (l_j == j + level - 1)
          {
            move = DONE;
            it = 0;
          }
          else
          {
            it++;
          }
          break;
        case DONE:
          move = RIGHT;
          it = 0;
          continue;
      }

      std::vector<Planar>* l_planars = nullptr;
      if ((*this)(l_i, l_j).data != nullptr)
      {
        l_planars = (*this)(l_i, l_j).data->planar_features_;
      }
      if (l_planars != nullptr)
      {
        // Found solution if there is any feature in the target cell
        found_solution = found_solution | !l_planars->empty();

        // ------- Use euclidean distance to find correspondences
        // ------- Grid map is used to limit the search space
        for (const auto& feature : *l_planars)
        {
          float dist = input.pos_.distance(feature.pos_);
          if (dist < sdist)
          {
            sdist = dist;
            nearest = feature;
          }
        }
      }

      // ---------------------------------------------------------------------------

    } while (move != DONE);

    level++;
  } while (level < 2 && valid_iteration && !found_solution);

  return found_solution;
}

bool MapLayer::findNearest(const Point& input, Point& nearest, float& sdist)
{
  if (n_ground_plane_features_ == 0)
  {
    return false;
  }

  // Compute grid coordinates for the floating point Feature location
  // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
  int i = static_cast<int>(std::round(input.x_ / resolution_ + .49));
  int j = static_cast<int>(std::round(input.y_ / resolution_ + .49));

  // Enumerator used to go through the nearest neighbor search
  enum moves
  {
    ORIGIN,
    RIGHT,
    DOWN,
    LEFT,
    UP,
    DONE
  };
  moves move = ORIGIN;

  // Target cell current index
  int l_i, l_j;
  // level of search (level = 1 means searching on adjacent cells)
  int level = 0;
  // iterator to move into the desired next cell
  int it = 0;
  // distance checker
  sdist = std::numeric_limits<float>::max();
  // booleans for stop criteria
  bool found_solution;
  bool valid_iteration;

  do
  {
    valid_iteration = false;
    found_solution = false;
    do
    {
      switch (move)
      {
        case ORIGIN:
          try
          {
            check(i, j);
          }
          catch (char const* msg)
          {
#if VERBOSE == 1
            std::cout << "MapLayer::findNearest(Ground Plane) --- " << msg;
#endif
            return false;
          }

          // Set cell indexes where to find correspondences
          l_i = i;
          l_j = j;
          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // End search if we found a correspondence in the source cell
          move = DONE;
          break;
        case RIGHT:
          // Compute cell indexes
          l_i = i - level + it;
          l_j = j + level;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = DOWN;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Found solution if there is any feature in the target cell
          if (l_i == i + level)
          {
            move = DOWN;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case DOWN:
          // Compute cell indexes
          l_i = i + level;
          l_j = j + level - it;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = LEFT;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          if (l_j == j - level)
          {
            move = LEFT;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case LEFT:
          // Compute cell indexes
          l_i = i + level - it;
          l_j = j - level;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            move = UP;
            it = 1;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          if (l_i == i - level)
          {
            move = UP;
            it = 1;
          }
          else
          {
            it++;
          }
          break;
        case UP:
          // Compute cell indexes
          l_i = i - level;
          l_j = j - level + it;
          try
          {
            check(l_i, l_j);
          }
          catch (char const* msg)
          {
            it = 0;
            move = DONE;
            continue;
          }

          // The iteration is valid since (l_i, l_j) passed in the try - catch
          valid_iteration = true;
          // Update the next movement and the iterator
          // The '-1' is to not repeat the first iterator (started on RIGHT)
          if (l_j == j + level - 1)
          {
            move = DONE;
            it = 0;
          }
          else
          {
            it++;
          }
          break;
        case DONE:
          move = RIGHT;
          it = 0;
          continue;
      }

      std::vector<Point>* l_ground_points = nullptr;
      if ((*this)(l_i, l_j).data != nullptr)
      {
        l_ground_points = (*this)(l_i, l_j).data->ground_plane_features_;
      }
      if (l_ground_points != nullptr)
      {
        // Found solution if there is any feature in the target cell
        found_solution = found_solution | !l_ground_points->empty();

        // ------- Use euclidean distance to find correspondences
        // ------- Grid map is used to limit the search space
        for (const auto& feature : *l_ground_points)
        {
          float dist = input.distance(feature);
          if (dist < sdist)
          {
            sdist = dist;
            nearest = feature;
          }
        }
      }

      // ---------------------------------------------------------------------------

    } while (move != DONE);

    level++;
  } while (level < 2 && valid_iteration && !found_solution);

  return found_solution;
}

void MapLayer::deallocateAllMem()
{
  for (size_t idx = 0; idx < cell_vec_.size(); idx++)
  {
    if (cell_vec_[idx].data != nullptr)
    {
      if (cell_vec_[idx].data->candidate_corner_features_ != nullptr)
      {
        delete cell_vec_[idx].data->candidate_corner_features_;
        cell_vec_[idx].data->candidate_corner_features_ = nullptr;
      }
      if (cell_vec_[idx].data->candidate_planar_features_ != nullptr)
      {
        delete cell_vec_[idx].data->candidate_planar_features_;
        cell_vec_[idx].data->candidate_planar_features_ = nullptr;
      }
      if (cell_vec_[idx].data->corner_features_ != nullptr)
      {
        delete cell_vec_[idx].data->corner_features_;
        cell_vec_[idx].data->corner_features_ = nullptr;
      }
      if (cell_vec_[idx].data->planar_features_ != nullptr)
      {
        delete cell_vec_[idx].data->planar_features_;
        cell_vec_[idx].data->planar_features_ = nullptr;
      }
      if (cell_vec_[idx].data->is_occupied_ != nullptr)
      {
        delete cell_vec_[idx].data->is_occupied_;
        cell_vec_[idx].data->is_occupied_ = nullptr;
      }
      delete cell_vec_[idx].data;
      cell_vec_[idx].data = nullptr;
    }
  }

  // Clear the index sets since all data is now invalid
  corner_set_.clear();
  planar_set_.clear();
  ground_plane_set_.clear();

  // Also reset feature counts
  n_corner_features_ = 0;
  n_planar_features_ = 0;
  n_ground_plane_features_ = 0;
}

MapLayer::~MapLayer()
{
}

OccupancyMap::OccupancyMap(const Parameters& params, const Pose& origin_offset, const uint32_t& min_planar_obsvs, const uint32_t& min_corner_obsvs, const uint32_t& min_ground_obsvs)
{
  // Read input parameters
  origin_.x_ = params.gridmap_origin_x_ + origin_offset.x_;
  origin_.y_ = params.gridmap_origin_y_ + origin_offset.y_;
  origin_.z_ = params.gridmap_origin_z_;
  resolution_ = params.gridmap_resolution_;
  resolution_z_ = resolution_;
  width_ = params.gridmap_width_;
  lenght_ = params.gridmap_lenght_;
  height_ = params.gridmap_height_;
  zmin_ = 0;
  zmax_ = static_cast<int>(std::round(height_ / resolution_z_)) - 1;
  planes_ = {};

  // Initialize multi-layer grid map
  float i = origin_.z_;
  while (i < origin_.z_ + height_)
  {
    int layer_num;
    getLayerNumber(i, layer_num);
    layers_map_[layer_num] = MapLayer(params, origin_offset);
    layers_map_[layer_num].min_planar_obsvs_ = min_planar_obsvs;
    layers_map_[layer_num].min_corner_obsvs_ = min_corner_obsvs;
    layers_map_[layer_num].min_ground_plane_obsvs_ = min_ground_obsvs;
    i += resolution_z_;
  }
}

OccupancyMap::OccupancyMap(const OccupancyMap& grid_map)
{
  this->layers_map_ = grid_map.layers_map_;
  this->resolution_ = grid_map.resolution_;
  this->origin_ = grid_map.origin_;
  this->lenght_ = grid_map.lenght_;
  this->width_ = grid_map.width_;
  this->height_ = grid_map.height_;
  this->resolution_z_ = grid_map.resolution_z_;
  this->zmin_ = grid_map.zmin_;
  this->zmax_ = grid_map.zmax_;
  this->planes_ = grid_map.planes_;
}

OccupancyMap::~OccupancyMap()
{
}

bool OccupancyMap::getLayerNumber(const float& z, int& layer_num) const
{
  layer_num = static_cast<int>(std::round((z - origin_.z_) / resolution_z_));
  return !(layer_num < zmin_ || layer_num > zmax_);
}

MapLayer& OccupancyMap::operator()(float z)
{
  int layer_num;
  getLayerNumber(z, layer_num);
  layer_num = (layer_num < zmin_) ? zmin_ : layer_num;
  layer_num = (layer_num > zmax_) ? zmax_ : layer_num;

  return layers_map_[layer_num];
}

Cell& OccupancyMap::operator()(float x, float y, float z)
{
  int layer_num;
  getLayerNumber(z, layer_num);
  layer_num = (layer_num < zmin_) ? zmin_ : layer_num;
  layer_num = (layer_num > zmax_) ? zmax_ : layer_num;

  return layers_map_[layer_num](x, y);
}

std::vector<Corner> OccupancyMap::getCorners()
{
  std::vector<Corner> out_corners;
  for (const auto& layer : layers_map_)
  {
    std::vector<Corner> l_corners = layer.second.getCorners();
    out_corners.insert(out_corners.end(), l_corners.begin(), l_corners.end());
  }

  return out_corners;
}

std::vector<Planar> OccupancyMap::getPlanars()
{
  std::vector<Planar> out_planars;
  for (const auto& layer : layers_map_)
  {
    std::vector<Planar> l_planars = layer.second.getPlanars();
    out_planars.insert(out_planars.end(), l_planars.begin(), l_planars.end());
  }

  return out_planars;
}

std::vector<Point> OccupancyMap::getGroundPoints()
{
  std::vector<Point> out_ground_points;
  for (const auto& layer : layers_map_)
  {
    std::vector<Point> l_ground_points = layer.second.getGroundPoints();
    out_ground_points.insert(out_ground_points.end(), l_ground_points.begin(), l_ground_points.end());
  }

  return out_ground_points;
}

bool OccupancyMap::isInside(const float& x, const float& y, const float& z)
{
  int layer_num;
  getLayerNumber(z, layer_num);
  if (layer_num > zmax_ || layer_num < zmin_)
  {
    return false;
  }
  else
  {
    if (!layers_map_[layer_num].isInside(x, y))
    {
      return false;
    }
    else
    {
      return true;
    }
  }
}

bool OccupancyMap::insert(const Corner& l_feature)
{
  int layer_num;
  if (getLayerNumber(l_feature.pos_.z_, layer_num))
  {
    return layers_map_[layer_num].insert(l_feature);
  }
  else
  {
    return false;
  }
}

bool OccupancyMap::directInsert(const Corner& l_feature)
{
  int layer_num;
  if (getLayerNumber(l_feature.pos_.z_, layer_num))
  {
    return layers_map_[layer_num].directInsert(l_feature);
  }
  else
  {
    return false;
  }
}

bool OccupancyMap::insert(const Planar& l_feature)
{
  int layer_num;
  if (getLayerNumber(l_feature.pos_.z_, layer_num))
  {
    return layers_map_[layer_num].insert(l_feature);
  }
  else
  {
    return false;
  }
}

bool OccupancyMap::directInsert(const Planar& l_feature)
{
  int layer_num;
  if (getLayerNumber(l_feature.pos_.z_, layer_num))
  {
    return layers_map_[layer_num].directInsert(l_feature);
  }
  else
  {
    return false;
  }
}

bool OccupancyMap::insert(const Point& l_feature)
{
  int layer_num;
  if (getLayerNumber(l_feature.z_, layer_num))
  {
    return layers_map_[layer_num].insert(l_feature);
  }
  else
  {
    return false;
  }
}

bool OccupancyMap::directInsert(const Point& l_feature)
{
  int layer_num;
  if (getLayerNumber(l_feature.z_, layer_num))
  {
    return layers_map_[layer_num].directInsert(l_feature);
  }
  else
  {
    return false;
  }
}

bool OccupancyMap::update(const Corner& old_corner, const Corner& new_corner)
{
  int old_layer_num;
  int new_layer_num;
  if (!getLayerNumber(old_corner.pos_.z_, old_layer_num))
  {
    return false;
  }
  if (!getLayerNumber(new_corner.pos_.z_, new_layer_num))
  {
    return false;
  }

  if (old_layer_num == new_layer_num)
  {
    return layers_map_[old_layer_num].update(old_corner, new_corner);
  }
  else
  {
    // Compute grid coordinates for the floating point old corner location
    // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
    int l_i = static_cast<int>(std::round(old_corner.pos_.x_ / resolution_ + .49));
    int l_j = static_cast<int>(std::round(old_corner.pos_.y_ / resolution_ + .49));

    // Access cell of old corner
    Cell l_cell = layers_map_[old_layer_num](l_i, l_j);
    std::vector<Corner>* l_corners = nullptr;
    if (l_cell.data != nullptr)
    {
      l_corners = l_cell.data->corner_features_;
    }

    if (l_corners != nullptr)
    {
      // Find the corner and update it
      for (size_t i = 0; i < l_corners->size(); i++)
      {
        Corner l_corner = (*l_corners)[i];

        if (std::fabs(l_corner.pos_.x_ - old_corner.pos_.x_) < 1e-5 && std::fabs(l_corner.pos_.y_ - old_corner.pos_.y_) < 1e-5 && std::fabs(l_corner.pos_.z_ - old_corner.pos_.z_) < 1e-5)
        {
          layers_map_[old_layer_num](l_i, l_j).data->corner_features_->erase(layers_map_[old_layer_num](l_i, l_j).data->corner_features_->begin() + i);

          insert(new_corner);

          return true;
        }
      }
    }
  }

#if VERBOSE == 1
  std::cout << "WARNING (OcuppancyMap::update): Trying to update a corner that is "
               "not on the map... "
            << std::endl;
#endif
  return false;
}

bool OccupancyMap::update(const Planar& old_planar, const Planar& new_planar)
{
  int old_layer_num;
  int new_layer_num;
  if (!getLayerNumber(old_planar.pos_.z_, old_layer_num))
  {
    return false;
  }
  if (!getLayerNumber(new_planar.pos_.z_, new_layer_num))
  {
    return false;
  }

  if (old_layer_num == new_layer_num)
  {
    return layers_map_[old_layer_num].update(old_planar, new_planar);
  }
  else
  {
    // Compute grid coordinates for the floating point old planar location
    // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
    int l_i = static_cast<int>(std::round(old_planar.pos_.x_ / resolution_ + .49));
    int l_j = static_cast<int>(std::round(old_planar.pos_.y_ / resolution_ + .49));

    // Access cell of old planar
    Cell l_cell = layers_map_[old_layer_num](l_i, l_j);
    std::vector<Planar>* l_planars = nullptr;
    if (l_cell.data != nullptr)
    {
      l_planars = l_cell.data->planar_features_;
    }

    if (l_planars != nullptr)
    {
      // Find the planar and update it
      for (size_t i = 0; i < l_planars->size(); i++)
      {
        Planar l_planar = (*l_planars)[i];

        if (std::fabs(l_planar.pos_.x_ - old_planar.pos_.x_) < 1e-5 && std::fabs(l_planar.pos_.y_ - old_planar.pos_.y_) < 1e-5 && std::fabs(l_planar.pos_.z_ - old_planar.pos_.z_) < 1e-5)
        {
          layers_map_[old_layer_num](l_i, l_j).data->planar_features_->erase(layers_map_[old_layer_num](l_i, l_j).data->planar_features_->begin() + i);

          insert(new_planar);

          return true;
        }
      }
    }
  }

#if VERBOSE == 1
  std::cout << "WARNING (OcuppancyMap::update): Trying to update a planar that is "
               "not on the map... "
            << std::endl;
#endif
  return false;
}

bool OccupancyMap::update(const Point& old_ground_point, const Point& new_ground_point)
{
  int old_layer_num;
  int new_layer_num;
  if (!getLayerNumber(old_ground_point.z_, old_layer_num))
  {
    return false;
  }
  if (!getLayerNumber(new_ground_point.z_, new_layer_num))
  {
    return false;
  }

  if (old_layer_num == new_layer_num)
  {
    return layers_map_[old_layer_num].update(old_ground_point, new_ground_point);
  }
  else
  {
    // Compute grid coordinates for the floating point old planar location
    // .49 is to prevent bad approximations (e.g. 1.49 = 1 & 1.51 = 2)
    int l_i = static_cast<int>(std::round(old_ground_point.x_ / resolution_ + .49));
    int l_j = static_cast<int>(std::round(old_ground_point.y_ / resolution_ + .49));

    // Access cell of old planar
    Cell l_cell = layers_map_[old_layer_num](l_i, l_j);
    std::vector<Point>* l_ground_points = nullptr;
    if (l_cell.data != nullptr)
    {
      l_ground_points = l_cell.data->ground_plane_features_;
    }

    if (l_ground_points != nullptr)
    {
      // Find the planar and update it
      for (size_t i = 0; i < l_ground_points->size(); i++)
      {
        Point l_ground_point = (*l_ground_points)[i];

        if (std::fabs(l_ground_point.x_ - old_ground_point.x_) < 1e-5 && std::fabs(l_ground_point.y_ - old_ground_point.y_) < 1e-5 && std::fabs(l_ground_point.z_ - old_ground_point.z_) < 1e-5)
        {
          layers_map_[old_layer_num](l_i, l_j).data->ground_plane_features_->erase(layers_map_[old_layer_num](l_i, l_j).data->ground_plane_features_->begin() + i);

          insert(new_ground_point);

          return true;
        }
      }
    }
  }

#if VERBOSE == 1
  std::cout << "WARNING (OcuppancyMap::update): Trying to update a ground point that is "
               "not on the map... "
            << std::endl;
#endif
  return false;
}

void OccupancyMap::downsampleCorners()
{
  for (auto& mlayer : layers_map_)
    mlayer.second.downsampleCorners();
}

void OccupancyMap::downsamplePlanars()
{
  for (auto& mlayer : layers_map_)
  {
    mlayer.second.downsamplePlanars();
  }
}

void OccupancyMap::downsampleGroundPoints()
{
  for (auto& mlayer : layers_map_)
  {
    mlayer.second.downsampleGroundPoints();
  }
}

void OccupancyMap::clear()
{
  // Clear all layers
  for (auto& layer : layers_map_)
  {
    layer.second.clear();
  }
}

bool OccupancyMap::getAdjacent(const float& x, const float& y, const float& z, const int& layers, std::vector<Cell>& adjacent)
{
  // Set up data needed to compute the routine
  std::vector<Cell> up_cells;
  std::vector<Cell> layer_cells;
  std::vector<Cell> down_cells;

  int layer_num;
  if (!getLayerNumber(z, layer_num))
  {
    return false;
  }

  // Find the adjacent cells from the layer, and the upward and downward layers
  if (layer_num - 1 > zmin_)
    layers_map_[layer_num - 1].getAdjacent(x, y, layers, down_cells);
  if (layer_num + 1 < zmax_)
    layers_map_[layer_num + 1].getAdjacent(x, y, layers, up_cells);
  if (layer_num > zmin_ && layer_num < zmax_)
    layers_map_[layer_num].getAdjacent(x, y, layers, layer_cells);

  // Insert all the obtained cells in the output array
  adjacent.insert(adjacent.end(), down_cells.begin(), down_cells.end());
  adjacent.insert(adjacent.end(), layer_cells.begin(), layer_cells.end());
  adjacent.insert(adjacent.end(), up_cells.begin(), up_cells.end());

  return !adjacent.empty();
}

bool OccupancyMap::findNearest(const Corner& input, Corner& nearest, float& sdist)
{
  // Set up data needed to compute the routine
  Corner nearest_down, nearest_up, nearest_layer;
  float sdist_down = 1e6, sdist_up = 1e6, sdist_layer = 1e6;

  int layer_num;
  if (!getLayerNumber(input.pos_.z_, layer_num))
  {
    return false;
  }

  // Find the nearest feature in each layer
  bool c1 = layers_map_[layer_num - 1].findNearest(input, nearest_down, sdist_down);
  bool c2 = layers_map_[layer_num + 1].findNearest(input, nearest_up, sdist_up);
  bool c3 = layers_map_[layer_num].findNearest(input, nearest_layer, sdist_layer);

  if (sdist_down < sdist_up && sdist_down < sdist_layer)
  {
    nearest = nearest_down;
    sdist = sdist_down;
  }
  else if (sdist_up < sdist_down && sdist_up < sdist_layer)
  {
    nearest = nearest_up;
    sdist = sdist_up;
  }
  else
  {
    nearest = nearest_layer;
    sdist = sdist_layer;
  }

  return c1 || c2 || c3;
}

bool OccupancyMap::findNearest(const Planar& input, Planar& nearest, float& sdist)
{
  // Set up data needed to compute the routine
  Planar nearest_down, nearest_up, nearest_layer;
  float sdist_down = 1e6, sdist_up = 1e6, sdist_layer = 1e6;

  int layer_num;
  if (!getLayerNumber(input.pos_.z_, layer_num))
  {
    return false;
  }

  // Find the nearest feature in each layer
  bool c1 = layers_map_[layer_num - 1].findNearest(input, nearest_down, sdist_down);
  bool c2 = layers_map_[layer_num + 1].findNearest(input, nearest_up, sdist_up);
  bool c3 = layers_map_[layer_num].findNearest(input, nearest_layer, sdist_layer);

  if (sdist_down < sdist_up && sdist_down < sdist_layer)
  {
    nearest = nearest_down;
    sdist = sdist_down;
  }
  else if (sdist_up < sdist_down && sdist_up < sdist_layer)
  {
    nearest = nearest_up;
    sdist = sdist_up;
  }
  else
  {
    nearest = nearest_layer;
    sdist = sdist_layer;
  }

  return c1 || c2 || c3;
}

bool OccupancyMap::findNearest(const Point& input, Point& nearest, float& sdist)
{
  // Set up data needed to compute the routine
  Point nearest_down, nearest_up, nearest_layer;
  float sdist_down = 1e6, sdist_up = 1e6, sdist_layer = 1e6;

  int layer_num;
  if (!getLayerNumber(input.z_, layer_num))
  {
    return false;
  }

  // Find the nearest feature in each layer
  bool c1 = layers_map_[layer_num - 1].findNearest(input, nearest_down, sdist_down);
  bool c2 = layers_map_[layer_num + 1].findNearest(input, nearest_up, sdist_up);
  bool c3 = layers_map_[layer_num].findNearest(input, nearest_layer, sdist_layer);

  if (sdist_down < sdist_up && sdist_down < sdist_layer)
  {
    nearest = nearest_down;
    sdist = sdist_down;
  }
  else if (sdist_up < sdist_down && sdist_up < sdist_layer)
  {
    nearest = nearest_up;
    sdist = sdist_up;
  }
  else
  {
    nearest = nearest_layer;
    sdist = sdist_layer;
  }

  return c1 || c2 || c3;
}

void OccupancyMap::deallocateAllMem()
{
  for (auto& layer : layers_map_)
  {
    layer.second.deallocateAllMem();
  }
}

}  // namespace vineslam_core
