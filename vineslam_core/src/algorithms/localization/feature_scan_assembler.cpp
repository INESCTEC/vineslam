/**
 * @file feature_scan_assembler.cpp
 * @brief Groups the features of one LiDAR scan by stamp (see feature_scan_assembler.h)
 */

#include <vineslam_core/algorithms/localization/feature_scan_assembler.h>

#include <utility>

namespace vineslam_core
{

bool FeatureScanAssembler::accept(int64_t stamp_ns)
{
  if (stamp_ns < building_.stamp_ns_ || stamp_ns <= completed_stamp_ns_)
  {
    ++stats_.out_of_order_;
    return false;
  }
  if (stamp_ns > building_.stamp_ns_)
  {
    if (parts_ != 0)
    {
      ++stats_.incomplete_;
    }
    building_ = FeatureScan();
    building_.stamp_ns_ = stamp_ns;
    parts_ = 0;
  }
  return true;
}

void FeatureScanAssembler::received(Part part)
{
  parts_ |= part;
  if ((parts_ & required_) != required_)
  {
    return;
  }
  ++stats_.completed_;
  if (has_ready_)
  {
    ++stats_.skipped_;
  }
  // Late duplicates of this scan are out of order
  completed_stamp_ns_ = building_.stamp_ns_;
  ready_ = std::move(building_);
  has_ready_ = true;
  building_ = FeatureScan();
  building_.stamp_ns_ = completed_stamp_ns_;
  parts_ = 0;
}

void FeatureScanAssembler::addCorners(int64_t stamp_ns, std::vector<Corner> corners)
{
  if (accept(stamp_ns))
  {
    building_.corners_ = std::move(corners);
    received(CORNERS);
  }
}

void FeatureScanAssembler::addPlanars(int64_t stamp_ns, std::vector<Planar> planars)
{
  if (accept(stamp_ns))
  {
    building_.planars_ = std::move(planars);
    received(PLANARS);
  }
}

void FeatureScanAssembler::addGround(int64_t stamp_ns, SemiPlane ground)
{
  if (accept(stamp_ns))
  {
    building_.ground_ = std::move(ground);
    received(GROUND);
  }
}

void FeatureScanAssembler::addLessFlat(int64_t stamp_ns, std::vector<Planar> less_flat)
{
  if (accept(stamp_ns))
  {
    building_.less_flat_ = std::move(less_flat);
    received(LESS_FLAT);
  }
}

void FeatureScanAssembler::addLessSharp(int64_t stamp_ns, std::vector<Corner> less_sharp)
{
  if (accept(stamp_ns))
  {
    building_.less_sharp_ = std::move(less_sharp);
    received(LESS_SHARP);
  }
}

void FeatureScanAssembler::addOutliers(int64_t stamp_ns, std::vector<Point> outliers)
{
  if (accept(stamp_ns))
  {
    building_.outliers_ = std::move(outliers);
    received(OUTLIERS);
  }
}

bool FeatureScanAssembler::take(FeatureScan& scan)
{
  if (!has_ready_)
  {
    return false;
  }
  scan = std::move(ready_);
  ready_ = FeatureScan();
  has_ready_ = false;
  ++stats_.taken_;
  return true;
}

}  // namespace vineslam_core
