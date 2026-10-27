/**
 * @file feature_scan_assembler.h
 * @brief Groups the features of one LiDAR scan, published on separate topics, by their stamp
 *
 * The feature extractor publishes corners, planars and ground points of a scan on separate topics,
 * all with the stamp of the scan. Using the latest message of each topic independently can mix
 * features of different scans in one update. FeatureScanAssembler only delivers a scan once all
 * its parts arrived with the same stamp, and counts what had to be dropped.
 */

#pragma once

#include <vineslam_core/data_structures/features/feature.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace vineslam_core
{

/** @brief Features of one LiDAR scan, in the robot frame at the scan time */
struct FeatureScan
{
  int64_t stamp_ns_ = 0;  ///< Scan stamp [ns]
  std::vector<Corner> corners_;
  std::vector<Planar> planars_;
  SemiPlane ground_;
  // LeGO-LOAM sets (only with FeatureScanAssembler::requireLegoSets())
  std::vector<Planar> less_flat_;
  std::vector<Corner> less_sharp_;
  std::vector<Point> outliers_;
};

/** @brief Counters of FeatureScanAssembler */
struct FeatureScanAssemblerStats
{
  size_t completed_ = 0;     ///< Scans with all parts
  size_t taken_ = 0;         ///< Scans delivered by take()
  size_t incomplete_ = 0;    ///< Scans dropped because a newer stamp arrived before all their parts
  size_t skipped_ = 0;       ///< Complete scans replaced by a newer one before being taken
  size_t out_of_order_ = 0;  ///< Parts older than the scan being assembled (ignored)
};

/**
 * @class FeatureScanAssembler
 * @brief Delivers complete scans (corners + planars + ground with the same stamp)
 */
class FeatureScanAssembler
{
public:
  void addCorners(int64_t stamp_ns, std::vector<Corner> corners);
  void addPlanars(int64_t stamp_ns, std::vector<Planar> planars);
  void addGround(int64_t stamp_ns, SemiPlane ground);
  void addLessFlat(int64_t stamp_ns, std::vector<Planar> less_flat);
  void addLessSharp(int64_t stamp_ns, std::vector<Corner> less_sharp);
  void addOutliers(int64_t stamp_ns, std::vector<Point> outliers);

  /** @brief A scan is complete only with the LeGO-LOAM sets too (less flat, less sharp, outliers) */
  void requireLegoSets(bool require)
  {
    required_ = require ? ALL_LEGO : ALL;
  }

  /** @brief Whether a complete scan is waiting to be taken */
  bool hasNew() const
  {
    return has_ready_;
  }

  /** @brief The complete scan waiting to be taken (valid only when hasNew()) */
  const FeatureScan& peek() const
  {
    return ready_;
  }

  /**
   * @brief Move out the latest complete scan
   * @return false if there is none since the last take()
   */
  bool take(FeatureScan& scan);

  const FeatureScanAssemblerStats& getStats() const
  {
    return stats_;
  }

private:
  enum Part : uint8_t
  {
    CORNERS = 1,
    PLANARS = 2,
    GROUND = 4,
    LESS_FLAT = 8,
    LESS_SHARP = 16,
    OUTLIERS = 32,
    ALL = CORNERS | PLANARS | GROUND,
    ALL_LEGO = ALL | LESS_FLAT | LESS_SHARP | OUTLIERS,
  };

  /** @brief Prepares building_ for a part with this stamp; false if the part must be ignored */
  bool accept(int64_t stamp_ns);
  /** @brief Marks the part as received and promotes building_ when complete */
  void received(Part part);

  FeatureScan building_;
  uint8_t parts_ = 0;                                                 ///< Parts of building_ received
  uint8_t required_ = ALL;                                            ///< Parts of a complete scan
  int64_t completed_stamp_ns_ = std::numeric_limits<int64_t>::min();  ///< Stamp of the last complete scan
  FeatureScan ready_;
  bool has_ready_ = false;
  FeatureScanAssemblerStats stats_;
};

}  // namespace vineslam_core
