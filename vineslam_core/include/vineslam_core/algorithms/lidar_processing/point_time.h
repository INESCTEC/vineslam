/**
 * @file point_time.h
 * @brief Per-point acquisition time of LiDAR scans, for any driver (used by deskewing)
 *
 * LiDAR drivers encode the time of each point differently, e.g.:
 *   Velodyne (velodyne_driver) : "time"        float32 [s]  relative to the stamp (scan end: -0.1..0)
 *   Ouster (ouster_ros)        : "t"           uint32  [ns] relative to the stamp (scan start: 0..0.1)
 *   Robosense (rslidar_sdk)    : "timestamp"   float64 [s]  absolute
 *   Hesai                      : "timestamp"   float64 [s]  absolute
 *   Livox                      : "offset_time" uint32  [ns] relative / "timestamp" absolute
 * The functions below read the field from the raw point buffer (no ROS dependency), resolve
 * unit and reference, and return times in seconds relative to the scan stamp. For spinning
 * LiDARs without a time field, times can be estimated from the azimuth of each point.
 */

#pragma once

#include <vineslam_core/data_structures/geometry/point.h>

#include <cstdint>
#include <string>
#include <vector>

namespace vineslam_core
{

/** @brief sensor_msgs/PointField datatype codes */
namespace point_field_type
{
constexpr uint8_t INT8 = 1;
constexpr uint8_t UINT8 = 2;
constexpr uint8_t INT16 = 3;
constexpr uint8_t UINT16 = 4;
constexpr uint8_t INT32 = 5;
constexpr uint8_t UINT32 = 6;
constexpr uint8_t FLOAT32 = 7;
constexpr uint8_t FLOAT64 = 8;
}  // namespace point_field_type

/** @brief Description of one field of a point cloud buffer */
struct PointFieldInfo
{
  std::string name;
  uint32_t offset = 0;
  uint8_t datatype = 0;
};

enum class PointTimeUnit
{
  AUTO,  ///< seconds for floating-point fields, nanoseconds for integer fields
  SECONDS,
  MILLISECONDS,
  MICROSECONDS,
  NANOSECONDS
};

enum class PointTimeReference
{
  AUTO,               ///< absolute if the values are epoch-like (> 1e6 s), relative otherwise
  RELATIVE_TO_STAMP,  ///< offset from the message stamp (may be negative)
  ABSOLUTE            ///< same clock as the message stamp
};

/** @brief Field names tried, in order, when the time field is "auto" */
const std::vector<std::string>& knownPointTimeFields();

/**
 * @brief Select the time field
 * @param fields Fields of the point cloud
 * @param requested Field name, or "auto" to try knownPointTimeFields()
 * @param selected Selected field
 * @return false if no matching field with a numeric datatype exists
 */
bool selectPointTimeField(const std::vector<PointFieldInfo>& fields, const std::string& requested, PointFieldInfo& selected);

/**
 * @brief Read a numeric field of every point of a raw point buffer
 * @return false on unknown datatype or buffer too small
 */
bool readScalarField(const uint8_t* data, size_t data_size, size_t n_points, size_t point_step, const PointFieldInfo& field, bool big_endian, std::vector<double>& values);

/** @brief Seconds per unit; AUTO resolves with the field datatype */
double pointTimeUnitScale(PointTimeUnit unit, uint8_t datatype);

/**
 * @brief Convert raw time values to seconds relative to the stamp (in place)
 * @param values Raw values; on return seconds relative to stamp
 * @param unit Unit of the raw values (AUTO: from datatype)
 * @param reference Reference of the raw values (AUTO: detected from the magnitude)
 * @param datatype Field datatype (for unit AUTO)
 * @param stamp Message stamp [s]
 * @return The reference actually used
 */
PointTimeReference toSecondsRelativeToStamp(std::vector<double>& values, PointTimeUnit unit, PointTimeReference reference, uint8_t datatype, double stamp);

/**
 * @brief Estimate per-point times of a spinning LiDAR from the azimuth (fallback without a time field)
 *
 * Assumes the points are in firing order, either as a whole (unorganized clouds, or organized
 * clouds with one firing per row, e.g. velodyne_pointcloud: width = rings) or within each row
 * (organized clouds with one revolution per row); the layout is detected from the azimuth
 * spread of the first row. The first finite point is at the start of the revolution and the
 * rotation speed is constant. A revolution may cover slightly more or less than 360 deg: each
 * point takes the revolution (-1, 0, +1) closest to its position in the firing sequence, so
 * points overlapping the cut angle keep their time.
 * Must be called on the cloud as received, before dropping invalid (NaN) points: in dense
 * clouds the slots of leading invalid points give the start of the revolution. Invalid points
 * get time 0.
 *
 * @param points Points in the sensor frame, as received (row-major)
 * @param row_length Points per row (cloud width if organized, points.size() otherwise)
 * @param scan_period Revolution period [s]
 * @param clockwise Rotation seen from above (z up); Velodyne spins clockwise
 * @param stamp_at_scan_end Whether the message stamp is the end (true) or the start of the scan
 * @param times Output, seconds relative to the stamp
 */
void estimatePointTimesFromAzimuth(const std::vector<Point>& points, size_t row_length, double scan_period, bool clockwise, bool stamp_at_scan_end, std::vector<double>& times);

}  // namespace vineslam_core
