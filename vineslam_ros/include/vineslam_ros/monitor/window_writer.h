#pragma once

#include <chrono>
#include <string>
#include <vector>

namespace vineslam_ros::monitor
{

/// Median / quantile / max of the values added since the last clear()
class Samples
{
public:
  void add(double v);
  void clear();
  size_t size() const;
  bool empty() const;
  double mean() const;
  double max() const;
  double min() const;
  /// Nearest-rank quantile, q in [0, 1]; NaN when empty
  double quantile(double q) const;

private:
  std::vector<double> values_;
};

/// Gzip-compressed JSON-lines files, one per time window, in <folder>/<YYYY-MM-DD>/<HHMMSS>Z.jsonl.gz
/// (UTC, window start aligned to multiples of the window length). The oldest files are deleted when the
/// folder exceeds its size limit.
class WindowWriter
{
public:
  using Clock = std::chrono::system_clock;

  WindowWriter(std::string folder, double window_s, double max_folder_mb);
  ~WindowWriter();
  WindowWriter(const WindowWriter&) = delete;
  WindowWriter& operator=(const WindowWriter&) = delete;

  /// True when no file is open or `now` is past the current window
  bool needsRotation(Clock::time_point now) const;
  /// Closes the current file (if any), applies the size limit and opens the file of the window of `now`
  bool open(Clock::time_point now);
  bool writeLine(const std::string& line);
  /// Makes everything written so far readable from the file (also after a crash)
  void flush();
  void close();

  bool isOpen() const;
  const std::string& path() const;
  Clock::time_point windowStart() const;
  Clock::time_point windowEnd() const;
  /// Deletes the oldest files (never the open one) until the folder holds at most the limit; returns the deleted paths
  std::vector<std::string> enforceLimit();

private:
  std::string folder_;
  double window_s_;
  double max_folder_mb_;
  void* file_ = nullptr;  // gzFile
  std::string path_;
  Clock::time_point start_, end_;
};

}  // namespace vineslam_ros::monitor
