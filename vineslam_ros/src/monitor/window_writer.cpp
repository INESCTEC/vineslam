#include <vineslam_ros/monitor/window_writer.h>

#include <zlib.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <limits>
#include <numeric>

namespace vineslam_ros::monitor
{

namespace fs = std::filesystem;

// ---------------------------------------------------------------- Samples

void Samples::add(double v)
{
  if (std::isfinite(v))
  {
    values_.push_back(v);
  }
}

void Samples::clear()
{
  values_.clear();
}

size_t Samples::size() const
{
  return values_.size();
}

bool Samples::empty() const
{
  return values_.empty();
}

double Samples::mean() const
{
  return values_.empty() ? std::numeric_limits<double>::quiet_NaN() : std::accumulate(values_.begin(), values_.end(), 0.0) / static_cast<double>(values_.size());
}

double Samples::max() const
{
  return values_.empty() ? std::numeric_limits<double>::quiet_NaN() : *std::max_element(values_.begin(), values_.end());
}

double Samples::min() const
{
  return values_.empty() ? std::numeric_limits<double>::quiet_NaN() : *std::min_element(values_.begin(), values_.end());
}

double Samples::quantile(double q) const
{
  if (values_.empty())
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::vector<double> sorted(values_);
  const size_t rank = static_cast<size_t>(std::ceil(std::clamp(q, 0.0, 1.0) * static_cast<double>(sorted.size())));
  const size_t index = rank == 0 ? 0 : rank - 1;
  std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(index), sorted.end());
  return sorted[index];
}

// ---------------------------------------------------------------- WindowWriter

WindowWriter::WindowWriter(std::string folder, double window_s, double max_folder_mb) : folder_(std::move(folder)), window_s_(std::max(1.0, window_s)), max_folder_mb_(max_folder_mb)
{
}

WindowWriter::~WindowWriter()
{
  close();
}

bool WindowWriter::needsRotation(Clock::time_point now) const
{
  return file_ == nullptr || now >= end_;
}

bool WindowWriter::open(Clock::time_point now)
{
  close();

  const auto window = std::chrono::milliseconds(static_cast<long long>(window_s_ * 1000.0));
  const auto since_epoch = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch());
  start_ = Clock::time_point(since_epoch - since_epoch % window);
  end_ = start_ + window;

  const std::time_t t = Clock::to_time_t(start_);
  std::tm utc{};
  gmtime_r(&t, &utc);
  char day[16], name[32];
  std::strftime(day, sizeof(day), "%Y-%m-%d", &utc);
  std::strftime(name, sizeof(name), "%H%M%SZ", &utc);

  const fs::path dir = fs::path(folder_) / day;
  std::error_code ec;
  fs::create_directories(dir, ec);
  if (ec)
  {
    return false;
  }
  enforceLimit();

  // Never overwrite a window written before a restart: suffix .1, .2, ...
  fs::path path = dir / (std::string(name) + ".jsonl.gz");
  for (int i = 1; fs::exists(path); ++i)
  {
    path = dir / (std::string(name) + "." + std::to_string(i) + ".jsonl.gz");
  }
  path_ = path.string();
  file_ = gzopen(path_.c_str(), "wb6");
  return file_ != nullptr;
}

bool WindowWriter::writeLine(const std::string& line)
{
  if (file_ == nullptr)
  {
    return false;
  }
  const auto f = static_cast<gzFile>(file_);
  const int n = gzwrite(f, line.data(), static_cast<unsigned>(line.size()));
  return n == static_cast<int>(line.size()) && gzputc(f, '\n') == '\n';
}

void WindowWriter::flush()
{
  if (file_ != nullptr)
  {
    gzflush(static_cast<gzFile>(file_), Z_SYNC_FLUSH);
  }
}

void WindowWriter::close()
{
  if (file_ != nullptr)
  {
    gzclose(static_cast<gzFile>(file_));
    file_ = nullptr;
  }
}

bool WindowWriter::isOpen() const
{
  return file_ != nullptr;
}

const std::string& WindowWriter::path() const
{
  return path_;
}

WindowWriter::Clock::time_point WindowWriter::windowStart() const
{
  return start_;
}

WindowWriter::Clock::time_point WindowWriter::windowEnd() const
{
  return end_;
}

std::vector<std::string> WindowWriter::enforceLimit()
{
  std::vector<std::string> deleted;
  if (max_folder_mb_ <= 0.0)
  {
    return deleted;
  }
  std::vector<std::pair<std::string, uintmax_t>> files;
  uintmax_t total = 0;
  std::error_code ec;
  for (auto it = fs::recursive_directory_iterator(folder_, ec); !ec && it != fs::recursive_directory_iterator(); it.increment(ec))
  {
    const std::string p = it->path().string();
    if (it->is_regular_file(ec) && p.size() > 9 && p.compare(p.size() - 9, 9, ".jsonl.gz") == 0)
    {
      const uintmax_t size = it->file_size(ec);
      files.emplace_back(p, size);
      total += size;
    }
  }
  // Names are <day>/<time>Z[.n].jsonl.gz: lexical order is chronological
  std::sort(files.begin(), files.end());
  const auto limit = static_cast<uintmax_t>(max_folder_mb_ * 1024.0 * 1024.0);
  for (const auto& [p, size] : files)
  {
    if (total <= limit)
    {
      break;
    }
    if (file_ != nullptr && p == path_)
    {
      continue;
    }
    if (fs::remove(p, ec))
    {
      total -= size;
      deleted.push_back(p);
      const fs::path day = fs::path(p).parent_path();
      if (fs::is_empty(day, ec))
      {
        fs::remove(day, ec);
      }
    }
  }
  return deleted;
}

}  // namespace vineslam_ros::monitor
