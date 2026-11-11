#pragma once

#include <map>
#include <string>
#include <vector>

namespace vineslam_ros::monitor
{

/// CPU time and size of one process, from /proc/<pid>/stat and /proc/<pid>/statm
struct ProcessTimes
{
  unsigned long long cpu_ticks_ = 0;  ///< utime + stime [clock ticks]
  int threads_ = 0;
  double rss_mb_ = 0.0;
};

/// One process at one sample
struct ProcessUsage
{
  int pid_ = -1;              ///< -1: not running
  double cpu_percent_ = 0.0;  ///< 100 = one full core
  double rss_mb_ = 0.0;
  int threads_ = 0;
};

/// Whole machine at one sample (NaN / -1 when not available, e.g. no thermal zone in the container)
struct SystemUsage
{
  double cpu_percent_ = 0.0;  ///< all cores, 0..100
  double load1_ = 0.0;
  double mem_used_mb_ = 0.0;
  double mem_total_mb_ = 0.0;
  double temperature_c_ = 0.0;  ///< hottest thermal zone, NaN if none
  long throttled_ = -1;         ///< Raspberry Pi firmware throttling flags, -1 if not readable
  double disk_free_mb_ = 0.0;   ///< on the file system of the output folder
};

/// A watched process that appeared, disappeared or was restarted (pid changed)
struct ProcessEvent
{
  std::string name_;
  int old_pid_ = -1;
  int new_pid_ = -1;
};

/// Parses the content of /proc/<pid>/stat (the process name may contain spaces and parentheses)
bool parseProcStat(const std::string& content, ProcessTimes& times);
/// Parses the first line of /proc/stat into busy and total jiffies
bool parseCpuLine(const std::string& line, unsigned long long& busy, unsigned long long& total);
/// Executable name of a NUL-separated /proc/<pid>/cmdline (basename of the first argument)
std::string executableName(const std::string& cmdline);

/// CPU, memory and temperature of the machine and of a set of processes, by executable name.
/// Values are averaged between two calls of sample().
class SystemProbe
{
public:
  SystemProbe(std::vector<std::string> process_names, std::string disk_path, std::string proc_root = "/proc");

  /// Looks the watched processes up again; returns the ones that changed
  std::vector<ProcessEvent> refreshProcesses();
  /// Usage since the previous call (the first call gives 0 % CPU)
  std::map<std::string, ProcessUsage> sampleProcesses(double wall_dt);
  SystemUsage sampleSystem();

private:
  std::vector<std::string> process_names_;
  std::string disk_path_;
  std::string proc_root_;
  std::map<std::string, int> pids_;
  std::map<int, unsigned long long> last_ticks_;
  unsigned long long last_busy_ = 0, last_total_ = 0;
  long clock_ticks_ = 100;
};

}  // namespace vineslam_ros::monitor
