#include <vineslam_ros/monitor/system_probe.h>

#include <sys/statvfs.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>

namespace vineslam_ros::monitor
{

namespace
{

std::string readFile(const std::string& path)
{
  std::ifstream f(path, std::ios::binary);
  if (!f)
  {
    return {};
  }
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

}  // namespace

bool parseProcStat(const std::string& content, ProcessTimes& times)
{
  // "pid (comm) state ppid ..." — comm may contain ") ", so cut at the last ')'
  const auto close = content.rfind(')');
  if (close == std::string::npos)
  {
    return false;
  }
  std::istringstream ss(content.substr(close + 1));
  std::vector<std::string> fields;
  std::string f;
  while (ss >> f)
  {
    fields.push_back(f);
  }
  // fields[0] is field 3 (state): utime = 14, stime = 15, num_threads = 20
  if (fields.size() < 18)
  {
    return false;
  }
  try
  {
    times.cpu_ticks_ = std::stoull(fields[11]) + std::stoull(fields[12]);
    times.threads_ = std::stoi(fields[17]);
  }
  catch (const std::exception&)
  {
    return false;
  }
  return true;
}

bool parseCpuLine(const std::string& line, unsigned long long& busy, unsigned long long& total)
{
  std::istringstream ss(line);
  std::string label;
  ss >> label;
  if (label != "cpu")
  {
    return false;
  }
  // user nice system idle iowait irq softirq steal (guest time is already in user)
  unsigned long long v[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
  int n = 0;
  while (n < 8 && ss >> v[n])
  {
    ++n;
  }
  if (n < 4)
  {
    return false;
  }
  total = 0;
  for (int i = 0; i < n; ++i)
  {
    total += v[i];
  }
  busy = total - v[3] - (n > 4 ? v[4] : 0);
  return true;
}

std::string executableName(const std::string& cmdline)
{
  const std::string first = cmdline.substr(0, cmdline.find('\0'));
  const auto slash = first.rfind('/');
  return slash == std::string::npos ? first : first.substr(slash + 1);
}

SystemProbe::SystemProbe(std::vector<std::string> process_names, std::string disk_path, std::string proc_root) : process_names_(std::move(process_names)), disk_path_(std::move(disk_path)), proc_root_(std::move(proc_root))
{
  const long ticks = sysconf(_SC_CLK_TCK);
  clock_ticks_ = ticks > 0 ? ticks : 100;
  for (const auto& name : process_names_)
  {
    pids_[name] = -1;
  }
}

std::vector<ProcessEvent> SystemProbe::refreshProcesses()
{
  std::map<std::string, int> found;
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator(proc_root_, ec))
  {
    const std::string pid_str = entry.path().filename().string();
    if (pid_str.empty() || pid_str.find_first_not_of("0123456789") != std::string::npos)
    {
      continue;
    }
    const std::string exe = executableName(readFile(entry.path().string() + "/cmdline"));
    for (const auto& name : process_names_)
    {
      // The oldest process wins if several have the same name
      if (exe == name && found.count(name) == 0)
      {
        found[name] = std::stoi(pid_str);
      }
    }
  }

  std::vector<ProcessEvent> events;
  for (auto& [name, pid] : pids_)
  {
    const int now_pid = found.count(name) ? found[name] : -1;
    if (now_pid != pid)
    {
      events.push_back({ name, pid, now_pid });
      last_ticks_.erase(pid);
      pid = now_pid;
    }
  }
  return events;
}

std::map<std::string, ProcessUsage> SystemProbe::sampleProcesses(double wall_dt)
{
  std::map<std::string, ProcessUsage> usage;
  const double page_mb = static_cast<double>(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0);
  for (const auto& [name, pid] : pids_)
  {
    ProcessUsage u;
    ProcessTimes t;
    if (pid > 0 && parseProcStat(readFile(proc_root_ + "/" + std::to_string(pid) + "/stat"), t))
    {
      u.pid_ = pid;
      u.threads_ = t.threads_;
      std::istringstream statm(readFile(proc_root_ + "/" + std::to_string(pid) + "/statm"));
      long pages_total = 0, pages_resident = 0;
      statm >> pages_total >> pages_resident;
      u.rss_mb_ = static_cast<double>(pages_resident) * page_mb;
      const auto last = last_ticks_.find(pid);
      if (last != last_ticks_.end() && wall_dt > 0.0 && t.cpu_ticks_ >= last->second)
      {
        u.cpu_percent_ = 100.0 * static_cast<double>(t.cpu_ticks_ - last->second) / static_cast<double>(clock_ticks_) / wall_dt;
      }
      last_ticks_[pid] = t.cpu_ticks_;
    }
    usage[name] = u;
  }
  return usage;
}

SystemUsage SystemProbe::sampleSystem()
{
  SystemUsage s;

  // CPU of all cores since the previous sample
  {
    std::istringstream stat(readFile(proc_root_ + "/stat"));
    std::string line;
    std::getline(stat, line);
    unsigned long long busy = 0, total = 0;
    if (parseCpuLine(line, busy, total))
    {
      if (last_total_ > 0 && total > last_total_ && busy >= last_busy_)
      {
        s.cpu_percent_ = 100.0 * static_cast<double>(busy - last_busy_) / static_cast<double>(total - last_total_);
      }
      last_busy_ = busy;
      last_total_ = total;
    }
  }

  std::istringstream(readFile(proc_root_ + "/loadavg")) >> s.load1_;

  {
    std::istringstream meminfo(readFile(proc_root_ + "/meminfo"));
    std::string key, unit;
    double kb = 0.0, total = 0.0, available = 0.0;
    while (meminfo >> key >> kb)
    {
      std::getline(meminfo, unit);
      if (key == "MemTotal:")
      {
        total = kb;
      }
      else if (key == "MemAvailable:")
      {
        available = kb;
      }
    }
    s.mem_total_mb_ = total / 1024.0;
    s.mem_used_mb_ = (total - available) / 1024.0;
  }

  // Hottest thermal zone (millidegrees)
  s.temperature_c_ = std::numeric_limits<double>::quiet_NaN();
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator("/sys/class/thermal", ec))
  {
    if (entry.path().filename().string().rfind("thermal_zone", 0) != 0)
    {
      continue;
    }
    std::istringstream t(readFile(entry.path().string() + "/temp"));
    double milli = 0.0;
    if (t >> milli)
    {
      const double c = milli / 1000.0;
      s.temperature_c_ = std::isnan(s.temperature_c_) ? c : std::max(s.temperature_c_, c);
    }
  }

  // Raspberry Pi: under-voltage / frequency capping / throttling flags ("throttled=0x0" or a bare hex number)
  {
    std::string throttled = readFile("/sys/devices/platform/soc/soc:firmware/get_throttled");
    const auto eq = throttled.find('=');
    if (eq != std::string::npos)
    {
      throttled = throttled.substr(eq + 1);
    }
    try
    {
      if (!throttled.empty())
      {
        s.throttled_ = std::stol(throttled, nullptr, 16);
      }
    }
    catch (const std::exception&)
    {
      s.throttled_ = -1;
    }
  }

  struct statvfs fs;
  if (statvfs(disk_path_.c_str(), &fs) == 0)
  {
    s.disk_free_mb_ = static_cast<double>(fs.f_bavail) * static_cast<double>(fs.f_frsize) / (1024.0 * 1024.0);
  }
  return s;
}

}  // namespace vineslam_ros::monitor
