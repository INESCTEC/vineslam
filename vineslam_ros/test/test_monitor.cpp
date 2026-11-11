#include <gtest/gtest.h>
#include <zlib.h>

#include <vineslam_ros/monitor/system_probe.h>
#include <vineslam_ros/monitor/tilt_bias.h>
#include <vineslam_ros/monitor/window_writer.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

using namespace vineslam_ros::monitor;
namespace fs = std::filesystem;

namespace
{

fs::path tempFolder(const std::string& name)
{
  const fs::path p = fs::temp_directory_path() / ("vineslam_monitor_test_" + name + "_" + std::to_string(::getpid()));
  fs::remove_all(p);
  fs::create_directories(p);
  return p;
}

std::string readGz(const std::string& path)
{
  gzFile f = gzopen(path.c_str(), "rb");
  std::string out;
  char buf[4096];
  int n = 0;
  while ((n = gzread(f, buf, sizeof(buf))) > 0)
  {
    out.append(buf, static_cast<size_t>(n));
  }
  gzclose(f);
  return out;
}

}  // namespace

TEST(MonitorParsing, ProcStatWithSpacesAndParenthesesInTheName)
{
  // utime = 1500, stime = 250, num_threads = 7
  const std::string stat = "1234 (my (odd) node) S 1 1234 1234 0 -1 4194560 100 0 0 0 1500 250 0 0 20 0 7 0 12345 1000000 500 18446744073709551615";
  ProcessTimes t;
  ASSERT_TRUE(parseProcStat(stat, t));
  EXPECT_EQ(t.cpu_ticks_, 1750u);
  EXPECT_EQ(t.threads_, 7);
  EXPECT_FALSE(parseProcStat("garbage", t));
  EXPECT_FALSE(parseProcStat("1 (x) S 1 2", t));
}

TEST(MonitorParsing, CpuLine)
{
  unsigned long long busy = 0, total = 0;
  ASSERT_TRUE(parseCpuLine("cpu  100 5 50 1000 20 3 2 0 0 0", busy, total));
  EXPECT_EQ(total, 1180u);
  EXPECT_EQ(busy, 160u);  // without idle (1000) and iowait (20)
  EXPECT_FALSE(parseCpuLine("cpu0 1 2 3 4", busy, total));
}

TEST(MonitorParsing, ExecutableName)
{
  const std::string cmdline("/opt/ws/install/vineslam_ros/lib/vineslam_ros/vineslam_localization_node\0--ros-args\0-r\0__node:=x\0", 90);
  EXPECT_EQ(executableName(cmdline), "vineslam_localization_node");
  EXPECT_EQ(executableName(std::string("bash\0-c\0", 8)), "bash");
  EXPECT_EQ(executableName(""), "");
}

TEST(MonitorSamples, Quantiles)
{
  Samples s;
  EXPECT_TRUE(std::isnan(s.quantile(0.5)));
  for (int i = 1; i <= 100; ++i)
  {
    s.add(i);
  }
  s.add(std::nan(""));  // ignored
  EXPECT_EQ(s.size(), 100u);
  EXPECT_DOUBLE_EQ(s.quantile(0.5), 50.0);
  EXPECT_DOUBLE_EQ(s.quantile(0.95), 95.0);
  EXPECT_DOUBLE_EQ(s.max(), 100.0);
  EXPECT_DOUBLE_EQ(s.min(), 1.0);
  EXPECT_DOUBLE_EQ(s.mean(), 50.5);
}

TEST(MonitorProbe, OwnProcessIsFoundAndMeasured)
{
  const std::string self = fs::read_symlink("/proc/self/exe").filename().string();
  SystemProbe probe({ self, "no_such_process_xyz" }, fs::temp_directory_path().string());
  const auto events = probe.refreshProcesses();
  ASSERT_EQ(events.size(), 1u);  // only the running one changes (-1 -> pid)
  EXPECT_EQ(events[0].name_, self);
  EXPECT_EQ(events[0].new_pid_, ::getpid());
  probe.sampleProcesses(0.0);
  probe.sampleSystem();

  // Burn some CPU
  volatile double x = 0.0;
  const auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(200))
  {
    x = x + std::sqrt(x + 1.0);
  }
  const auto usage = probe.sampleProcesses(0.2);
  EXPECT_GT(usage.at(self).cpu_percent_, 30.0);
  EXPECT_GT(usage.at(self).rss_mb_, 0.0);
  EXPECT_EQ(usage.at("no_such_process_xyz").pid_, -1);

  const SystemUsage sys = probe.sampleSystem();
  EXPECT_GT(sys.mem_total_mb_, 0.0);
  EXPECT_GT(sys.disk_free_mb_, 0.0);
  EXPECT_TRUE(probe.refreshProcesses().empty());
}

TEST(MonitorWriter, WindowsAreAlignedAndReadable)
{
  const fs::path dir = tempFolder("windows");
  WindowWriter w(dir.string(), 300.0, 100.0);
  // 2026-11-11 14:07:30 UTC -> window 14:05:00 .. 14:10:00
  const auto t = WindowWriter::Clock::from_time_t(1794406050);
  ASSERT_TRUE(w.needsRotation(t));
  ASSERT_TRUE(w.open(t));
  EXPECT_EQ(fs::path(w.path()).filename().string(), "140500Z.jsonl.gz");
  EXPECT_EQ(fs::path(w.path()).parent_path().filename().string(), "2026-11-11");
  EXPECT_FALSE(w.needsRotation(t + std::chrono::seconds(149)));
  EXPECT_TRUE(w.needsRotation(t + std::chrono::seconds(150)));
  ASSERT_TRUE(w.writeLine("{\"a\":1}"));
  ASSERT_TRUE(w.writeLine("{\"b\":2}"));
  w.flush();
  // Readable before closing (crash safety)
  EXPECT_EQ(readGz(w.path()), "{\"a\":1}\n{\"b\":2}\n");
  const std::string first = w.path();
  w.close();

  // Same window again (restart): a new file, the first is kept
  ASSERT_TRUE(w.open(t));
  EXPECT_NE(w.path(), first);
  EXPECT_TRUE(fs::exists(first));
  w.close();
  fs::remove_all(dir);
}

TEST(MonitorWriter, OldestFilesDeletedAboveTheLimit)
{
  const fs::path dir = tempFolder("limit");
  // 3 files of 400 KB in two days, limit 1 MB: the oldest goes
  fs::create_directories(dir / "2026-11-10");
  fs::create_directories(dir / "2026-11-11");
  for (const auto& name : { "2026-11-10/235500Z.jsonl.gz", "2026-11-11/000000Z.jsonl.gz", "2026-11-11/000500Z.jsonl.gz" })
  {
    std::ofstream(dir / name) << std::string(400 * 1024, 'x');
  }
  std::ofstream(dir / "notes.txt") << std::string(800 * 1024, 'x');  // not ours: never counted or deleted
  WindowWriter w(dir.string(), 300.0, 1.0);
  const auto deleted = w.enforceLimit();
  ASSERT_EQ(deleted.size(), 1u);
  EXPECT_FALSE(fs::exists(dir / "2026-11-10"));  // empty day removed
  EXPECT_TRUE(fs::exists(dir / "2026-11-11/000000Z.jsonl.gz"));
  EXPECT_TRUE(fs::exists(dir / "notes.txt"));
  fs::remove_all(dir);
}

TEST(MonitorTiltBias, PersistentCorrectionsAreABiasNoiseIsNot)
{
  TiltBiasDetector::Config c;
  c.window_s_ = 60.0;
  c.min_corrections_ = 100;
  c.warn_deg_ = 2.0;
  c.clear_deg_ = 1.0;
  TiltBiasDetector d(c);

  // Right mounting: corrections of +-0.5 deg around zero, 10 per second
  double t = 0.0;
  for (int i = 0; i < 600; ++i, t += 0.1)
  {
    d.add(t, (i % 2 ? 0.5 : -0.4), (i % 3 ? 0.3 : -0.5));
    EXPECT_EQ(d.update(t), TiltBiasDetector::Change::NONE);
  }
  EXPECT_FALSE(d.biased());
  EXPECT_LE(d.size(), 601u);  // older than the window dropped

  // The IMU moves ~8 deg in roll: every scan corrected by about -7 deg (with outliers)
  bool detected = false;
  for (int i = 0; i < 600; ++i, t += 0.1)
  {
    d.add(t, (i % 10 == 0 ? 3.0 : -7.0), 0.2);
    detected = detected || d.update(t) == TiltBiasDetector::Change::DETECTED;
  }
  EXPECT_TRUE(detected);
  EXPECT_TRUE(d.biased());
  EXPECT_NEAR(d.medianRoll(), -7.0, 1e-9);

  // Robot parked (no corrections): no decision, the state is kept
  t += 120.0;
  EXPECT_EQ(d.update(t), TiltBiasDetector::Change::NONE);
  EXPECT_EQ(d.size(), 0u);
  EXPECT_TRUE(d.biased());

  // Fixed: cleared only once below clear_deg
  bool cleared = false;
  for (int i = 0; i < 600; ++i, t += 0.1)
  {
    d.add(t, 1.5, 0.0);  // between clear and warn: still biased
    cleared = cleared || d.update(t) == TiltBiasDetector::Change::CLEARED;
  }
  EXPECT_FALSE(cleared);
  for (int i = 0; i < 600; ++i, t += 0.1)
  {
    d.add(t, 0.3, -0.2);
    cleared = cleared || d.update(t) == TiltBiasDetector::Change::CLEARED;
  }
  EXPECT_TRUE(cleared);
  EXPECT_FALSE(d.biased());
}
