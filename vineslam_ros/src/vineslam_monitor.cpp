#include <vineslam_ros/vineslam_monitor.h>

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <regex>

namespace vineslam_ros
{

namespace
{

constexpr int kFormatVersion = 1;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Cumulative counters of vineslam/localization/stats reported per sample as increments
const std::vector<std::string> kLocalizationCounters = {
  "/scan_to_map/applied", "/scan_to_map/rejected", "/scan_to_map/limited", "/scan_to_map/multimodal", "/scan_to_map/no_map", "/lidar_sync/skipped", "/lidar_sync/incomplete", "/lidar_sync/out_of_order", "/lidar_sync/unaligned",
};

double number(const nlohmann::json& j, const std::string& pointer)
{
  const nlohmann::json::json_pointer p(pointer);
  return j.contains(p) && j.at(p).is_number() ? j.at(p).get<double>() : kNaN;
}

/// NaN (not available) as JSON null
nlohmann::json value(double v, double scale = 1.0)
{
  if (!std::isfinite(v))
  {
    return nullptr;
  }
  // 4 significant decimals are plenty and keep the lines short
  return std::round(v * scale * 1e4) / 1e4;
}

nlohmann::json summary(const monitor::Samples& s)
{
  if (s.empty())
  {
    return nullptr;
  }
  return { { "p50", value(s.quantile(0.5)) }, { "p95", value(s.quantile(0.95)) }, { "max", value(s.max()) } };
}

std::string levelName(int level)
{
  switch (level)
  {
    case diagnostic_msgs::msg::DiagnosticStatus::OK:
      return "OK";
    case diagnostic_msgs::msg::DiagnosticStatus::WARN:
      return "WARN";
    case diagnostic_msgs::msg::DiagnosticStatus::ERROR:
      return "ERROR";
    case diagnostic_msgs::msg::DiagnosticStatus::STALE:
      return "STALE";
    default:
      return "NONE";
  }
}

/// "residual 0.153 m (> 0.150 m)" -> "residual # m (> # m)"
std::string maskNumbers(const std::string& text)
{
  static const std::regex number("[-+]?[0-9]+(\\.[0-9]+)?([eE][-+]?[0-9]+)?");
  return std::regex_replace(text, number, "#");
}

std::string expandHome(const std::string& path)
{
  if (path.rfind("~/", 0) == 0)
  {
    const char* home = std::getenv("HOME");
    return std::string(home != nullptr ? home : ".") + path.substr(1);
  }
  return path;
}

}  // namespace

VineSLAMMonitor::VineSLAMMonitor(const rclcpp::NodeOptions& options) : rclcpp::Node("vineslam_monitor", options)
{
  loadParameters();
  probe_ = std::make_unique<monitor::SystemProbe>(config_.process_names_, config_.output_dir_);
  writer_ = std::make_unique<monitor::WindowWriter>(config_.output_dir_, config_.window_s_, config_.max_disk_mb_);
  tilt_ = std::make_unique<monitor::TiltBiasDetector>(config_.tilt_);
  subscribe();

  // First reading (CPU usage needs two)
  probe_->refreshProcesses();
  probe_->sampleProcesses(0.0);
  probe_->sampleSystem();
  last_sample_wall_ = last_flush_wall_ = last_raw_wall_ = last_refresh_wall_ = wallSeconds();

  rotate(monitor::WindowWriter::Clock::now());
  sample_timer_ = this->create_wall_timer(std::chrono::duration<double>(config_.sample_period_s_), std::bind(&VineSLAMMonitor::onSample, this));

  RCLCPP_INFO(this->get_logger(), "VineSLAM monitor writing to %s (%.0f s files, %.0f MB limit), watching %zu processes and %zu sensor topics", config_.output_dir_.c_str(), config_.window_s_, config_.max_disk_mb_, config_.process_names_.size(),
              config_.rate_topics_.size());
}

VineSLAMMonitor::~VineSLAMMonitor()
{
  if (writer_ && writer_->isOpen())
  {
    writeEvent({ { "kind", "monitor_stopped" } });
    writeSummary();
    writer_->close();
  }
}

double VineSLAMMonitor::wallSeconds() const
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void VineSLAMMonitor::loadParameters()
{
  config_.output_dir_ = expandHome(this->declare_parameter<std::string>("output_dir", "~/.ros/vineslam_monitor"));
  config_.window_s_ = this->declare_parameter<double>("window_s", 300.0);
  config_.sample_period_s_ = this->declare_parameter<double>("sample_period_s", 1.0);
  config_.flush_period_s_ = this->declare_parameter<double>("flush_period_s", 10.0);
  config_.raw_stats_period_s_ = this->declare_parameter<double>("raw_stats_period_s", 10.0);
  config_.process_refresh_s_ = this->declare_parameter<double>("process_refresh_s", 5.0);
  config_.max_disk_mb_ = this->declare_parameter<double>("max_disk_mb", 500.0);
  config_.sensor_timeout_s_ = this->declare_parameter<double>("sensor_timeout_s", 2.0);
  config_.max_events_per_window_ = static_cast<int>(this->declare_parameter<int64_t>("max_events_per_window", 500));
  config_.process_names_ = this->declare_parameter<std::vector<std::string>>("process_names", { "vineslam_feature_extractor_node", "vineslam_localization_node", "vineslam_lidar_odometry_node", "vineslam_monitor_node" });
  config_.rate_topics_ = this->declare_parameter<std::vector<std::string>>("rate_topics", { "imu/data", "odom" });
  config_.log_name_filter_ = this->declare_parameter<std::string>("log_name_filter", "vineslam");
  config_.tilt_.window_s_ = this->declare_parameter<double>("tilt_bias.window_s", 60.0);
  config_.tilt_.min_corrections_ = static_cast<size_t>(std::max<int64_t>(1, this->declare_parameter<int64_t>("tilt_bias.min_corrections", 100)));
  config_.tilt_.warn_deg_ = this->declare_parameter<double>("tilt_bias.warn_deg", 2.0);
  config_.tilt_.clear_deg_ = this->declare_parameter<double>("tilt_bias.clear_deg", 1.0);

  if (config_.sample_period_s_ <= 0.0 || config_.window_s_ < config_.sample_period_s_)
  {
    RCLCPP_WARN(this->get_logger(), "Invalid sample_period_s %.2f / window_s %.0f: using 1 s / 300 s", config_.sample_period_s_, config_.window_s_);
    config_.sample_period_s_ = 1.0;
    config_.window_s_ = 300.0;
  }
}

void VineSLAMMonitor::subscribe()
{
  const rclcpp::QoS qos(10);
  loc_stats_sub_ = this->create_subscription<std_msgs::msg::String>("vineslam/localization/stats", qos, std::bind(&VineSLAMMonitor::onLocalizationStats, this, std::placeholders::_1));
  feat_stats_sub_ = this->create_subscription<std_msgs::msg::String>("vineslam/features/stats", qos, std::bind(&VineSLAMMonitor::onFeatureStats, this, std::placeholders::_1));
  status_sub_ = this->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>("vineslam/localization/status", qos, std::bind(&VineSLAMMonitor::onStatus, this, std::placeholders::_1));
  state_sub_ = this->create_subscription<std_msgs::msg::String>("vineslam/localization/current_state", qos, std::bind(&VineSLAMMonitor::onState, this, std::placeholders::_1));
  pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("vineslam/localization/pose", qos, std::bind(&VineSLAMMonitor::onPose, this, std::placeholders::_1));
  // /rosout is transient local in Humble, but old messages are not wanted: volatile, 100 deep for bursts
  log_sub_ = this->create_subscription<rcl_interfaces::msg::Log>("/rosout", rclcpp::QoS(100), std::bind(&VineSLAMMonitor::onLog, this, std::placeholders::_1));

  for (const auto& name : config_.rate_topics_)
  {
    RateTopic t;
    t.name_ = name;
    t.resolved_ = this->get_node_topics_interface()->resolve_topic_name(name);
    t.last_receipt_ = std::chrono::steady_clock::now();
    rate_topics_.push_back(std::move(t));
  }
  connectRateTopics();
}

void VineSLAMMonitor::connectRateTopics()
{
  // The message type is needed for a generic subscription: taken from the graph once a publisher exists
  bool pending = false;
  for (const auto& t : rate_topics_)
  {
    pending = pending || !t.sub_;
  }
  if (!pending)
  {
    return;
  }
  const auto topics = this->get_topic_names_and_types();
  for (size_t i = 0; i < rate_topics_.size(); ++i)
  {
    RateTopic& t = rate_topics_[i];
    const auto it = topics.find(t.resolved_);
    if (t.sub_ || it == topics.end() || it->second.empty())
    {
      continue;
    }
    // Serialized messages only (never deserialized): counting a point cloud costs nothing
    t.sub_ = this->create_generic_subscription(t.resolved_, it->second.front(), rclcpp::SensorDataQoS(), [this, i](std::shared_ptr<rclcpp::SerializedMessage> msg) {
      RateTopic& rt = rate_topics_[i];
      ++rt.count_;
      rt.bytes_ += msg->size();
      rt.last_receipt_ = std::chrono::steady_clock::now();
    });
    RCLCPP_INFO(this->get_logger(), "Counting %s (%s)", t.resolved_.c_str(), it->second.front().c_str());
  }
}

// ---------------------------------------------------------------- callbacks

void VineSLAMMonitor::onLocalizationStats(const std_msgs::msg::String::SharedPtr msg)
{
  Json j = Json::parse(msg->data, nullptr, false);
  if (j.is_discarded() || !j.is_object())
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "vineslam/localization/stats is not a JSON object: ignored");
    return;
  }
  // The monitor must never stop because of an unexpected stats layout
  try
  {
    ++loc_updates_;
    proc_ms_.add(number(j, "/last_processing_time_ms"));
    s2m_ms_.add(number(j, "/scan_to_map/time_ms"));
    // Each scan-to-map optimisation once (the stats are published at every odometry update)
    const double count = number(j, "/scan_to_map/count");
    const Json::json_pointer optimised("/scan_to_map/optimised");
    if (std::isfinite(count) && count != last_s2m_count_ && j.contains(optimised) && j.at(optimised).is_boolean() && j.at(optimised).get<bool>())
    {
      const double droll = number(j, "/scan_to_map/droll") * 180.0 / M_PI;
      const double dpitch = number(j, "/scan_to_map/dpitch") * 180.0 / M_PI;
      droll_deg_.add(droll);
      dpitch_deg_.add(dpitch);
      tilt_->add(wallSeconds(), droll, dpitch);
    }
    last_s2m_count_ = count;
    const Json deltas = counterDeltas(j);
    for (const auto& [key, v] : deltas.items())
    {
      counters_sum_[key] = counters_sum_.value(key, 0.0) + v.get<double>();
    }
    last_loc_stats_ = std::move(j);
  }
  catch (const Json::exception& e)
  {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "vineslam/localization/stats not summarised: %s", e.what());
  }
}

VineSLAMMonitor::Json VineSLAMMonitor::counterDeltas(const Json& stats)
{
  Json deltas = Json::object();
  for (const auto& pointer : kLocalizationCounters)
  {
    const double now = number(stats, pointer);
    if (std::isnan(now))
    {
      continue;
    }
    const std::string key = pointer.substr(1);
    const double before = counters_prev_.value(key, kNaN);
    // A counter going back means the localization restarted: count from zero
    deltas[key] = std::isnan(before) ? 0.0 : (now >= before ? now - before : now);
    counters_prev_[key] = now;
  }
  return deltas;
}

void VineSLAMMonitor::onFeatureStats(const std_msgs::msg::String::SharedPtr msg)
{
  Json j = Json::parse(msg->data, nullptr, false);
  if (j.is_discarded() || !j.is_object())
  {
    return;
  }
  ++feat_scans_;
  corners_.add(number(j, "/corners"));
  planars_.add(number(j, "/planars"));
  last_feat_stats_ = std::move(j);
}

void VineSLAMMonitor::onStatus(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg)
{
  const int level = static_cast<int>(msg->level);
  worst_level_ = std::max(worst_level_, level);
  const double now = wallSeconds();

  // Time of the previous message goes to its reason (messages differing only in their numbers are one reason;
  // the reason can change, or alternate quickly, while the level stays the same)
  if (status_level_ >= 0)
  {
    const double dt = now - last_status_wall_;
    const std::string reason = maskNumbers(status_message_);
    for (auto* reasons : { &episode_reasons_, &window_reasons_ })
    {
      ReasonTime& r = (*reasons)[levelName(status_level_) + ": " + reason];
      if (r.example_.empty())
      {
        r.example_ = status_message_;
      }
      r.seconds_ += dt;
    }
  }
  last_status_wall_ = now;

  if (level != status_level_)
  {
    Json values = Json::object();
    for (const auto& kv : msg->values)
    {
      try
      {
        values[kv.key] = value(std::stod(kv.value));
      }
      catch (const std::exception&)
      {
        values[kv.key] = kv.value;
      }
    }
    Json event = { { "kind", "status" }, { "from", levelName(status_level_) }, { "to", levelName(level) }, { "message", msg->message }, { "values", values } };
    if (status_level_ >= 0)
    {
      // How long the previous level lasted and why (time per reason, longest first)
      event["previous_s"] = value(now - status_since_);
      event["previous_reasons"] = reasonList(episode_reasons_);
    }
    writeEvent(event);
    episode_reasons_.clear();
    status_since_ = now;
  }
  status_level_ = level;
  status_message_ = msg->message;
}

VineSLAMMonitor::Json VineSLAMMonitor::reasonList(const std::map<std::string, ReasonTime>& reasons)
{
  // Keys are "<LEVEL>: <reason with numbers masked>"
  std::vector<std::pair<double, Json>> sorted;
  for (const auto& [key, r] : reasons)
  {
    sorted.emplace_back(r.seconds_, Json{ { "level", key.substr(0, key.find(':')) }, { "reason", r.example_ }, { "s", value(r.seconds_) } });
  }
  std::sort(sorted.begin(), sorted.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  Json list = Json::array();
  for (auto& item : sorted)
  {
    list.push_back(std::move(item.second));
  }
  return list;
}

void VineSLAMMonitor::onState(const std_msgs::msg::String::SharedPtr msg)
{
  if (msg->data != state_)
  {
    writeEvent({ { "kind", "state" }, { "from", state_ }, { "to", msg->data } });
    state_ = msg->data;
  }
}

void VineSLAMMonitor::onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  const auto& p = msg->pose.pose;
  if (have_pose_)
  {
    const double step = std::hypot(p.position.x - pose_x_, p.position.y - pose_y_);
    // Jumps (re-initialisation) are events, not travelled distance
    if (step < 5.0)
    {
      distance_ += step;
      window_distance_ += step;
    }
    else
    {
      writeEvent({ { "kind", "pose_jump" }, { "distance", value(step) } });
    }
  }
  pose_x_ = p.position.x;
  pose_y_ = p.position.y;
  pose_z_ = p.position.z;
  const auto& q = p.orientation;
  pose_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  have_pose_ = true;
  pose_age_ms_.add((this->now() - rclcpp::Time(msg->header.stamp, this->get_clock()->get_clock_type())).seconds() * 1000.0);
}

void VineSLAMMonitor::onLog(const rcl_interfaces::msg::Log::SharedPtr msg)
{
  if (msg->level < rcl_interfaces::msg::Log::WARN || msg->name == this->get_logger().get_name())
  {
    return;
  }
  if (!config_.log_name_filter_.empty() && msg->name.find(config_.log_name_filter_) == std::string::npos)
  {
    return;
  }
  // Each distinct message once per window, repetitions counted in the summary
  const std::string level = msg->level >= rcl_interfaces::msg::Log::ERROR ? "ERROR" : "WARN";
  // Messages that differ only in their numbers are the same message
  const std::string key = msg->name + "\n" + maskNumbers(msg->msg);
  auto it = window_logs_.find(key);
  if (it != window_logs_.end())
  {
    it->second["count"] = it->second["count"].get<int>() + 1;
    return;
  }
  window_logs_[key] = { { "name", msg->name }, { "level", level }, { "msg", msg->msg }, { "count", 1 } };
  writeEvent({ { "kind", "log" }, { "name", msg->name }, { "level", level }, { "msg", msg->msg } });
}

// ---------------------------------------------------------------- output

void VineSLAMMonitor::writeEvent(Json event)
{
  if (!writer_ || !writer_->isOpen())
  {
    return;
  }
  if (window_events_ >= config_.max_events_per_window_)
  {
    ++window_events_dropped_;
    return;
  }
  ++window_events_;
  Json line = { { "type", "event" }, { "t", value(wallSeconds()) }, { "ros_t", value(this->now().seconds()) } };
  line.update(event);
  writer_->writeLine(line.dump(-1, ' ', false, Json::error_handler_t::replace));
}

void VineSLAMMonitor::onSample()
{
  const double now = wallSeconds();
  const double dt = now - last_sample_wall_;
  last_sample_wall_ = now;

  if (now - last_refresh_wall_ >= config_.process_refresh_s_)
  {
    last_refresh_wall_ = now;
    for (const auto& e : probe_->refreshProcesses())
    {
      const std::string kind = e.new_pid_ < 0 ? "process_stopped" : (e.old_pid_ < 0 ? "process_started" : "process_restarted");
      writeEvent({ { "kind", kind }, { "name", e.name_ }, { "old_pid", e.old_pid_ }, { "pid", e.new_pid_ } });
      if (e.new_pid_ < 0)
      {
        RCLCPP_WARN(this->get_logger(), "%s is no longer running (pid %d)", e.name_.c_str(), e.old_pid_);
      }
    }
    connectRateTopics();
  }

  writeSample(dt);

  const auto wall_now = monitor::WindowWriter::Clock::now();
  if (writer_->needsRotation(wall_now))
  {
    rotate(wall_now);
  }
  else if (now - last_flush_wall_ >= config_.flush_period_s_)
  {
    writer_->flush();
    last_flush_wall_ = now;
  }
}

void VineSLAMMonitor::writeSample(double dt)
{
  Json line = { { "type", "sample" }, { "t", value(wallSeconds()) }, { "ros_t", value(this->now().seconds()) }, { "dt", value(dt) } };

  // Machine
  const monitor::SystemUsage sys = probe_->sampleSystem();
  line["sys"] = { { "cpu", value(sys.cpu_percent_) },      { "load1", value(sys.load1_) },  { "mem_used_mb", value(sys.mem_used_mb_) },  { "mem_total_mb", value(sys.mem_total_mb_) },
                  { "temp_c", value(sys.temperature_c_) }, { "throttled", sys.throttled_ }, { "disk_free_mb", value(sys.disk_free_mb_) } };
  window_sys_cpu_.add(sys.cpu_percent_);
  window_load_.add(sys.load1_);
  window_mem_.add(sys.mem_used_mb_);
  window_temp_.add(sys.temperature_c_);
  if (sys.throttled_ > 0)
  {
    window_throttled_ |= sys.throttled_;
  }

  // VineSLAM processes
  Json procs = Json::object();
  for (const auto& [name, u] : probe_->sampleProcesses(dt))
  {
    if (u.pid_ < 0)
    {
      procs[name] = nullptr;
      continue;
    }
    procs[name] = { { "pid", u.pid_ }, { "cpu", value(u.cpu_percent_) }, { "rss_mb", value(u.rss_mb_) }, { "threads", u.threads_ } };
    window_cpu_[name].add(u.cpu_percent_);
    window_rss_[name].add(u.rss_mb_);
  }
  line["proc"] = procs;

  // Sensor rates; a sensor that stops (or comes back) is an event
  Json rates = Json::object();
  for (auto& t : rate_topics_)
  {
    const double hz = dt > 0.0 ? static_cast<double>(t.count_) / dt : 0.0;
    rates[t.resolved_] = t.sub_ ? Json{ { "hz", value(hz) }, { "kb_s", value(dt > 0.0 ? static_cast<double>(t.bytes_) / 1024.0 / dt : 0.0) } } : Json(nullptr);
    if (t.sub_)
    {
      t.hz_.add(hz);
      t.window_count_ += t.count_;
      // Wall time: in a replay the simulated clock stops with the bag
      const bool alive = std::chrono::duration<double>(std::chrono::steady_clock::now() - t.last_receipt_).count() < config_.sensor_timeout_s_;
      if (alive != t.alive_)
      {
        writeEvent({ { "kind", alive ? "sensor_resumed" : "sensor_stopped" }, { "topic", t.resolved_ } });
        if (!alive)
        {
          RCLCPP_WARN(this->get_logger(), "No message on %s for %.1f s", t.resolved_.c_str(), config_.sensor_timeout_s_);
        }
        t.alive_ = alive;
      }
    }
    t.count_ = 0;
    t.bytes_ = 0;
  }
  line["rates"] = rates;

  // Localization
  const Json& s = last_loc_stats_;
  Json loc = { { "updates", loc_updates_ }, { "proc_ms", summary(proc_ms_) }, { "scan_to_map_ms", summary(s2m_ms_) }, { "pose_age_ms", summary(pose_age_ms_) }, { "level", levelName(worst_level_ >= 0 ? worst_level_ : status_level_) },
               { "state", state_ },         { "counts", counters_sum_ } };
  if (s.is_object())
  {
    loc["residual"] = value(number(s, "/status/residual"));
    loc["overlap"] = value(number(s, "/status/overlap"));
    loc["sigma_xy"] = value(number(s, "/status/sigma_xy"));
    loc["sigma_yaw_deg"] = value(number(s, "/status/sigma_yaw"), 180.0 / M_PI);
    loc["surface_fraction"] = value(number(s, "/scan_to_map/surface_fraction"));
    loc["since_applied_s"] = value(number(s, "/since_applied/time"));
    loc["since_applied_m"] = value(number(s, "/since_applied/distance"));
    loc["ess"] = value(number(s, "/ess"));
    loc["rss_mb"] = value(number(s, "/rss_mb"));
    loc["local_map_build_ms"] = value(number(s, "/prior_local_map/build_ms"));
  }
  if (have_pose_)
  {
    loc["pose"] = { value(pose_x_), value(pose_y_), value(pose_z_), value(pose_yaw_, 180.0 / M_PI) };
  }
  loc["distance_m"] = value(distance_);

  // IMU tilt bias (M2a): median scan-to-map roll / pitch correction of the sample and over tilt_bias.window_s
  const auto change = tilt_->update(wallSeconds());
  loc["tilt"] = { { "droll_deg", value(droll_deg_.quantile(0.5)) },
                  { "dpitch_deg", value(dpitch_deg_.quantile(0.5)) },
                  { "median_roll_deg", value(tilt_->medianRoll()) },
                  { "median_pitch_deg", value(tilt_->medianPitch()) },
                  { "corrections", tilt_->size() },
                  { "biased", tilt_->biased() } };
  if (change != monitor::TiltBiasDetector::Change::NONE)
  {
    const bool detected = change == monitor::TiltBiasDetector::Change::DETECTED;
    writeEvent({ { "kind", detected ? "imu_tilt_bias" : "imu_tilt_bias_cleared" }, { "median_roll_deg", value(tilt_->medianRoll()) }, { "median_pitch_deg", value(tilt_->medianPitch()) }, { "corrections", tilt_->size() } });
    if (detected)
    {
      RCLCPP_WARN(this->get_logger(),
                  "IMU tilt bias: the scan-to-map corrects roll %.1f deg / pitch %.1f deg (median of %zu corrections over %.0f s): the IMU disagrees with the map, check the IMU "
                  "mounting (base_link -> IMU transform)",
                  tilt_->medianRoll(), tilt_->medianPitch(), tilt_->size(), config_.tilt_.window_s_);
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "IMU tilt bias cleared: median corrections roll %.1f deg / pitch %.1f deg", tilt_->medianRoll(), tilt_->medianPitch());
    }
  }
  line["loc"] = loc;
  // LiDAR rate: one vineslam/features/stats per scan processed (the clouds themselves are not subscribed)
  const double lidar_hz = dt > 0.0 ? static_cast<double>(feat_scans_) / dt : kNaN;
  line["feat"] = { { "scans", feat_scans_ }, { "hz", value(lidar_hz) }, { "corners", value(corners_.quantile(0.5)) }, { "planars", value(planars_.quantile(0.5)) } };

  writer_->writeLine(line.dump(-1, ' ', false, Json::error_handler_t::replace));

  // Whole stats every raw_stats_period_s: fields not summarised above, for later analysis
  const double wall = wallSeconds();
  if (wall - last_raw_wall_ >= config_.raw_stats_period_s_ && (last_loc_stats_.is_object() || last_feat_stats_.is_object()))
  {
    last_raw_wall_ = wall;
    Json raw = { { "type", "raw" }, { "t", value(wall) }, { "localization", last_loc_stats_ }, { "features", last_feat_stats_ } };
    writer_->writeLine(raw.dump(-1, ' ', false, Json::error_handler_t::replace));
  }

  // Window accumulators
  ++window_samples_;
  window_level_s_[worst_level_ >= 0 ? worst_level_ : status_level_] += dt;
  window_loc_updates_ += loc_updates_;
  window_feat_scans_ += feat_scans_;
  if (last_feat_stats_.is_object())  // once the extractor has published (not before it starts)
  {
    window_lidar_hz_.add(lidar_hz);
  }
  for (const auto& [key, v] : counters_sum_.items())
  {
    window_counts_[key] = window_counts_.value(key, 0.0) + v.get<double>();
  }
  // Worst case of every sample (NaN when no update in the sample: ignored)
  window_droll_deg_.add(droll_deg_.quantile(0.5));
  window_dpitch_deg_.add(dpitch_deg_.quantile(0.5));
  window_proc_ms_.add(proc_ms_.max());
  window_s2m_ms_.add(s2m_ms_.max());
  window_pose_age_ms_.add(pose_age_ms_.max());

  loc_updates_ = feat_scans_ = 0;
  proc_ms_.clear();
  s2m_ms_.clear();
  pose_age_ms_.clear();
  corners_.clear();
  planars_.clear();
  droll_deg_.clear();
  dpitch_deg_.clear();
  worst_level_ = -1;
  counters_sum_ = Json::object();
}

void VineSLAMMonitor::rotate(monitor::WindowWriter::Clock::time_point now)
{
  if (writer_->isOpen())
  {
    writeSummary();
  }
  clearWindow();
  if (!writer_->open(now))
  {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 60000, "Cannot open a monitor file in %s: nothing is recorded", config_.output_dir_.c_str());
    return;
  }
  last_flush_wall_ = wallSeconds();
  writeHeader();
  RCLCPP_DEBUG(this->get_logger(), "Monitor file %s", writer_->path().c_str());
}

void VineSLAMMonitor::writeHeader()
{
  char host[256] = { 0 };
  gethostname(host, sizeof(host) - 1);
  Json line = { { "type", "header" },
                { "format", kFormatVersion },
                { "t", value(wallSeconds()) },
                { "host", host },
                { "node", this->get_fully_qualified_name() },
                { "window_s", config_.window_s_ },
                { "sample_period_s", config_.sample_period_s_ },
                { "processes", config_.process_names_ },
                { "status", levelName(status_level_) },
                { "state", state_ },
                { "distance_m", value(distance_) } };
  writer_->writeLine(line.dump());
}

void VineSLAMMonitor::writeSummary()
{
  Json levels = Json::object();
  for (const auto& [level, seconds] : window_level_s_)
  {
    levels[levelName(level)] = value(seconds);
  }
  Json procs = Json::object();
  for (const auto& [name, cpu] : window_cpu_)
  {
    procs[name] = { { "cpu_mean", value(cpu.mean()) }, { "cpu_max", value(cpu.max()) }, { "rss_max_mb", value(window_rss_[name].max()) } };
  }
  Json rates = Json::object();
  for (const auto& t : rate_topics_)
  {
    rates[t.resolved_] = { { "messages", t.window_count_ }, { "hz_mean", value(t.hz_.mean()) }, { "hz_min", value(t.hz_.min()) } };
  }
  Json logs = Json::array();
  for (const auto& kv : window_logs_)
  {
    logs.push_back(kv.second);
  }
  Json line = { { "type", "summary" },
                { "t", value(wallSeconds()) },
                { "samples", window_samples_ },
                { "status_s", levels },
                { "status_reasons", reasonList(window_reasons_) },
                { "sys",
                  { { "cpu_mean", value(window_sys_cpu_.mean()) },
                    { "cpu_max", value(window_sys_cpu_.max()) },
                    { "load1_max", value(window_load_.max()) },
                    { "mem_used_max_mb", value(window_mem_.max()) },
                    { "temp_max_c", value(window_temp_.max()) },
                    { "throttled", window_throttled_ } } },
                { "proc", procs },
                { "rates", rates },
                { "lidar",
                  { { "scans", window_feat_scans_ },
                    { "hz_mean", value(window_lidar_hz_.mean()) },
                    { "hz_min", value(window_lidar_hz_.min()) },
                    { "skipped", window_counts_.value("lidar_sync/skipped", 0.0) },
                    { "incomplete", window_counts_.value("lidar_sync/incomplete", 0.0) } } },
                { "loc",
                  { { "updates", window_loc_updates_ },
                    { "proc_ms", summary(window_proc_ms_) },
                    { "scan_to_map_ms", summary(window_s2m_ms_) },
                    { "pose_age_ms", summary(window_pose_age_ms_) },
                    { "distance_m", value(window_distance_) },
                    { "counts", window_counts_ },
                    { "tilt", { { "droll_deg_median", value(window_droll_deg_.quantile(0.5)) }, { "dpitch_deg_median", value(window_dpitch_deg_.quantile(0.5)) }, { "biased", tilt_->biased() } } } } },
                { "events", window_events_ },
                { "events_dropped", window_events_dropped_ },
                { "logs", logs } };
  writer_->writeLine(line.dump(-1, ' ', false, Json::error_handler_t::replace));
}

void VineSLAMMonitor::clearWindow()
{
  window_samples_ = 0;
  window_events_ = window_events_dropped_ = 0;
  window_level_s_.clear();
  window_reasons_.clear();
  window_cpu_.clear();
  window_rss_.clear();
  window_sys_cpu_.clear();
  window_mem_.clear();
  window_temp_.clear();
  window_load_.clear();
  window_proc_ms_.clear();
  window_s2m_ms_.clear();
  window_pose_age_ms_.clear();
  window_droll_deg_.clear();
  window_dpitch_deg_.clear();
  window_throttled_ = 0;
  window_loc_updates_ = 0;
  window_feat_scans_ = 0;
  window_lidar_hz_.clear();
  window_counts_ = Json::object();
  window_distance_ = 0.0;
  window_logs_.clear();
  for (auto& t : rate_topics_)
  {
    t.hz_.clear();
    t.window_count_ = 0;
  }
}

}  // namespace vineslam_ros

#ifndef VINESLAM_NO_MAIN
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<vineslam_ros::VineSLAMMonitor>());
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("vineslam_monitor"), "Exception: %s", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
