#pragma once

#include <vineslam_ros/monitor/system_probe.h>
#include <vineslam_ros/monitor/tilt_bias.h>
#include <vineslam_ros/monitor/window_writer.h>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nlohmann/json.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vineslam_ros
{

/// Light on-robot monitor: every sample period (1 s) one JSON line with CPU / RAM of the machine and of the
/// VineSLAM processes, sensor rates, processing times and localization health; events (status changes,
/// WARN/ERROR logs, process restarts, sensors stopping) as separate lines; a summary at the end of every
/// window. Gzip JSON-lines files, one per window (5 min), oldest deleted above a size limit. Reads no point
/// clouds: the sensor topics are only counted (serialized messages).
class VineSLAMMonitor : public rclcpp::Node
{
public:
  explicit VineSLAMMonitor(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~VineSLAMMonitor() override;

private:
  using Json = nlohmann::json;

  struct ReasonTime;

  struct Config
  {
    std::string output_dir_;
    double window_s_ = 300.0;
    double sample_period_s_ = 1.0;
    double flush_period_s_ = 10.0;
    double raw_stats_period_s_ = 10.0;
    double process_refresh_s_ = 5.0;
    double max_disk_mb_ = 500.0;
    double sensor_timeout_s_ = 2.0;
    int max_events_per_window_ = 500;
    std::vector<std::string> process_names_;
    std::vector<std::string> rate_topics_;
    std::string log_name_filter_;
    monitor::TiltBiasDetector::Config tilt_;
  };

  /// Messages counted on one sensor topic (resolved, type found when a publisher appears)
  struct RateTopic
  {
    std::string name_;
    std::string resolved_;
    rclcpp::GenericSubscription::SharedPtr sub_;
    size_t count_ = 0;
    size_t bytes_ = 0;
    size_t window_count_ = 0;
    monitor::Samples hz_;
    std::chrono::steady_clock::time_point last_receipt_;
    bool alive_ = false;
  };

  void loadParameters();
  void subscribe();
  void connectRateTopics();

  void onLocalizationStats(const std_msgs::msg::String::SharedPtr msg);
  void onFeatureStats(const std_msgs::msg::String::SharedPtr msg);
  void onStatus(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg);
  void onState(const std_msgs::msg::String::SharedPtr msg);
  void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void onLog(const rcl_interfaces::msg::Log::SharedPtr msg);

  void onSample();
  void writeSample(double dt);
  void writeEvent(Json event);
  void rotate(monitor::WindowWriter::Clock::time_point now);
  void writeHeader();
  void writeSummary();
  void clearWindow();

  Json counterDeltas(const Json& stats);
  Json reasonList(const std::map<std::string, ReasonTime>& reasons);
  double wallSeconds() const;

  Config config_;
  std::unique_ptr<monitor::SystemProbe> probe_;
  std::unique_ptr<monitor::WindowWriter> writer_;
  std::unique_ptr<monitor::TiltBiasDetector> tilt_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr loc_stats_sub_, feat_stats_sub_, state_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr log_sub_;
  rclcpp::TimerBase::SharedPtr sample_timer_;
  std::vector<RateTopic> rate_topics_;

  // Per sample (cleared every sample)
  size_t loc_updates_ = 0, feat_scans_ = 0;
  monitor::Samples proc_ms_, s2m_ms_, pose_age_ms_, corners_, planars_;
  monitor::Samples droll_deg_, dpitch_deg_;  ///< scan-to-map corrections of the sample (one per optimisation)
  double last_s2m_count_ = -1.0;
  int worst_level_ = -1;
  Json last_loc_stats_, last_feat_stats_;
  Json counters_prev_ = Json::object();
  Json counters_sum_ = Json::object();

  // State kept across samples
  int status_level_ = -1;
  std::string status_message_;
  double status_since_ = 0.0;      ///< wall time of the last level change
  double last_status_wall_ = 0.0;  ///< wall time of the last status message
  struct ReasonTime
  {
    std::string example_;  ///< first message seen (with its numbers)
    double seconds_ = 0.0;
  };
  /// Time per "<LEVEL>: <reason with numbers masked>": of the current level episode / of the window
  std::map<std::string, ReasonTime> episode_reasons_, window_reasons_;
  std::string state_;
  bool have_pose_ = false;
  double pose_x_ = 0.0, pose_y_ = 0.0, pose_z_ = 0.0, pose_yaw_ = 0.0;
  double distance_ = 0.0, window_distance_ = 0.0;
  double last_sample_wall_ = 0.0, last_flush_wall_ = 0.0, last_raw_wall_ = 0.0, last_refresh_wall_ = 0.0;

  // Per window (summary)
  size_t window_samples_ = 0;
  int window_events_ = 0, window_events_dropped_ = 0;
  std::map<int, double> window_level_s_;
  std::map<std::string, monitor::Samples> window_cpu_, window_rss_;
  monitor::Samples window_sys_cpu_, window_mem_, window_temp_, window_load_;
  monitor::Samples window_proc_ms_, window_s2m_ms_, window_pose_age_ms_;
  monitor::Samples window_droll_deg_, window_dpitch_deg_;
  long window_throttled_ = 0;
  size_t window_loc_updates_ = 0;
  size_t window_feat_scans_ = 0;
  monitor::Samples window_lidar_hz_;         ///< scans processed by the feature extractor per second
  Json window_counts_ = Json::object();      ///< localization counter increments over the window
  std::map<std::string, Json> window_logs_;  // key: logger name + message
};

}  // namespace vineslam_ros
