/**
 * @file golden_replay.cpp
 * @brief Deterministic replay of a bag through the feature extractor and the localization/mapping node
 *
 * Both nodes are built in this process and their callbacks are called directly, one bag message at a
 * time in recorded order: no executor, no timers, no real-time pacing, no dropped messages. The features
 * published by the extractor for a scan are taken from the localization's subscriptions in a fixed
 * order before the next bag message, and the background writes of released map nodes are waited for
 * after every callback. With a non-zero random_seed the output is a function of the bag and the
 * parameters only, so two runs can be compared byte for byte (scripts/benchmark/golden_replay.sh).
 *
 * Differences from a live run (ros2 bag play): the extractor's processing time no longer delays the
 * features against the odometry, the periodic map publication and statistics timers never run, and the
 * static transforms come from --static-tf (also published, for the extractor's start-up look-up).
 *
 * The nodes run on their own ROS domain (--domain-id, default from the process id) and localhost only,
 * so that a live VineSLAM on the default domain is neither disturbed nor heard.
 *
 * Usage:
 *   golden_replay --bag <path> --map-folder <new dir> --poses <file> [--seed N] [--max-scans N]
 *                 [--lidar-topic T] [--imu-topic T] [--odom-topic T] [--gps-topic T] [--heading-topic T]
 *                 [--static-tf parent child x y z qx qy qz qw]... [--domain-id N]
 *                 --ros-args --params-file <config.yaml> [--params-file <experiment.yaml>]...
 *
 * Poses file: one line per odometry message once the filter is initialised,
 *   <odom stamp [ns]> x y z roll pitch yaw   (%.9g)
 */

#include <vineslam_ros/vineslam_feature_extractor.h>
#include <vineslam_ros/vineslam_localization.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace vineslam_ros
{

struct GoldenReplayOptions
{
  std::string bag_;
  std::string map_folder_;
  std::string poses_;
  int seed_ = 1;
  size_t max_scans_ = 0;  ///< 0 = whole bag
  std::string lidar_topic_ = "/velodyne_points";
  std::string imu_topic_ = "/imu_um6/data";
  std::string odom_topic_ = "/husky_velocity_controller/odom";
  std::string gps_topic_ = "/fix";
  std::string heading_topic_;  ///< Empty: none
  std::vector<geometry_msgs::msg::TransformStamped> static_tfs_;
  int domain_id_ = -1;  ///< -1: from the process id
};

class GoldenReplay
{
public:
  explicit GoldenReplay(const GoldenReplayOptions& options) : options_(options)
  {
  }

  int run()
  {
    rclcpp::NodeOptions node_options;
    // Wall clock: nothing feeds /clock, and use_sim_time would freeze the TF look-up timeouts
    node_options.parameter_overrides({ rclcpp::Parameter("use_sim_time", false), rclcpp::Parameter("random_seed", options_.seed_) });

    // Static transforms first: the extractor looks up LiDAR -> base in its constructor
    auto helper = std::make_shared<rclcpp::Node>("golden_replay", node_options);
    tf2_ros::StaticTransformBroadcaster static_broadcaster(helper);
    if (!options_.static_tfs_.empty())
    {
      static_broadcaster.sendTransform(options_.static_tfs_);
    }

    auto extractor = std::make_shared<VineSLAMFeatureExtractor>(node_options);
    rclcpp::NodeOptions localization_options = node_options;
    localization_options.parameter_overrides().push_back(rclcpp::Parameter("topological_map.folder", options_.map_folder_));
    auto localization = std::make_shared<VineSLAMLocalization>(localization_options);
    for (const auto& tf : options_.static_tfs_)
    {
      extractor->tf_buffer_->setTransform(tf, "golden_replay", true);
      localization->tf_buffer_->setTransform(tf, "golden_replay", true);
    }
    if (!extractor->has_lidar_to_base_tf_)
    {
      RCLCPP_ERROR(helper->get_logger(), "The extractor has no LiDAR -> base transform: pass it with --static-tf");
      return 1;
    }

    // Feature topics in a fixed order (the extractor publishes all of them, or none, per scan)
    struct FeatureLink
    {
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
      rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
      void (VineSLAMLocalization::*callback_)(const sensor_msgs::msg::PointCloud2::SharedPtr);
    };
    std::vector<FeatureLink> links = {
      { extractor->corners_publisher_, localization->corners_subscriber_, &VineSLAMLocalization::cornersCallback },
      { extractor->planars_publisher_, localization->planars_subscriber_, &VineSLAMLocalization::planarsCallback },
      { extractor->planars_less_flat_publisher_, localization->planars_less_flat_subscriber_, &VineSLAMLocalization::planarsLessFlatCallback },
      { extractor->ground_plane_publisher_, localization->ground_plane_subscriber_, &VineSLAMLocalization::groundPlaneCallback },
      { extractor->less_flat_lego_publisher_, localization->less_flat_lego_subscriber_, &VineSLAMLocalization::lessFlatLegoCallback },
      { extractor->corners_less_sharp_publisher_, localization->less_sharp_subscriber_, &VineSLAMLocalization::lessSharpCallback },
      { extractor->outliers_publisher_, localization->outliers_subscriber_, &VineSLAMLocalization::outliersCallback },
    };
    std::vector<FeatureLink> active;
    for (const auto& l : links)
    {
      if (l.publisher_ && l.subscription_)
      {
        active.push_back(l);
      }
    }
    // Discovery is asynchronous: a message published before the match would be lost
    for (const auto& l : active)
    {
      if (!waitFor([&l]() { return l.publisher_->get_subscription_count() > 0; }, 10.0))
      {
        RCLCPP_ERROR(helper->get_logger(), "%s: the localization subscription was not discovered", l.publisher_->get_topic_name());
        return 1;
      }
    }

    FILE* poses = std::fopen(options_.poses_.c_str(), "w");
    if (poses == nullptr)
    {
      RCLCPP_ERROR(helper->get_logger(), "Cannot write %s", options_.poses_.c_str());
      return 1;
    }

    rosbag2_cpp::Reader reader;
    reader.open(options_.bag_);
    rclcpp::Serialization<sensor_msgs::msg::PointCloud2> cloud_serialization;
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_serialization;
    rclcpp::Serialization<nav_msgs::msg::Odometry> odom_serialization;
    rclcpp::Serialization<sensor_msgs::msg::NavSatFix> fix_serialization;
    rclcpp::Serialization<geometry_msgs::msg::Vector3Stamped> heading_serialization;

    size_t scans = 0, feature_scans = 0, odoms = 0, lines = 0;
    int status = 0;
    try
    {
      while (reader.has_next() && rclcpp::ok())
      {
        auto bag_message = reader.read_next();
        const std::string& topic = bag_message->topic_name;
        rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
        if (topic == options_.lidar_topic_)
        {
          if (options_.max_scans_ > 0 && scans >= options_.max_scans_)
          {
            break;
          }
          ++scans;
          auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
          cloud_serialization.deserialize_message(&serialized, cloud.get());
          const size_t published = extractor->published_scans_;
          extractor->pointCloudCallback(cloud);
          if (extractor->published_scans_ != published)
          {
            ++feature_scans;
            for (const auto& l : active)
            {
              auto features = std::make_shared<sensor_msgs::msg::PointCloud2>();
              rclcpp::MessageInfo info;
              if (!waitFor([&]() { return l.subscription_->take(*features, info); }, 10.0))
              {
                throw std::runtime_error(std::string("no message on ") + l.subscription_->get_topic_name() + " after a published scan");
              }
              (localization.get()->*l.callback_)(features);
            }
            localization->waitForNodeWrites();
          }
        }
        else if (topic == options_.imu_topic_)
        {
          sensor_msgs::msg::Imu imu;
          imu_serialization.deserialize_message(&serialized, &imu);
          // A copy per node: a callback may modify its message
          if (extractor->imu_subscriber_)
          {
            extractor->imuCallback(std::make_shared<sensor_msgs::msg::Imu>(imu));
          }
          if (localization->imu_subscriber_)
          {
            localization->imuCallback(std::make_shared<sensor_msgs::msg::Imu>(imu));
          }
        }
        else if (topic == options_.odom_topic_)
        {
          ++odoms;
          nav_msgs::msg::Odometry odom;
          odom_serialization.deserialize_message(&serialized, &odom);
          if (extractor->odom_subscriber_)
          {
            extractor->odomCallback(std::make_shared<nav_msgs::msg::Odometry>(odom));
          }
          if (localization->odom_subscriber_)
          {
            localization->odomCallback(std::make_shared<nav_msgs::msg::Odometry>(odom));
            localization->waitForNodeWrites();
          }
          if (localization->initialized_ && localization->particle_filter_)
          {
            const vineslam_core::Pose p = localization->particle_filter_->getEstimatedPose();
            std::fprintf(poses, "%lld %.9g %.9g %.9g %.9g %.9g %.9g\n", static_cast<long long>(rclcpp::Time(odom.header.stamp).nanoseconds()), p.x_, p.y_, p.z_, p.R_, p.P_, p.Y_);
            ++lines;
          }
        }
        else if (topic == options_.gps_topic_ && localization->gps_subscriber_)
        {
          auto fix = std::make_shared<sensor_msgs::msg::NavSatFix>();
          fix_serialization.deserialize_message(&serialized, fix.get());
          localization->gpsCallback(fix);
        }
        else if (!options_.heading_topic_.empty() && topic == options_.heading_topic_ && localization->gps_heading_subscriber_)
        {
          auto heading = std::make_shared<geometry_msgs::msg::Vector3Stamped>();
          heading_serialization.deserialize_message(&serialized, heading.get());
          localization->gpsHeadingCallback(heading);
        }
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(helper->get_logger(), "Replay stopped: %s", e.what());
      status = 1;
    }
    std::fclose(poses);
    RCLCPP_INFO(helper->get_logger(), "%zu scans (%zu with features), %zu odometry messages, %zu poses written to %s", scans, feature_scans, odoms, lines, options_.poses_.c_str());

    // The destructors write the map files (mapping) or the last pose (localization only)
    localization.reset();
    extractor.reset();
    return status;
  }

private:
  /** @brief Polls the condition until true or the timeout [s] */
  template <typename Condition>
  static bool waitFor(Condition condition, double timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    while (!condition())
    {
      if (std::chrono::steady_clock::now() > deadline)
      {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    return true;
  }

  GoldenReplayOptions options_;
};

}  // namespace vineslam_ros

namespace
{

void usage()
{
  std::fprintf(stderr, "Usage: golden_replay --bag <path> --map-folder <new dir> --poses <file> [--seed N] [--max-scans N]\n"
                       "                     [--lidar-topic T] [--imu-topic T] [--odom-topic T] [--gps-topic T] [--heading-topic T]\n"
                       "                     [--static-tf parent child x y z qx qy qz qw]... [--domain-id N]\n"
                       "                     --ros-args --params-file <config.yaml> [--params-file <experiment.yaml>]...\n");
}

bool parse(const std::vector<std::string>& args, vineslam_ros::GoldenReplayOptions& o)
{
  for (size_t i = 1; i < args.size(); ++i)
  {
    const std::string& a = args[i];
    auto value = [&](std::string& out) {
      if (i + 1 >= args.size())
      {
        throw std::invalid_argument(a + " needs a value");
      }
      out = args[++i];
    };
    std::string v;
    if (a == "--bag")
      value(o.bag_);
    else if (a == "--map-folder")
      value(o.map_folder_);
    else if (a == "--poses")
      value(o.poses_);
    else if (a == "--lidar-topic")
      value(o.lidar_topic_);
    else if (a == "--imu-topic")
      value(o.imu_topic_);
    else if (a == "--odom-topic")
      value(o.odom_topic_);
    else if (a == "--gps-topic")
      value(o.gps_topic_);
    else if (a == "--heading-topic")
      value(o.heading_topic_);
    else if (a == "--seed")
    {
      value(v);
      o.seed_ = std::stoi(v);
    }
    else if (a == "--max-scans")
    {
      value(v);
      o.max_scans_ = std::stoul(v);
    }
    else if (a == "--domain-id")
    {
      value(v);
      o.domain_id_ = std::stoi(v);
    }
    else if (a == "--static-tf")
    {
      if (i + 9 >= args.size())
      {
        throw std::invalid_argument("--static-tf needs parent child x y z qx qy qz qw");
      }
      geometry_msgs::msg::TransformStamped tf;
      tf.header.frame_id = args[++i];
      tf.child_frame_id = args[++i];
      tf.transform.translation.x = std::stod(args[++i]);
      tf.transform.translation.y = std::stod(args[++i]);
      tf.transform.translation.z = std::stod(args[++i]);
      tf.transform.rotation.x = std::stod(args[++i]);
      tf.transform.rotation.y = std::stod(args[++i]);
      tf.transform.rotation.z = std::stod(args[++i]);
      tf.transform.rotation.w = std::stod(args[++i]);
      o.static_tfs_.push_back(tf);
    }
    else
    {
      throw std::invalid_argument("unknown argument " + a);
    }
  }
  if (o.bag_.empty() || o.map_folder_.empty() || o.poses_.empty())
  {
    throw std::invalid_argument("--bag, --map-folder and --poses are required");
  }
  if (o.map_folder_.back() != '/')
  {
    o.map_folder_ += '/';
  }
  return true;
}

}  // namespace

int main(int argc, char** argv)
{
  vineslam_ros::GoldenReplayOptions options;
  try
  {
    parse(rclcpp::remove_ros_arguments(argc, argv), options);
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "%s\n", e.what());
    usage();
    return 2;
  }
  if (options.seed_ == 0)
  {
    std::fprintf(stderr, "Warning: --seed 0 leaves the random generators unseeded: the output is not reproducible\n");
  }
  // The map folder is written (and its node files read back): never reuse one
  std::error_code ec;
  if (std::filesystem::exists(options.map_folder_) && !std::filesystem::is_empty(options.map_folder_, ec))
  {
    std::fprintf(stderr, "Map folder %s is not empty; give a new one\n", options.map_folder_.c_str());
    return 2;
  }

  // Own domain, localhost only: a live VineSLAM elsewhere must not see these nodes, nor they it
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  rclcpp::InitOptions init_options;
  init_options.set_domain_id(static_cast<size_t>(options.domain_id_ >= 0 ? options.domain_id_ : 1 + getpid() % 100));
  rclcpp::init(argc, argv, init_options);
  int status = 1;
  try
  {
    status = vineslam_ros::GoldenReplay(options).run();
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("golden_replay"), "Exception: %s", e.what());
  }
  rclcpp::shutdown();
  return status;
}
