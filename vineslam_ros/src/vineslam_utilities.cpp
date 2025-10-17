#include <vineslam_ros/vineslam_localization.h>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>

#include <chrono>
#include <sstream>
#include <iomanip>

namespace vineslam_ros
{

// ============================================================================
// PUBLISHING
// ============================================================================

void VineSLAMLocalization::publishPose(const rclcpp::Time& timestamp)
{
  vineslam_core::Pose pose, uncertainty;
  particle_filter_->getEstimatedPoseWithUncertainty(pose, uncertainty);

  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = timestamp;
  pose_msg.header.frame_id = core_params_.world_frame_id_;
  pose_msg.pose.pose = poseToGeometryMsg(pose);

  auto covariance = covarianceFromPose(uncertainty);
  std::copy(covariance.begin(), covariance.end(), pose_msg.pose.covariance.begin());

  pose_publisher_->publish(pose_msg);

  if (config_.publish_tf_)
  {
    publishTransform(pose, timestamp);
  }
}

void VineSLAMLocalization::publishPath(const rclcpp::Time& timestamp)
{
  vineslam_core::Pose pose, uncertainty;
  particle_filter_->getEstimatedPoseWithUncertainty(pose, uncertainty);

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = timestamp;
  pose_msg.header.frame_id = core_params_.world_frame_id_;
  pose_msg.pose = poseToGeometryMsg(pose);

  path_msg_.header.stamp = timestamp;
  path_msg_.header.frame_id = core_params_.world_frame_id_;
  path_msg_.poses.push_back(pose_msg);

  path_publisher_->publish(path_msg_);
}

void VineSLAMLocalization::publishParticles(const rclcpp::Time& timestamp)
{
  const auto& particles = particle_filter_->getParticlesRef();

  geometry_msgs::msg::PoseArray particles_msg;
  particles_msg.header.stamp = timestamp;
  particles_msg.header.frame_id = core_params_.world_frame_id_;
  particles_msg.poses.reserve(particles.size());

  for (const auto& particle : particles)
  {
    particles_msg.poses.push_back(poseToGeometryMsg(particle.pose_));
  }

  particles_publisher_->publish(particles_msg);
}

void VineSLAMLocalization::publishStats()
{
  std_msgs::msg::String stats_msg;
  stats_msg.data = generateStatsJson();
  stats_publisher_->publish(stats_msg);
}

void VineSLAMLocalization::publishTransform(const vineslam_core::Pose& pose, const rclcpp::Time& timestamp)
{
  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = timestamp;
  transform_msg.header.frame_id = core_params_.base_frame_id_;
  transform_msg.child_frame_id = core_params_.world_frame_id_;

  // Create inverse transform (base_link -> map)
  std::array<float, 9> rotation_matrix;
  pose.toRotMatrix(rotation_matrix);
  vineslam_core::Tf pose_transform(rotation_matrix, { pose.x_, pose.y_, pose.z_ });
  vineslam_core::Tf inverse_transform = pose_transform.inverse();

  transform_msg.transform.translation.x = inverse_transform.t_array_[0];
  transform_msg.transform.translation.y = inverse_transform.t_array_[1];
  transform_msg.transform.translation.z = inverse_transform.t_array_[2];

  vineslam_core::Pose inverse_pose(inverse_transform.R_array_, inverse_transform.t_array_);
  tf2::Quaternion quat;
  quat.setRPY(inverse_pose.R_, inverse_pose.P_, inverse_pose.Y_);
  transform_msg.transform.rotation = tf2::toMsg(quat);

  tf_broadcaster_->sendTransform(transform_msg);
}

void VineSLAMLocalization::publishMaps(const rclcpp::Time& timestamp)
{
  if (!map_ || !config_.enable_mapping_)
  {
    return;
  }

  try
  {
    // ========================================================================
    // Publish Corner Features Map
    // ========================================================================
    if (corners_map_publisher_)
    {
      std::vector<vineslam_core::Corner> all_corners = map_->getCorners();

      sensor_msgs::msg::PointCloud2 corners_msg;
      corners_msg.header.stamp = timestamp;
      corners_msg.header.frame_id = core_params_.world_frame_id_;

      if (!all_corners.empty())
      {
        // Define fields
        sensor_msgs::PointCloud2Modifier modifier(corners_msg);
        modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

        modifier.resize(all_corners.size());

        // Create iterators
        sensor_msgs::PointCloud2Iterator<float> iter_x(corners_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(corners_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(corners_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_intensity(corners_msg, "intensity");

        // Fill data
        for (const auto& corner : all_corners)
        {
          *iter_x = corner.pos_.x_;
          *iter_y = corner.pos_.y_;
          *iter_z = corner.pos_.z_;
          *iter_intensity = corner.pos_.intensity_;

          ++iter_x;
          ++iter_y;
          ++iter_z;
          ++iter_intensity;
        }
      }

      corners_map_publisher_->publish(corners_msg);
    }

    // ========================================================================
    // Publish Planar Features Map
    // ========================================================================
    if (planars_map_publisher_)
    {
      std::vector<vineslam_core::Planar> all_planars = map_->getPlanars();

      sensor_msgs::msg::PointCloud2 planars_msg;
      planars_msg.header.stamp = timestamp;
      planars_msg.header.frame_id = core_params_.world_frame_id_;

      if (!all_planars.empty())
      {
        // Define fields with normals
        sensor_msgs::PointCloud2Modifier modifier(planars_msg);
        modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

        modifier.resize(all_planars.size());

        // Create iterators
        sensor_msgs::PointCloud2Iterator<float> iter_x(planars_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(planars_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(planars_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> iter_intensity(planars_msg, "intensity");

        // Fill data
        for (const auto& planar : all_planars)
        {
          *iter_x = planar.pos_.x_;
          *iter_y = planar.pos_.y_;
          *iter_z = planar.pos_.z_;
          *iter_intensity = planar.pos_.intensity_;

          ++iter_x;
          ++iter_y;
          ++iter_z;
          ++iter_intensity;
        }
      }

      planars_map_publisher_->publish(planars_msg);
    }

    // ========================================================================
    // Publish Topological Map Structure
    // ========================================================================
    if (topological_map_publisher_)
    {
      visualization_msgs::msg::MarkerArray marker_array;

      // Define marker templates
      visualization_msgs::msg::Marker circle;
      circle.header.stamp = timestamp;
      circle.header.frame_id = core_params_.world_frame_id_;
      circle.ns = "circles";
      circle.type = visualization_msgs::msg::Marker::SPHERE;
      circle.action = visualization_msgs::msg::Marker::ADD;
      circle.scale.x = 0.8;
      circle.scale.y = 0.8;
      circle.scale.z = 0.8;
      circle.pose.orientation.w = 1.0;
      circle.color.r = 0.0f;
      circle.color.g = 0.0f;
      circle.color.b = 1.0f;
      circle.color.a = 1.0f;

      visualization_msgs::msg::Marker line_strip;
      line_strip.header.stamp = timestamp;
      line_strip.header.frame_id = core_params_.world_frame_id_;
      line_strip.ns = "lines";
      line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line_strip.action = visualization_msgs::msg::Marker::ADD;

      visualization_msgs::msg::Marker aligned_line_strip;
      aligned_line_strip.header.stamp = timestamp;
      aligned_line_strip.header.frame_id = core_params_.world_frame_id_;
      aligned_line_strip.ns = "aligned_lines";
      aligned_line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
      aligned_line_strip.action = visualization_msgs::msg::Marker::ADD;

      int id = 0;
      std::vector<int> connections;

      // Iterate through graph vertices
      for (size_t i = 0; i < map_->graph_vertexes_.size(); i++)
      {
        auto vertex = map_->graph_vertexes_[i];

        // Draw circle at vertex center
        circle.id = id++;
        circle.pose.position.x = map_->map_[vertex].center_.x_;
        circle.pose.position.y = map_->map_[vertex].center_.y_;
        circle.pose.position.z = 0.0;

        // Draw rectangle boundaries
        line_strip.id = id++;
        geometry_msgs::msg::Point c1, c2, c3, c4;
        c1.x = map_->map_[vertex].rectangle_[0].x_;
        c1.y = map_->map_[vertex].rectangle_[0].y_;
        c1.z = 0.0;
        c2.x = map_->map_[vertex].rectangle_[1].x_;
        c2.y = map_->map_[vertex].rectangle_[1].y_;
        c2.z = 0.0;
        c3.x = map_->map_[vertex].rectangle_[2].x_;
        c3.y = map_->map_[vertex].rectangle_[2].y_;
        c3.z = 0.0;
        c4.x = map_->map_[vertex].rectangle_[3].x_;
        c4.y = map_->map_[vertex].rectangle_[3].y_;
        c4.z = 0.0;

        line_strip.points.push_back(c1);
        line_strip.points.push_back(c2);
        line_strip.points.push_back(c3);
        line_strip.points.push_back(c4);
        line_strip.points.push_back(c1);

        // Color based on node status
        bool is_active = (std::find(map_->active_nodes_vertexes_.begin(), map_->active_nodes_vertexes_.end(), vertex) != map_->active_nodes_vertexes_.end());

        bool is_allocated = (std::find(map_->allocated_nodes_vertexes_.begin(), map_->allocated_nodes_vertexes_.end(), vertex) != map_->allocated_nodes_vertexes_.end());

        if (!is_active)
        {
          // Inactive node - grey
          line_strip.color.r = 0.3f;
          line_strip.color.g = 0.5f;
          line_strip.color.b = static_cast<float>(i) / static_cast<float>(map_->graph_vertexes_.size());
          line_strip.color.a = 0.9f;
          line_strip.scale.x = 0.3;
        }
        else if (!is_allocated)
        {
          // Active but not allocated - red
          line_strip.color.r = 1.0f;
          line_strip.color.g = 0.0f;
          line_strip.color.b = 0.0f;
          line_strip.color.a = 1.0f;
          line_strip.scale.x = 0.5;
        }
        else
        {
          // Active and allocated - green
          line_strip.color.r = 0.0f;
          line_strip.color.g = 1.0f;
          line_strip.color.b = 0.0f;
          line_strip.color.a = 1.0f;
          line_strip.scale.x = 0.5;
        }

        // Save markers
        marker_array.markers.push_back(circle);
        marker_array.markers.push_back(line_strip);

        // Clear for next iteration
        line_strip.points.clear();

        // Draw connections between adjacent nodes
        std::vector<uint32_t> adj_list;
        map_->getAdjacentList(vertex, &adj_list);

        for (auto adjacent_vertex : adj_list)
        {
          // Avoid drawing the same connection twice
          int v1_index = map_->map_[adjacent_vertex].index_;
          int v2_index = map_->map_[vertex].index_;
          int connection = std::stoi(std::to_string(std::min(v1_index, v2_index)) + std::to_string(std::max(v1_index, v2_index)));

          if (std::find(connections.begin(), connections.end(), connection) == connections.end())
          {
            connections.push_back(connection);

            line_strip.id = id++;
            geometry_msgs::msg::Point v1, v2;
            v1.x = map_->map_[adjacent_vertex].center_.x_;
            v1.y = map_->map_[adjacent_vertex].center_.y_;
            v1.z = 0.0;
            v2.x = map_->map_[vertex].center_.x_;
            v2.y = map_->map_[vertex].center_.y_;
            v2.z = 0.0;

            line_strip.points.push_back(v1);
            line_strip.points.push_back(v2);

            line_strip.color.r = 1.0f;
            line_strip.color.g = 1.0f;
            line_strip.color.b = 0.0f;
            line_strip.color.a = 0.6f;
            line_strip.scale.x = 0.2;

            marker_array.markers.push_back(line_strip);
            line_strip.points.clear();
          }
        }
      }

      topological_map_publisher_->publish(marker_array);
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error publishing maps: %s", e.what());
  }
}

// ============================================================================
// CONVERSION UTILITIES
// ============================================================================

bool VineSLAMLocalization::pointCloudToCorners(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Corner>& corners)
{
  try
  {
    corners.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    int corner_id = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++corner_id)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        vineslam_core::Point point(*iter_x, *iter_y, *iter_z);
        corners.emplace_back(point, 0, corner_id);
      }
    }

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting corners: %s", e.what());
    return false;
  }
}

bool VineSLAMLocalization::pointCloudToPlanars(const sensor_msgs::msg::PointCloud2::SharedPtr msg, std::vector<vineslam_core::Planar>& planars)
{
  try
  {
    planars.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    int planar_id = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++planar_id)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        vineslam_core::Point point(*iter_x, *iter_y, *iter_z);
        planars.emplace_back(point, 0, planar_id);
      }
    }

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting planars: %s", e.what());
    return false;
  }
}

bool VineSLAMLocalization::pointCloudToGroundPlane(const sensor_msgs::msg::PointCloud2::SharedPtr msg, vineslam_core::SemiPlane& ground_plane)
{
  try
  {
    ground_plane.points_.clear();

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_z))
      {
        ground_plane.points_.emplace_back(*iter_x, *iter_y, *iter_z);
      }
    }

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "Error converting ground plane: %s", e.what());
    return false;
  }
}

vineslam_core::Pose VineSLAMLocalization::odomMsgToPose(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  float x = static_cast<float>(msg->pose.pose.position.x);
  float y = static_cast<float>(msg->pose.pose.position.y);
  float z = static_cast<float>(msg->pose.pose.position.z);

  tf2::Quaternion quat;
  tf2::fromMsg(msg->pose.pose.orientation, quat);

  double roll, pitch, yaw;
  tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

  return vineslam_core::Pose(x, y, z, static_cast<float>(roll), static_cast<float>(pitch), static_cast<float>(yaw));
}

geometry_msgs::msg::Pose VineSLAMLocalization::poseToGeometryMsg(const vineslam_core::Pose& pose)
{
  geometry_msgs::msg::Pose pose_msg;

  pose_msg.position.x = pose.x_;
  pose_msg.position.y = pose.y_;
  pose_msg.position.z = pose.z_;

  tf2::Quaternion quat;
  quat.setRPY(pose.R_, pose.P_, pose.Y_);
  pose_msg.orientation = tf2::toMsg(quat);

  return pose_msg;
}

nav_msgs::msg::Odometry VineSLAMLocalization::poseToOdometryMsg(const vineslam_core::Pose& pose)
{
  nav_msgs::msg::Odometry odom_msg;

  odom_msg.pose.pose.position.x = pose.x_;
  odom_msg.pose.pose.position.y = pose.y_;
  odom_msg.pose.pose.position.z = pose.z_;

  tf2::Quaternion quat;
  quat.setRPY(pose.R_, pose.P_, pose.Y_);
  odom_msg.pose.pose.orientation = tf2::toMsg(quat);

  return odom_msg;
}

std::array<double, 36> VineSLAMLocalization::covarianceFromPose(const vineslam_core::Pose& uncertainty)
{
  std::array<double, 36> covariance{};

  covariance[0] = uncertainty.x_ * uncertainty.x_;
  covariance[7] = uncertainty.y_ * uncertainty.y_;
  covariance[14] = uncertainty.z_ * uncertainty.z_;
  covariance[21] = uncertainty.R_ * uncertainty.R_;
  covariance[28] = uncertainty.P_ * uncertainty.P_;
  covariance[35] = uncertainty.Y_ * uncertainty.Y_;

  return covariance;
}
}  // namespace vineslam_ros
