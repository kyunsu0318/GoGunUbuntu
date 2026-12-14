// SPDX-License-Identifier: Apache-2.0
#include "perception.hpp"
#include "kcity_lidar_point_type_bridge/pointcloud_converter.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "kcity_lidar_perception/msg/obstacle_array.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
using sensor_msgs::msg::PointCloud2;
using kcity_lidar_perception::msg::ObstacleArray;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;
constexpr std::size_t kPointStep = 16;

float read_float(const std::uint8_t * bytes)
{
  const std::uint32_t word = static_cast<std::uint32_t>(bytes[0]) |
    (static_cast<std::uint32_t>(bytes[1]) << 8) |
    (static_cast<std::uint32_t>(bytes[2]) << 16) |
    (static_cast<std::uint32_t>(bytes[3]) << 24);
  float value;
  std::memcpy(&value, &word, sizeof(value));
  return value;
}

PointCloud2 subset(const PointCloud2 & source, const std::vector<std::size_t> & indices)
{
  PointCloud2 cloud;
  cloud.header = source.header;
  cloud.fields = source.fields;
  cloud.point_step = source.point_step;
  cloud.is_bigendian = source.is_bigendian;
  cloud.is_dense = source.is_dense;
  cloud.height = 1;
  cloud.width = indices.size();
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.data.resize(cloud.row_step);
  for (std::size_t i = 0; i < indices.size(); ++i) {
    std::memcpy(
      cloud.data.data() + i * kPointStep, source.data.data() + indices[i] * kPointStep, kPointStep);
  }
  return cloud;
}

ObstacleArray obstacles(const PointCloud2 & cloud, const kcity::Result & result)
{
  ObstacleArray output;
  output.header = cloud.header;
  for (const auto & cluster : result.clusters) {
    auto & obstacle = output.obstacles.emplace_back();
    obstacle.id = output.obstacles.size() - 1;
    obstacle.center.x = (cluster.min[0] + cluster.max[0]) / 2;
    obstacle.center.y = (cluster.min[1] + cluster.max[1]) / 2;
    obstacle.center.z = (cluster.min[2] + cluster.max[2]) / 2;
    obstacle.size.x = cluster.max[0] - cluster.min[0];
    obstacle.size.y = cluster.max[1] - cluster.min[1];
    obstacle.size.z = cluster.max[2] - cluster.min[2];
    obstacle.nearest_point.x = cluster.nearest[0];
    obstacle.nearest_point.y = cluster.nearest[1];
    obstacle.nearest_point.z = cluster.nearest[2];
    obstacle.nearest_distance_xy_m = cluster.distance;
    obstacle.point_count = cluster.count;
  }
  return output;
}

MarkerArray markers(const ObstacleArray & obstacles)
{
  MarkerArray output;
  auto & clear = output.markers.emplace_back();
  clear.header = obstacles.header;
  clear.action = Marker::DELETEALL;
  for (const auto & obstacle : obstacles.obstacles) {
    Marker box;
    box.header = obstacles.header;
    box.ns = "obstacle_box";
    box.id = obstacle.id;
    box.type = Marker::CUBE;
    box.pose.position = obstacle.center;
    box.pose.orientation.w = 1.0;
    box.scale.x = std::max(0.08, obstacle.size.x);
    box.scale.y = std::max(0.08, obstacle.size.y);
    box.scale.z = std::max(0.08, obstacle.size.z);
    box.color.r = 1.0F;
    box.color.g = 0.55F;
    box.color.a = 0.45F;
    box.lifetime.sec = 1;
    output.markers.push_back(box);

    Marker label;
    label.header = box.header;
    label.ns = "obstacle_range";
    label.id = box.id;
    label.type = Marker::TEXT_VIEW_FACING;
    label.pose = box.pose;
    label.pose.position.z += box.scale.z / 2 + 0.25;
    label.scale.z = 0.34;
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0F;
    label.lifetime = box.lifetime;
    const auto distance = std::to_string(obstacle.nearest_distance_xy_m);
    label.text = distance.substr(0, distance.find('.') + 3) + " m";
    output.markers.push_back(label);
  }
  return output;
}

class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode()
  : Node("perception")
  {
    namespace bridge = kcity_lidar_point_type_bridge;
    conversion_.input_intensity_min = param("input_intensity_min", 0.0);
    conversion_.input_intensity_max = param("input_intensity_max", 255.0);
    conversion_.out_of_range_policy = bridge::parse_out_of_range_policy(
      param("out_of_range_policy", std::string("clamp")));
    auto & tf = conversion_.coordinate_transform;
    tf.enabled = param("coordinate_transform.enabled", true);
    tf.extrinsics_verified = param("coordinate_transform.extrinsics_verified", false);
    tf.expected_input_frame = param("coordinate_transform.expected_input_frame", std::string());
    tf.source_coordinates_frame = param(
      "coordinate_transform.source_coordinates_frame", std::string());
    tf.output_frame = param("coordinate_transform.output_frame", std::string());
    tf.translation_x = param("coordinate_transform.translation.x", 0.0);
    tf.translation_y = param("coordinate_transform.translation.y", 0.0);
    tf.translation_z = param("coordinate_transform.translation.z", 0.0);
    tf.rotation_x = param("coordinate_transform.rotation.x", 0.0);
    tf.rotation_y = param("coordinate_transform.rotation.y", 0.0);
    tf.rotation_z = param("coordinate_transform.rotation.z", 0.0);
    tf.rotation_w = param("coordinate_transform.rotation.w", 1.0);
    if (!tf.enabled || !tf.extrinsics_verified) {
      throw std::invalid_argument("verified coordinate_transform must be enabled");
    }
    bridge::validate_conversion_config(conversion_);
    config_.lidar_origin = {tf.translation_x, tf.translation_y, tf.translation_z};
    config_.roi_min = box_param("roi.min_m", config_.roi_min);
    config_.roi_max = box_param("roi.max_m", config_.roi_max);
    config_.ground_z = param("ground.seed_z_m", config_.ground_z);
    config_.global_slope_deg = param("ground.global_slope_deg", config_.global_slope_deg);
    config_.local_slope_deg = param("ground.local_slope_deg", config_.local_slope_deg);
    config_.radial_bin_deg = param("ground.radial_bin_deg", config_.radial_bin_deg);
    config_.ground_tolerance = param("ground.height_tolerance_m", config_.ground_tolerance);
    config_.ground_anchor_gap = param("ground.anchor_gap_m", config_.ground_anchor_gap);
    config_.voxel_size = param("cluster.voxel_size_m", config_.voxel_size);
    const auto min_points = param<std::int64_t>("cluster.min_points", config_.min_cluster_points);
    if (min_points <= 0) {
      throw std::invalid_argument("cluster.min_points must be positive");
    }
    config_.min_cluster_points = min_points;
    kcity::validate(config_);

    const auto cloud_qos = rclcpp::SensorDataQoS();
    bridge_cloud_ = create_publisher<PointCloud2>("points_xyzirc", cloud_qos);
    roi_ = create_publisher<PointCloud2>("roi", cloud_qos);
    ground_ = create_publisher<PointCloud2>("ground", cloud_qos);
    non_ground_ = create_publisher<PointCloud2>("non_ground", cloud_qos);
    obstacles_ = create_publisher<ObstacleArray>("obstacles", rclcpp::QoS(5));
    markers_ = create_publisher<MarkerArray>("markers", rclcpp::QoS(5));
    input_ = create_subscription<PointCloud2>(
      "input", cloud_qos, [this](PointCloud2::ConstSharedPtr cloud) {process(*cloud);});
    RCLCPP_INFO(get_logger(), "CONTROL_BLOCKED DRIVING_PERMITTED=false");
  }

private:
  template<typename T>
  T param(const std::string & name, const T & fallback)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, fallback, descriptor);
  }

  kcity::Point box_param(const std::string & name, const kcity::Point & fallback)
  {
    const auto values = param(name, std::vector<double>(fallback.begin(), fallback.end()));
    if (values.size() != 3) {
      throw std::invalid_argument(name + " must contain three doubles");
    }
    return {values[0], values[1], values[2]};
  }

  void process(const PointCloud2 & input)
  {
    try {
      auto converted = kcity_lidar_point_type_bridge::convert_xyzi_to_xyzirc(input, conversion_);
      auto & cloud = converted.cloud;
      if (input.width > 0 && input.height > 0 && cloud.width == 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "All input returns were rejected");
        return;
      }
      std::vector<kcity::Point> points;
      points.reserve(cloud.width);
      for (std::size_t i = 0; i < cloud.data.size(); i += kPointStep) {
        const auto p = cloud.data.data() + i;
        points.push_back({read_float(p), read_float(p + 4), read_float(p + 8)});
      }
      const auto result = kcity::detect(points, config_);
      const auto detected = obstacles(cloud, result);
      roi_->publish(subset(cloud, result.roi));
      ground_->publish(subset(cloud, result.ground));
      non_ground_->publish(subset(cloud, result.non_ground));
      obstacles_->publish(detected);
      markers_->publish(markers(detected));
      bridge_cloud_->publish(std::move(cloud));
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "Rejected LiDAR frame: %s", error.what());
    } catch (const std::overflow_error & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "Rejected LiDAR frame: %s", error.what());
    }
  }

  kcity_lidar_point_type_bridge::ConversionConfig conversion_;
  kcity::Config config_;
  rclcpp::Subscription<PointCloud2>::SharedPtr input_;
  rclcpp::Publisher<PointCloud2>::SharedPtr bridge_cloud_, roi_, ground_, non_ground_;
  rclcpp::Publisher<ObstacleArray>::SharedPtr obstacles_;
  rclcpp::Publisher<MarkerArray>::SharedPtr markers_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PerceptionNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("perception"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
