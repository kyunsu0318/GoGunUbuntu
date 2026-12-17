// Copyright 2026 K-City Autoware Project
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "kcity_lidar_point_type_bridge/pointcloud_converter.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace kcity_lidar_point_type_bridge
{

class LidarPointTypeBridgeNode : public rclcpp::Node
{
public:
  LidarPointTypeBridgeNode()
  : Node("kcity_lidar_point_type_bridge")
  {
    config_.input_intensity_min = declare_parameter<double>("input_intensity_min", 0.0);
    config_.input_intensity_max = declare_parameter<double>("input_intensity_max", 255.0);
    config_.out_of_range_policy = parse_out_of_range_policy(
      declare_parameter<std::string>("out_of_range_policy", "clamp"));
    auto & transform = config_.coordinate_transform;
    transform.enabled = declare_parameter<bool>("coordinate_transform.enabled", true);
    transform.extrinsics_verified =
      declare_parameter<bool>("coordinate_transform.extrinsics_verified", false);
    transform.expected_input_frame =
      declare_parameter<std::string>("coordinate_transform.expected_input_frame", "/map");
    transform.source_coordinates_frame =
      declare_parameter<std::string>("coordinate_transform.source_coordinates_frame", "");
    transform.output_frame =
      declare_parameter<std::string>("coordinate_transform.output_frame", "");
    transform.translation_x =
      declare_parameter<double>("coordinate_transform.translation.x", 0.0);
    transform.translation_y =
      declare_parameter<double>("coordinate_transform.translation.y", 0.0);
    transform.translation_z =
      declare_parameter<double>("coordinate_transform.translation.z", 0.0);
    transform.rotation_x =
      declare_parameter<double>("coordinate_transform.rotation.x", 0.0);
    transform.rotation_y =
      declare_parameter<double>("coordinate_transform.rotation.y", 0.0);
    transform.rotation_z =
      declare_parameter<double>("coordinate_transform.rotation.z", 0.0);
    transform.rotation_w =
      declare_parameter<double>("coordinate_transform.rotation.w", 1.0);
    if (!transform.enabled) {
      throw std::invalid_argument(
              "coordinate_transform.enabled must be true: this MORAI source has a known "
              "mismatch between frame_id and XYZ coordinate semantics");
    }
    validate_conversion_config(config_);

    const auto qos_depth = declare_parameter<std::int64_t>("qos_depth", 5);
    if (qos_depth <= 0) {
      throw std::invalid_argument("qos_depth must be greater than zero");
    }
    report_every_n_messages_ =
      declare_parameter<std::int64_t>("report_every_n_messages", 100);
    if (report_every_n_messages_ <= 0) {
      throw std::invalid_argument("report_every_n_messages must be greater than zero");
    }

    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(static_cast<std::size_t>(qos_depth));
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("output", qos);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "input", qos,
      std::bind(&LidarPointTypeBridgeNode::pointcloud_callback, this, std::placeholders::_1));

    RCLCPP_WARN(
      get_logger(),
      "return_type=0 (INVALID) and channel=65535 (UNKNOWN sentinel) are metadata placeholders; "
      "they are not MORAI sensor measurements");
    RCLCPP_INFO(
      get_logger(),
      "intensity mapping range is [%.6g, %.6g], policy=%s, SensorDataQoS depth=%" PRId64,
      config_.input_intensity_min, config_.input_intensity_max,
      config_.out_of_range_policy == OutOfRangePolicy::Clamp ? "clamp" : "drop",
      qos_depth);
    RCLCPP_INFO(
      get_logger(),
      "verified coordinate transform %s <- %s: translation=[%.6g, %.6g, %.6g], "
      "quaternion=[%.6g, %.6g, %.6g, %.6g]; exact input frame_id='%s'",
      transform.output_frame.c_str(), transform.source_coordinates_frame.c_str(),
      transform.translation_x, transform.translation_y, transform.translation_z,
      transform.rotation_x, transform.rotation_y, transform.rotation_z, transform.rotation_w,
      transform.expected_input_frame.c_str());
  }

private:
  void pointcloud_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr message)
  {
    try {
      auto result = convert_xyzi_to_xyzirc(*message, config_);
      ++message_count_;

      if (
        message_count_ == 1U ||
        message_count_ % static_cast<std::uint64_t>(report_every_n_messages_) == 0U)
      {
        const auto & statistics = result.statistics;
        if (statistics.has_finite_intensity) {
          RCLCPP_INFO(
            get_logger(),
            "cloud %" PRIu64 ": points in=%zu out=%zu, observed intensity=[%.6g, %.6g], "
            "nonfinite xyz=%zu, transformed xyz rejected=%zu, nonfinite intensity=%zu, "
            "below=%zu, above=%zu, "
            "range-dropped=%zu",
            message_count_, statistics.input_points, statistics.output_points,
            statistics.observed_intensity_min,
            statistics.observed_intensity_max, statistics.dropped_non_finite_coordinates,
            statistics.dropped_transformed_coordinates,
            statistics.dropped_non_finite_intensity, statistics.intensity_below_range,
            statistics.intensity_above_range, statistics.dropped_out_of_range);
        } else {
          RCLCPP_WARN(
            get_logger(),
            "cloud %" PRIu64 " has no finite intensity values; points in=%zu out=%zu",
            message_count_, statistics.input_points, statistics.output_points);
        }
      }

      publisher_->publish(std::move(result.cloud));
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "rejected input PointCloud2 message: %s", error.what());
    }
  }

  ConversionConfig config_;
  std::int64_t report_every_n_messages_{100};
  std::uint64_t message_count_{0U};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace kcity_lidar_point_type_bridge

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(
    std::make_shared<kcity_lidar_point_type_bridge::LidarPointTypeBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
