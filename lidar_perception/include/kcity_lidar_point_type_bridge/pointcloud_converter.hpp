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

#ifndef KCITY_LIDAR_POINT_TYPE_BRIDGE__POINTCLOUD_CONVERTER_HPP_
#define KCITY_LIDAR_POINT_TYPE_BRIDGE__POINTCLOUD_CONVERTER_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace kcity_lidar_point_type_bridge
{

enum class OutOfRangePolicy
{
  Clamp,
  Drop,
};

struct CoordinateTransformConfig
{
  bool enabled{false};
  bool extrinsics_verified{false};
  std::string expected_input_frame;
  std::string source_coordinates_frame;
  std::string output_frame;
  double translation_x{0.0};
  double translation_y{0.0};
  double translation_z{0.0};
  double rotation_x{0.0};
  double rotation_y{0.0};
  double rotation_z{0.0};
  double rotation_w{1.0};
};

struct ConversionConfig
{
  double input_intensity_min{0.0};
  double input_intensity_max{255.0};
  OutOfRangePolicy out_of_range_policy{OutOfRangePolicy::Clamp};
  CoordinateTransformConfig coordinate_transform;
};

struct ConversionStatistics
{
  std::size_t input_points{0};
  std::size_t output_points{0};
  std::size_t dropped_non_finite_coordinates{0};
  std::size_t dropped_transformed_coordinates{0};
  std::size_t dropped_non_finite_intensity{0};
  std::size_t intensity_below_range{0};
  std::size_t intensity_above_range{0};
  std::size_t dropped_out_of_range{0};
  bool has_finite_intensity{false};
  double observed_intensity_min{std::numeric_limits<double>::quiet_NaN()};
  double observed_intensity_max{std::numeric_limits<double>::quiet_NaN()};
};

struct ConversionResult
{
  sensor_msgs::msg::PointCloud2 cloud;
  ConversionStatistics statistics;
};

// The source sensor does not supply these attributes. These values explicitly
// mean "unknown"; they must not be interpreted as measured return/channel data.
constexpr std::uint8_t kUnknownReturnType = 0U;  // Autoware ReturnType::INVALID
constexpr std::uint16_t kUnknownChannel = std::numeric_limits<std::uint16_t>::max();

OutOfRangePolicy parse_out_of_range_policy(const std::string & value);

void validate_conversion_config(const ConversionConfig & config);

ConversionResult convert_xyzi_to_xyzirc(
  const sensor_msgs::msg::PointCloud2 & input, const ConversionConfig & config);

}  // namespace kcity_lidar_point_type_bridge

#endif  // KCITY_LIDAR_POINT_TYPE_BRIDGE__POINTCLOUD_CONVERTER_HPP_
