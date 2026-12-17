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

#include "kcity_lidar_point_type_bridge/pointcloud_converter.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_field.hpp>

namespace kcity_lidar_point_type_bridge
{
namespace
{

constexpr std::uint32_t kPointStep = 16U;
constexpr double kQuaternionNormTolerance = 1.0e-6;

struct RotationMatrix
{
  double xx;
  double xy;
  double xz;
  double yx;
  double yy;
  double yz;
  double zx;
  double zy;
  double zz;
};

std::size_t checked_multiply(
  const std::size_t left, const std::size_t right, const char * description)
{
  if (left != 0U && right > std::numeric_limits<std::size_t>::max() / left) {
    throw std::overflow_error(std::string(description) + " size overflows size_t");
  }
  return left * right;
}

sensor_msgs::msg::PointField make_field(
  const std::string & name, const std::uint32_t offset, const std::uint8_t datatype)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1U;
  return field;
}

void validate_required_field(
  const sensor_msgs::msg::PointCloud2 & input, const std::string & name,
  const std::uint32_t expected_offset, const std::uint8_t expected_datatype)
{
  const sensor_msgs::msg::PointField * match = nullptr;
  for (const auto & field : input.fields) {
    if (field.name == name) {
      if (match != nullptr) {
        throw std::invalid_argument("duplicate PointCloud2 field: " + name);
      }
      match = &field;
    }
  }

  if (match == nullptr) {
    throw std::invalid_argument("missing PointCloud2 field: " + name);
  }
  if (
    match->offset != expected_offset || match->datatype != expected_datatype ||
    match->count != 1U)
  {
    throw std::invalid_argument("unexpected layout for PointCloud2 field: " + name);
  }
}

void validate_input_layout(const sensor_msgs::msg::PointCloud2 & input)
{
  using sensor_msgs::msg::PointField;

  if (input.is_bigendian) {
    throw std::invalid_argument("big-endian PointCloud2 input is not supported");
  }
  if (input.point_step != kPointStep) {
    throw std::invalid_argument("input point_step must be 16 bytes");
  }
  if (input.height == 0U) {
    throw std::invalid_argument("input height must be at least one");
  }
  if (input.fields.size() != 4U) {
    throw std::invalid_argument("input must contain exactly x, y, z, and intensity fields");
  }

  validate_required_field(input, "x", 0U, PointField::FLOAT32);
  validate_required_field(input, "y", 4U, PointField::FLOAT32);
  validate_required_field(input, "z", 8U, PointField::FLOAT32);
  validate_required_field(input, "intensity", 12U, PointField::FLOAT32);

  const auto minimum_row_step =
    checked_multiply(static_cast<std::size_t>(input.width), kPointStep, "input row");
  if (static_cast<std::size_t>(input.row_step) < minimum_row_step) {
    throw std::invalid_argument("input row_step is smaller than width * point_step");
  }

  const auto expected_data_size = checked_multiply(
    static_cast<std::size_t>(input.height), static_cast<std::size_t>(input.row_step),
    "input data");
  if (input.data.size() != expected_data_size) {
    throw std::invalid_argument("input data length must equal height * row_step");
  }
}

float read_float32(const std::uint8_t * data)
{
  float value = 0.0F;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

void write_float32(std::uint8_t * data, const float value)
{
  std::memcpy(data, &value, sizeof(value));
}

bool contains_whitespace(const std::string & value)
{
  return std::any_of(
    value.begin(), value.end(), [](const unsigned char character) {
      return std::isspace(character) != 0;
    });
}

void validate_frame_name(const std::string & value, const char * description)
{
  if (value.empty()) {
    throw std::invalid_argument(std::string(description) + " must not be empty");
  }
  if (contains_whitespace(value)) {
    throw std::invalid_argument(std::string(description) + " must not contain whitespace");
  }
}

void validate_coordinate_transform_config(const CoordinateTransformConfig & config)
{
  if (!config.enabled) {
    return;
  }
  if (!config.extrinsics_verified) {
    throw std::invalid_argument(
            "coordinate transform is enabled but extrinsics_verified is false");
  }

  validate_frame_name(config.expected_input_frame, "expected_input_frame");
  validate_frame_name(config.source_coordinates_frame, "source_coordinates_frame");
  validate_frame_name(config.output_frame, "output_frame");
  if (config.source_coordinates_frame.front() == '/') {
    throw std::invalid_argument("source_coordinates_frame must not start with '/'");
  }
  if (config.output_frame.front() == '/') {
    throw std::invalid_argument("output_frame must not start with '/'");
  }
  if (config.source_coordinates_frame == config.output_frame) {
    throw std::invalid_argument(
            "source_coordinates_frame and output_frame must describe different frames");
  }

  const double values[] = {
    config.translation_x, config.translation_y, config.translation_z,
    config.rotation_x, config.rotation_y, config.rotation_z, config.rotation_w};
  if (!std::all_of(
      std::begin(values), std::end(values), [](const double value) {
        return std::isfinite(value);
      }))
  {
    throw std::invalid_argument("coordinate transform values must be finite");
  }

  const double quaternion_norm_squared =
    config.rotation_x * config.rotation_x + config.rotation_y * config.rotation_y +
    config.rotation_z * config.rotation_z + config.rotation_w * config.rotation_w;
  if (std::abs(quaternion_norm_squared - 1.0) > kQuaternionNormTolerance) {
    throw std::invalid_argument("coordinate transform quaternion must have unit norm");
  }
}

RotationMatrix make_rotation_matrix(const CoordinateTransformConfig & config)
{
  const double x = config.rotation_x;
  const double y = config.rotation_y;
  const double z = config.rotation_z;
  const double w = config.rotation_w;
  return {
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
    2.0 * (x * z + y * w), 2.0 * (x * y + z * w),
    1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
    1.0 - 2.0 * (x * x + y * y)};
}

bool transform_coordinates(
  const float input_x, const float input_y, const float input_z,
  const CoordinateTransformConfig & config, const RotationMatrix & rotation,
  float & output_x, float & output_y, float & output_z)
{
  const double x = rotation.xx * input_x + rotation.xy * input_y + rotation.xz * input_z +
    config.translation_x;
  const double y = rotation.yx * input_x + rotation.yy * input_y + rotation.yz * input_z +
    config.translation_y;
  const double z = rotation.zx * input_x + rotation.zy * input_y + rotation.zz * input_z +
    config.translation_z;
  constexpr double float_limit = static_cast<double>(std::numeric_limits<float>::max());
  if (
    !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
    std::abs(x) > float_limit || std::abs(y) > float_limit || std::abs(z) > float_limit)
  {
    return false;
  }
  output_x = static_cast<float>(x);
  output_y = static_cast<float>(y);
  output_z = static_cast<float>(z);
  return std::isfinite(output_x) && std::isfinite(output_y) && std::isfinite(output_z);
}

void update_observed_intensity(ConversionStatistics & statistics, const double intensity)
{
  if (!statistics.has_finite_intensity) {
    statistics.has_finite_intensity = true;
    statistics.observed_intensity_min = intensity;
    statistics.observed_intensity_max = intensity;
    return;
  }
  statistics.observed_intensity_min =
    std::min(statistics.observed_intensity_min, intensity);
  statistics.observed_intensity_max =
    std::max(statistics.observed_intensity_max, intensity);
}

std::uint8_t map_intensity_to_uint8(const double intensity, const ConversionConfig & config)
{
  const double clamped =
    std::clamp(intensity, config.input_intensity_min, config.input_intensity_max);
  const double normalized = (clamped - config.input_intensity_min) /
    (config.input_intensity_max - config.input_intensity_min);
  const double rounded = std::round(normalized * 255.0);
  return static_cast<std::uint8_t>(std::clamp(rounded, 0.0, 255.0));
}

}  // namespace

OutOfRangePolicy parse_out_of_range_policy(const std::string & value)
{
  if (value == "clamp") {
    return OutOfRangePolicy::Clamp;
  }
  if (value == "drop") {
    return OutOfRangePolicy::Drop;
  }
  throw std::invalid_argument("out_of_range_policy must be 'clamp' or 'drop'");
}

void validate_conversion_config(const ConversionConfig & config)
{
  if (
    !std::isfinite(config.input_intensity_min) ||
    !std::isfinite(config.input_intensity_max))
  {
    throw std::invalid_argument("intensity bounds must be finite");
  }
  if (config.input_intensity_max <= config.input_intensity_min) {
    throw std::invalid_argument("input_intensity_max must be greater than input_intensity_min");
  }
  validate_coordinate_transform_config(config.coordinate_transform);
}

ConversionResult convert_xyzi_to_xyzirc(
  const sensor_msgs::msg::PointCloud2 & input, const ConversionConfig & config)
{
  validate_conversion_config(config);
  validate_input_layout(input);
  const auto & transform_config = config.coordinate_transform;
  if (
    transform_config.enabled &&
    input.header.frame_id != transform_config.expected_input_frame)
  {
    throw std::invalid_argument(
            "input frame_id does not exactly match expected_input_frame: expected '" +
            transform_config.expected_input_frame + "', received '" + input.header.frame_id + "'");
  }
  const auto rotation = make_rotation_matrix(transform_config);

  ConversionResult result;
  result.statistics.input_points = checked_multiply(
    static_cast<std::size_t>(input.width), static_cast<std::size_t>(input.height),
    "input point count");

  auto & output = result.cloud;
  output.header = input.header;
  if (transform_config.enabled) {
    output.header.frame_id = transform_config.output_frame;
  }
  output.height = 1U;
  output.is_bigendian = false;
  output.point_step = kPointStep;
  output.is_dense = true;
  output.fields = {
    make_field("x", 0U, sensor_msgs::msg::PointField::FLOAT32),
    make_field("y", 4U, sensor_msgs::msg::PointField::FLOAT32),
    make_field("z", 8U, sensor_msgs::msg::PointField::FLOAT32),
    make_field("intensity", 12U, sensor_msgs::msg::PointField::UINT8),
    make_field("return_type", 13U, sensor_msgs::msg::PointField::UINT8),
    make_field("channel", 14U, sensor_msgs::msg::PointField::UINT16),
  };

  const auto maximum_output_size =
    checked_multiply(result.statistics.input_points, kPointStep, "output data");
  output.data.reserve(maximum_output_size);

  for (std::size_t row = 0U; row < input.height; ++row) {
    for (std::size_t column = 0U; column < input.width; ++column) {
      const std::size_t input_offset =
        row * static_cast<std::size_t>(input.row_step) + column * kPointStep;
      const std::uint8_t * source = input.data.data() + input_offset;

      const float x = read_float32(source);
      const float y = read_float32(source + 4U);
      const float z = read_float32(source + 8U);
      const float intensity = read_float32(source + 12U);

      if (std::isfinite(intensity)) {
        update_observed_intensity(result.statistics, static_cast<double>(intensity));
      }

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        ++result.statistics.dropped_non_finite_coordinates;
        continue;
      }
      if (!std::isfinite(intensity)) {
        ++result.statistics.dropped_non_finite_intensity;
        continue;
      }

      float output_x = x;
      float output_y = y;
      float output_z = z;
      if (
        transform_config.enabled &&
        !transform_coordinates(
          x, y, z, transform_config, rotation, output_x, output_y, output_z))
      {
        ++result.statistics.dropped_transformed_coordinates;
        continue;
      }

      const bool below_range = intensity < config.input_intensity_min;
      const bool above_range = intensity > config.input_intensity_max;
      if (below_range) {
        ++result.statistics.intensity_below_range;
      }
      if (above_range) {
        ++result.statistics.intensity_above_range;
      }
      if (
        (below_range || above_range) &&
        config.out_of_range_policy == OutOfRangePolicy::Drop)
      {
        ++result.statistics.dropped_out_of_range;
        continue;
      }

      const std::size_t output_offset = output.data.size();
      output.data.resize(output_offset + kPointStep);
      std::uint8_t * destination = output.data.data() + output_offset;
      write_float32(destination, output_x);
      write_float32(destination + 4U, output_y);
      write_float32(destination + 8U, output_z);
      destination[12] = map_intensity_to_uint8(intensity, config);
      destination[13] = kUnknownReturnType;
      destination[14] = static_cast<std::uint8_t>(kUnknownChannel & 0xFFU);
      destination[15] = static_cast<std::uint8_t>((kUnknownChannel >> 8U) & 0xFFU);
    }
  }

  result.statistics.output_points = output.data.size() / kPointStep;
  if (result.statistics.output_points > std::numeric_limits<std::uint32_t>::max()) {
    throw std::overflow_error("output point count does not fit PointCloud2 width");
  }
  output.width = static_cast<std::uint32_t>(result.statistics.output_points);

  const auto row_step = checked_multiply(output.width, kPointStep, "output row");
  if (row_step > std::numeric_limits<std::uint32_t>::max()) {
    throw std::overflow_error("output row_step does not fit uint32");
  }
  output.row_step = static_cast<std::uint32_t>(row_step);

  if (output.data.size() != static_cast<std::size_t>(output.row_step) * output.height) {
    throw std::logic_error("generated PointCloud2 data length is inconsistent");
  }

  return result;
}

}  // namespace kcity_lidar_point_type_bridge
