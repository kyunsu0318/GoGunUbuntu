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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_field.hpp>

#include "kcity_lidar_point_type_bridge/pointcloud_converter.hpp"

namespace kcity_lidar_point_type_bridge
{
namespace
{

struct RawPoint
{
  float x;
  float y;
  float z;
  float intensity;
};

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

sensor_msgs::msg::PointCloud2 make_input(
  const std::vector<RawPoint> & points, const std::uint32_t row_padding = 0U)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "porter_lidar";
  cloud.header.stamp.sec = 123;
  cloud.header.stamp.nanosec = 456U;
  cloud.height = 1U;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.fields = {
    make_field("x", 0U, sensor_msgs::msg::PointField::FLOAT32),
    make_field("y", 4U, sensor_msgs::msg::PointField::FLOAT32),
    make_field("z", 8U, sensor_msgs::msg::PointField::FLOAT32),
    make_field("intensity", 12U, sensor_msgs::msg::PointField::FLOAT32),
  };
  cloud.is_bigendian = false;
  cloud.point_step = 16U;
  cloud.row_step = cloud.width * cloud.point_step + row_padding;
  cloud.data.assign(cloud.row_step, 0U);
  cloud.is_dense = false;

  for (std::size_t index = 0U; index < points.size(); ++index) {
    std::memcpy(cloud.data.data() + index * 16U, &points[index], 16U);
  }
  return cloud;
}

float read_float(const std::vector<std::uint8_t> & data, const std::size_t offset)
{
  float value = 0.0F;
  std::memcpy(&value, data.data() + offset, sizeof(value));
  return value;
}

CoordinateTransformConfig make_verified_transform()
{
  CoordinateTransformConfig transform;
  transform.enabled = true;
  transform.extrinsics_verified = true;
  transform.expected_input_frame = "/map";
  transform.source_coordinates_frame = "morai_lidar";
  transform.output_frame = "base_link";
  transform.translation_x = 2.58;
  transform.translation_y = 0.0;
  transform.translation_z = 1.59;
  transform.rotation_x = 0.0;
  transform.rotation_y = 0.0;
  transform.rotation_z = 0.0;
  transform.rotation_w = 1.0;
  return transform;
}

TEST(PointcloudConverter, ProducesExactPointXyzircLayoutAndPreservesHeader)
{
  const auto input = make_input({{1.0F, 2.0F, 3.0F, 0.0F}, {4.0F, 5.0F, 6.0F, 255.0F}});

  const auto result = convert_xyzi_to_xyzirc(input, ConversionConfig{});
  const auto & output = result.cloud;

  EXPECT_EQ(output.header.frame_id, input.header.frame_id);
  EXPECT_EQ(output.header.stamp.sec, input.header.stamp.sec);
  EXPECT_EQ(output.header.stamp.nanosec, input.header.stamp.nanosec);
  EXPECT_EQ(output.height, 1U);
  EXPECT_EQ(output.width, 2U);
  ASSERT_EQ(output.fields.size(), 6U);

  const std::vector<std::string> names = {
    "x", "y", "z", "intensity", "return_type", "channel"};
  const std::vector<std::uint32_t> offsets = {0U, 4U, 8U, 12U, 13U, 14U};
  const std::vector<std::uint8_t> datatypes = {
    sensor_msgs::msg::PointField::FLOAT32, sensor_msgs::msg::PointField::FLOAT32,
    sensor_msgs::msg::PointField::FLOAT32, sensor_msgs::msg::PointField::UINT8,
    sensor_msgs::msg::PointField::UINT8, sensor_msgs::msg::PointField::UINT16};
  for (std::size_t index = 0U; index < output.fields.size(); ++index) {
    EXPECT_EQ(output.fields[index].name, names[index]);
    EXPECT_EQ(output.fields[index].offset, offsets[index]);
    EXPECT_EQ(output.fields[index].datatype, datatypes[index]);
    EXPECT_EQ(output.fields[index].count, 1U);
  }

  EXPECT_FALSE(output.is_bigendian);
  EXPECT_TRUE(output.is_dense);
  EXPECT_EQ(output.point_step, 16U);
  EXPECT_EQ(output.row_step, 32U);
  EXPECT_EQ(output.data.size(), 32U);
  EXPECT_FLOAT_EQ(read_float(output.data, 0U), 1.0F);
  EXPECT_FLOAT_EQ(read_float(output.data, 20U), 5.0F);
  EXPECT_EQ(output.data[12], 0U);
  EXPECT_EQ(output.data[28], 255U);
  EXPECT_EQ(output.data[13], kUnknownReturnType);
  EXPECT_EQ(output.data[14], 0xFFU);
  EXPECT_EQ(output.data[15], 0xFFU);
}

TEST(PointcloudConverter, TransformsCoordinatesBeforeChangingFrameIdAndPreservesFormat)
{
  auto input = make_input({{1.0F, -2.0F, 0.5F, 127.0F}});
  input.header.frame_id = "/map";
  ConversionConfig config;
  config.coordinate_transform = make_verified_transform();

  const auto result = convert_xyzi_to_xyzirc(input, config);
  const auto & output = result.cloud;

  EXPECT_EQ(output.header.frame_id, "base_link");
  EXPECT_EQ(output.header.stamp.sec, input.header.stamp.sec);
  EXPECT_EQ(output.header.stamp.nanosec, input.header.stamp.nanosec);
  EXPECT_NEAR(read_float(output.data, 0U), 3.58F, 1.0e-6F);
  EXPECT_NEAR(read_float(output.data, 4U), -2.0F, 1.0e-6F);
  EXPECT_NEAR(read_float(output.data, 8U), 2.09F, 1.0e-6F);
  EXPECT_EQ(output.data[12], 127U);
  EXPECT_EQ(output.data[13], kUnknownReturnType);
  EXPECT_EQ(output.data[14], 0xFFU);
  EXPECT_EQ(output.data[15], 0xFFU);
  EXPECT_EQ(output.point_step, 16U);
  EXPECT_EQ(output.row_step, 16U);
  EXPECT_EQ(output.data.size(), 16U);
  ASSERT_EQ(output.fields.size(), 6U);
  EXPECT_EQ(output.fields[0].name, "x");
  EXPECT_EQ(output.fields[3].name, "intensity");
  EXPECT_EQ(output.fields[3].datatype, sensor_msgs::msg::PointField::UINT8);
  EXPECT_EQ(output.fields[5].name, "channel");
  EXPECT_EQ(output.fields[5].datatype, sensor_msgs::msg::PointField::UINT16);
}

TEST(PointcloudConverter, AppliesVerifiedQuaternionRotationAndTranslation)
{
  auto input = make_input({{1.0F, 0.0F, 2.0F, 10.0F}});
  input.header.frame_id = "/map";
  ConversionConfig config;
  auto & transform = config.coordinate_transform;
  transform = make_verified_transform();
  transform.translation_x = 1.0;
  transform.translation_y = -2.0;
  transform.translation_z = 0.5;
  const double sine_cosine_45_degrees = std::sqrt(0.5);
  transform.rotation_z = sine_cosine_45_degrees;
  transform.rotation_w = sine_cosine_45_degrees;

  const auto result = convert_xyzi_to_xyzirc(input, config);

  EXPECT_NEAR(read_float(result.cloud.data, 0U), 1.0F, 1.0e-6F);
  EXPECT_NEAR(read_float(result.cloud.data, 4U), -1.0F, 1.0e-6F);
  EXPECT_NEAR(read_float(result.cloud.data, 8U), 2.5F, 1.0e-6F);
  EXPECT_EQ(result.cloud.header.frame_id, "base_link");
}

TEST(PointcloudConverter, RejectsFrameMismatchInsteadOfRelabelingCoordinates)
{
  const auto input = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  ConversionConfig config;
  config.coordinate_transform = make_verified_transform();

  EXPECT_THROW(convert_xyzi_to_xyzirc(input, config), std::invalid_argument);
}

TEST(PointcloudConverter, RejectsUnverifiedOrInvalidExtrinsics)
{
  auto input = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  input.header.frame_id = "/map";
  ConversionConfig config;
  config.coordinate_transform = make_verified_transform();

  config.coordinate_transform.extrinsics_verified = false;
  EXPECT_THROW(convert_xyzi_to_xyzirc(input, config), std::invalid_argument);

  config.coordinate_transform.extrinsics_verified = true;
  config.coordinate_transform.rotation_w = 2.0;
  EXPECT_THROW(convert_xyzi_to_xyzirc(input, config), std::invalid_argument);

  config.coordinate_transform = make_verified_transform();
  config.coordinate_transform.output_frame = "/base_link";
  EXPECT_THROW(convert_xyzi_to_xyzirc(input, config), std::invalid_argument);
}

TEST(PointcloudConverter, DropsCoordinatesThatOverflowFloatAfterTransform)
{
  auto input = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  input.header.frame_id = "/map";
  ConversionConfig config;
  config.coordinate_transform = make_verified_transform();
  config.coordinate_transform.translation_x = std::numeric_limits<double>::max();

  const auto result = convert_xyzi_to_xyzirc(input, config);

  EXPECT_EQ(result.statistics.input_points, 1U);
  EXPECT_EQ(result.statistics.output_points, 0U);
  EXPECT_EQ(result.statistics.dropped_transformed_coordinates, 1U);
  EXPECT_EQ(result.cloud.header.frame_id, "base_link");
  EXPECT_EQ(result.cloud.width, 0U);
  EXPECT_EQ(result.cloud.row_step, 0U);
  EXPECT_TRUE(result.cloud.data.empty());
}

TEST(PointcloudConverter, MapsAndClampsConfiguredIntensityRange)
{
  const auto input = make_input(
    {{1.0F, 0.0F, 0.0F, -1.0F}, {2.0F, 0.0F, 0.0F, 0.5F},
      {3.0F, 0.0F, 0.0F, 2.0F}});
  ConversionConfig config;
  config.input_intensity_min = 0.0;
  config.input_intensity_max = 1.0;
  config.out_of_range_policy = OutOfRangePolicy::Clamp;

  const auto result = convert_xyzi_to_xyzirc(input, config);

  EXPECT_EQ(result.cloud.data[12], 0U);
  EXPECT_EQ(result.cloud.data[28], 128U);
  EXPECT_EQ(result.cloud.data[44], 255U);
  EXPECT_EQ(result.statistics.intensity_below_range, 1U);
  EXPECT_EQ(result.statistics.intensity_above_range, 1U);
  EXPECT_EQ(result.statistics.dropped_out_of_range, 0U);
  EXPECT_DOUBLE_EQ(result.statistics.observed_intensity_min, -1.0);
  EXPECT_DOUBLE_EQ(result.statistics.observed_intensity_max, 2.0);
}

TEST(PointcloudConverter, DropsInvalidAndOutOfRangePoints)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float infinity = std::numeric_limits<float>::infinity();
  const auto input = make_input(
    {{1.0F, 2.0F, 3.0F, 0.2F}, {nan, 2.0F, 3.0F, 0.4F},
      {1.0F, 2.0F, 3.0F, infinity}, {1.0F, 2.0F, 3.0F, 2.0F}});
  ConversionConfig config;
  config.input_intensity_min = 0.0;
  config.input_intensity_max = 1.0;
  config.out_of_range_policy = OutOfRangePolicy::Drop;

  const auto result = convert_xyzi_to_xyzirc(input, config);

  EXPECT_EQ(result.statistics.input_points, 4U);
  EXPECT_EQ(result.statistics.output_points, 1U);
  EXPECT_EQ(result.statistics.dropped_non_finite_coordinates, 1U);
  EXPECT_EQ(result.statistics.dropped_non_finite_intensity, 1U);
  EXPECT_EQ(result.statistics.intensity_above_range, 1U);
  EXPECT_EQ(result.statistics.dropped_out_of_range, 1U);
  EXPECT_EQ(result.cloud.width, 1U);
  EXPECT_EQ(result.cloud.row_step, 16U);
  EXPECT_EQ(result.cloud.data.size(), 16U);
}

TEST(PointcloudConverter, AcceptsInputRowPaddingAndProducesCompactOutput)
{
  const auto input = make_input({{1.0F, 2.0F, 3.0F, 42.0F}}, 8U);

  const auto result = convert_xyzi_to_xyzirc(input, ConversionConfig{});

  EXPECT_EQ(input.row_step, 24U);
  EXPECT_EQ(result.cloud.row_step, 16U);
  EXPECT_EQ(result.cloud.data.size(), 16U);
  EXPECT_FLOAT_EQ(read_float(result.cloud.data, 8U), 3.0F);
}

TEST(PointcloudConverter, RejectsMalformedInputLayouts)
{
  auto wrong_step = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  wrong_step.point_step = 12U;
  EXPECT_THROW(convert_xyzi_to_xyzirc(wrong_step, ConversionConfig{}), std::invalid_argument);

  auto wrong_intensity = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  wrong_intensity.fields[3].datatype = sensor_msgs::msg::PointField::UINT8;
  EXPECT_THROW(convert_xyzi_to_xyzirc(wrong_intensity, ConversionConfig{}), std::invalid_argument);

  auto big_endian = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  big_endian.is_bigendian = true;
  EXPECT_THROW(convert_xyzi_to_xyzirc(big_endian, ConversionConfig{}), std::invalid_argument);

  auto short_data = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  short_data.data.pop_back();
  EXPECT_THROW(convert_xyzi_to_xyzirc(short_data, ConversionConfig{}), std::invalid_argument);
}

TEST(PointcloudConverter, RejectsInvalidConfiguration)
{
  const auto input = make_input({{1.0F, 2.0F, 3.0F, 4.0F}});
  ConversionConfig config;
  config.input_intensity_min = 1.0;
  config.input_intensity_max = 1.0;
  EXPECT_THROW(convert_xyzi_to_xyzirc(input, config), std::invalid_argument);
  EXPECT_THROW(parse_out_of_range_policy("unknown"), std::invalid_argument);
}

}  // namespace
}  // namespace kcity_lidar_point_type_bridge
