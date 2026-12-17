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

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "kcity_autoware_tf_relay/tf_relay_core.hpp"

namespace kcity_autoware_tf_relay
{
namespace
{

geometry_msgs::msg::TransformStamped make_transform(
  const std::string & parent, const std::string & child)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = parent;
  transform.header.stamp.sec = 123;
  transform.header.stamp.nanosec = 456U;
  transform.child_frame_id = child;
  transform.transform.translation.x = 1.0;
  transform.transform.translation.y = 2.0;
  transform.transform.translation.z = 3.0;
  transform.transform.rotation.w = 1.0;
  return transform;
}

std::size_t rejected(const FilterResult & result, const RejectionReason reason)
{
  return result.statistics.rejected.at(static_cast<std::size_t>(reason));
}

TEST(TfRelayCore, NormalizesOnlyOneOptionalLeadingSlash)
{
  ASSERT_TRUE(normalize_frame_id("map"));
  EXPECT_EQ(*normalize_frame_id("map"), "map");
  ASSERT_TRUE(normalize_frame_id("/base_link"));
  EXPECT_EQ(*normalize_frame_id("/base_link"), "base_link");
  EXPECT_FALSE(normalize_frame_id(""));
  EXPECT_FALSE(normalize_frame_id("/"));
  EXPECT_FALSE(normalize_frame_id("//map"));
}

TEST(TfRelayCore, AllowsOnlyMapToBaseLinkAndPreservesTransformValues)
{
  tf2_msgs::msg::TFMessage input;
  input.transforms.push_back(make_transform("/map", "/base_link"));
  input.transforms.push_back(make_transform("base_link", "map"));
  input.transforms.push_back(make_transform("map", "camera_link"));

  const auto result = filter_tf_message(input);

  ASSERT_EQ(result.message.transforms.size(), 1U);
  EXPECT_EQ(result.statistics.accepted, 1U);
  EXPECT_EQ(result.statistics.rejected_total(), 2U);
  EXPECT_EQ(rejected(result, RejectionReason::NotAllowlisted), 2U);
  const auto & output = result.message.transforms.front();
  EXPECT_EQ(output.header.frame_id, "map");
  EXPECT_EQ(output.child_frame_id, "base_link");
  EXPECT_EQ(output.header.stamp.sec, 123);
  EXPECT_EQ(output.header.stamp.nanosec, 456U);
  EXPECT_DOUBLE_EQ(output.transform.translation.x, 1.0);
  EXPECT_DOUBLE_EQ(output.transform.translation.y, 2.0);
  EXPECT_DOUBLE_EQ(output.transform.translation.z, 3.0);
  EXPECT_DOUBLE_EQ(output.transform.rotation.w, 1.0);
}

TEST(TfRelayCore, ObservedMoraiMessagePassesOnlyCanonicalVehiclePose)
{
  auto vehicle_pose = make_transform("/map", "/base_link");
  // The capture notes did not include a concrete stamp, so use a non-zero sentinel to
  // verify that the relay preserves the incoming timestamp exactly.
  vehicle_pose.header.stamp.sec = 1790000000;
  vehicle_pose.header.stamp.nanosec = 123456789U;
  vehicle_pose.transform.translation.x = 201.5836639404297;
  vehicle_pose.transform.translation.y = 1165.1138916015625;
  vehicle_pose.transform.translation.z = -0.7221474051475525;
  vehicle_pose.transform.rotation.x = -0.0012486083433032036;
  vehicle_pose.transform.rotation.y = 0.007386812008917332;
  vehicle_pose.transform.rotation.z = -0.585776150226593;
  vehicle_pose.transform.rotation.w = 0.8104382157325745;

  auto camera_mount = make_transform("/base_link", "Camera-1");
  camera_mount.header.stamp = vehicle_pose.header.stamp;
  camera_mount.transform.translation.x = 3.5899999141693115;
  camera_mount.transform.translation.y = 0.0;
  camera_mount.transform.translation.z = 0.6299999952316284;

  auto reverse_transform = make_transform("/base_link", "/map");
  reverse_transform.header.stamp = vehicle_pose.header.stamp;
  reverse_transform.transform.translation.x = 2.5799999237060547;
  reverse_transform.transform.translation.y = 0.0;
  reverse_transform.transform.translation.z = 1.590000033378601;

  tf2_msgs::msg::TFMessage observed_morai_message;
  observed_morai_message.transforms = {
    vehicle_pose, camera_mount, reverse_transform};

  const auto & observed_rotation = vehicle_pose.transform.rotation;
  const double observed_quaternion_norm = std::hypot(
    std::hypot(observed_rotation.x, observed_rotation.y),
    std::hypot(observed_rotation.z, observed_rotation.w));
  EXPECT_NEAR(observed_quaternion_norm, 1.0, 1.0e-6);

  const auto result = filter_tf_message(observed_morai_message);

  ASSERT_EQ(result.message.transforms.size(), 1U);
  EXPECT_EQ(result.statistics.accepted, 1U);
  EXPECT_EQ(result.statistics.rejected_total(), 2U);
  EXPECT_EQ(rejected(result, RejectionReason::NotAllowlisted), 2U);

  const auto & output = result.message.transforms.front();
  EXPECT_EQ(output.header.frame_id, "map");
  EXPECT_EQ(output.child_frame_id, "base_link");
  EXPECT_EQ(output.header.stamp.sec, vehicle_pose.header.stamp.sec);
  EXPECT_EQ(output.header.stamp.nanosec, vehicle_pose.header.stamp.nanosec);
  EXPECT_DOUBLE_EQ(output.transform.translation.x, vehicle_pose.transform.translation.x);
  EXPECT_DOUBLE_EQ(output.transform.translation.y, vehicle_pose.transform.translation.y);
  EXPECT_DOUBLE_EQ(output.transform.translation.z, vehicle_pose.transform.translation.z);
  EXPECT_DOUBLE_EQ(output.transform.rotation.x, vehicle_pose.transform.rotation.x);
  EXPECT_DOUBLE_EQ(output.transform.rotation.y, vehicle_pose.transform.rotation.y);
  EXPECT_DOUBLE_EQ(output.transform.rotation.z, vehicle_pose.transform.rotation.z);
  EXPECT_DOUBLE_EQ(output.transform.rotation.w, vehicle_pose.transform.rotation.w);
}

TEST(TfRelayCore, RejectsMalformedFramesAndSelfTransforms)
{
  tf2_msgs::msg::TFMessage input;
  input.transforms.push_back(make_transform("", "base_link"));
  input.transforms.push_back(make_transform("//map", "/base_link"));
  input.transforms.push_back(make_transform("/map", "map"));

  const auto result = filter_tf_message(input);

  EXPECT_TRUE(result.message.transforms.empty());
  EXPECT_EQ(rejected(result, RejectionReason::MalformedFrame), 2U);
  EXPECT_EQ(rejected(result, RejectionReason::SelfTransform), 1U);
}

TEST(TfRelayCore, RejectsNonFiniteTranslationAndQuaternion)
{
  auto nan_translation = make_transform("map", "base_link");
  nan_translation.transform.translation.x = std::numeric_limits<double>::quiet_NaN();
  auto infinite_translation = make_transform("map", "base_link");
  infinite_translation.transform.translation.z = std::numeric_limits<double>::infinity();
  auto nan_quaternion = make_transform("map", "base_link");
  nan_quaternion.transform.rotation.y = std::numeric_limits<double>::quiet_NaN();

  tf2_msgs::msg::TFMessage input;
  input.transforms = {nan_translation, infinite_translation, nan_quaternion};
  const auto result = filter_tf_message(input);

  EXPECT_TRUE(result.message.transforms.empty());
  EXPECT_EQ(rejected(result, RejectionReason::NonFiniteTranslation), 2U);
  EXPECT_EQ(rejected(result, RejectionReason::NonFiniteQuaternion), 1U);
}

TEST(TfRelayCore, RejectsZeroAndNonUnitQuaternions)
{
  auto zero = make_transform("map", "base_link");
  zero.transform.rotation.w = 0.0;
  auto non_unit = make_transform("map", "base_link");
  non_unit.transform.rotation.w = 2.0;
  auto near_unit = make_transform("map", "base_link");
  near_unit.transform.rotation.w = 1.0005;

  tf2_msgs::msg::TFMessage input;
  input.transforms = {zero, non_unit, near_unit};
  const auto result = filter_tf_message(input, 1.0e-3);

  ASSERT_EQ(result.message.transforms.size(), 1U);
  EXPECT_EQ(rejected(result, RejectionReason::InvalidQuaternionNorm), 2U);
  EXPECT_DOUBLE_EQ(result.message.transforms.front().transform.rotation.w, 1.0005);
}

TEST(TfRelayCore, RejectsInvalidQuaternionTolerance)
{
  tf2_msgs::msg::TFMessage input;
  EXPECT_THROW(filter_tf_message(input, -1.0), std::invalid_argument);
  EXPECT_THROW(filter_tf_message(input, 1.0), std::invalid_argument);
  EXPECT_THROW(
    filter_tf_message(input, std::numeric_limits<double>::quiet_NaN()),
    std::invalid_argument);
}

TEST(TfRelayCore, TopicContractPreventsRawTfOutputAndFeedback)
{
  EXPECT_NO_THROW(validate_relay_topics("/tf", "/kcity/autoware/tf"));
  EXPECT_THROW(validate_relay_topics("/tf", "/tf"), std::invalid_argument);
  EXPECT_THROW(validate_relay_topics("/source", "/tf"), std::invalid_argument);
  EXPECT_THROW(validate_relay_topics("/source", "/tf_static"), std::invalid_argument);
  EXPECT_THROW(validate_relay_topics("", "/kcity/autoware/tf"), std::invalid_argument);
}

TEST(FreshnessMonitor, TransitionsFromStartingToErrorWithoutValidTransform)
{
  const FreshnessMonitor::TimePoint start{};
  FreshnessMonitor monitor(std::chrono::seconds(1), std::chrono::seconds(2), start);

  EXPECT_EQ(monitor.health(start), RelayHealth::Starting);
  EXPECT_EQ(monitor.health(start + std::chrono::seconds(2)), RelayHealth::Starting);
  EXPECT_EQ(monitor.health(start + std::chrono::milliseconds(2001)), RelayHealth::Error);
}

TEST(FreshnessMonitor, ReportsOkThenErrorAndRecovers)
{
  const FreshnessMonitor::TimePoint start{};
  FreshnessMonitor monitor(std::chrono::seconds(1), std::chrono::seconds(2), start);
  monitor.record_valid_transform(start + std::chrono::milliseconds(500));

  EXPECT_EQ(monitor.health(start + std::chrono::milliseconds(1500)), RelayHealth::Ok);
  EXPECT_EQ(monitor.health(start + std::chrono::milliseconds(1501)), RelayHealth::Error);
  EXPECT_NEAR(monitor.age_seconds(start + std::chrono::milliseconds(1501)), 1.001, 1.0e-9);

  monitor.record_valid_transform(start + std::chrono::seconds(2));
  EXPECT_EQ(monitor.health(start + std::chrono::seconds(2)), RelayHealth::Ok);
}

TEST(FreshnessMonitor, RejectsInvalidDurations)
{
  const FreshnessMonitor::TimePoint start{};
  EXPECT_THROW(
    FreshnessMonitor(std::chrono::seconds(0), std::chrono::seconds(1), start),
    std::invalid_argument);
  EXPECT_THROW(
    FreshnessMonitor(std::chrono::seconds(1), std::chrono::seconds(-1), start),
    std::invalid_argument);
}

}  // namespace
}  // namespace kcity_autoware_tf_relay
