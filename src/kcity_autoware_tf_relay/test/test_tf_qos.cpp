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

#include <rclcpp/qos.hpp>
#include <tf2_ros/qos.hpp>

namespace kcity_autoware_tf_relay
{
namespace
{

void expect_dynamic_tf_qos(const rclcpp::QoS & qos)
{
  EXPECT_EQ(qos.history(), rclcpp::HistoryPolicy::KeepLast);
  EXPECT_EQ(qos.depth(), 100U);
  EXPECT_EQ(qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(qos.durability(), rclcpp::DurabilityPolicy::Volatile);
}

TEST(TfQos, DynamicListenerAndBroadcasterMatchInstalledHumbleDefaults)
{
  expect_dynamic_tf_qos(tf2_ros::DynamicListenerQoS());
  expect_dynamic_tf_qos(tf2_ros::DynamicBroadcasterQoS());
}

TEST(TfQos, ObservedMoraiReliableVolatilePublisherHasNoIncompatibleRelayPolicy)
{
  const auto morai_publisher_qos =
    rclcpp::QoS(rclcpp::KeepLast(10U)).reliable().durability_volatile();
  const tf2_ros::DynamicListenerQoS relay_subscription_qos;

  EXPECT_EQ(morai_publisher_qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(morai_publisher_qos.durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_EQ(relay_subscription_qos.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(relay_subscription_qos.durability(), rclcpp::DurabilityPolicy::Volatile);

  const auto compatibility = rclcpp::qos_check_compatible(
    morai_publisher_qos, relay_subscription_qos);

  EXPECT_NE(compatibility.compatibility, rclcpp::QoSCompatibility::Error)
    << compatibility.reason;
}

TEST(TfQos, StaticListenerAndBroadcasterAreTransientLocal)
{
  const tf2_ros::StaticListenerQoS listener;
  const tf2_ros::StaticBroadcasterQoS broadcaster;

  EXPECT_EQ(listener.history(), rclcpp::HistoryPolicy::KeepLast);
  EXPECT_EQ(listener.depth(), 100U);
  EXPECT_EQ(listener.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(listener.durability(), rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(broadcaster.history(), rclcpp::HistoryPolicy::KeepLast);
  EXPECT_EQ(broadcaster.depth(), 1U);
  EXPECT_EQ(broadcaster.reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(broadcaster.durability(), rclcpp::DurabilityPolicy::TransientLocal);
}

}  // namespace
}  // namespace kcity_autoware_tf_relay
