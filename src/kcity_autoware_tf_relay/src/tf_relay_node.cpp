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

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

#include "kcity_autoware_tf_relay/tf_relay_core.hpp"

namespace kcity_autoware_tf_relay
{
namespace
{

constexpr char kInputTopic[] = "/tf";
constexpr char kOutputTopic[] = "/kcity/autoware/tf";
constexpr char kDiagnosticsTopic[] = "/diagnostics";

diagnostic_msgs::msg::KeyValue key_value(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue result;
  result.key = key;
  result.value = value;
  return result;
}

}  // namespace

class TfRelayNode : public rclcpp::Node
{
public:
  TfRelayNode()
  : Node("kcity_autoware_tf_relay")
  {
    const double timeout_sec = declare_parameter<double>("valid_transform_timeout_sec", 1.0);
    const double startup_grace_sec = declare_parameter<double>("startup_grace_period_sec", 2.0);
    const double diagnostic_period_sec = declare_parameter<double>("diagnostic_period_sec", 0.5);
    quaternion_norm_tolerance_ =
      declare_parameter<double>("quaternion_norm_tolerance", 1.0e-3);

    if (!std::isfinite(diagnostic_period_sec) || diagnostic_period_sec <= 0.0) {
      throw std::invalid_argument("diagnostic_period_sec must be finite and positive");
    }
    // Validate the filter tolerance before creating any ROS endpoints.
    tf2_msgs::msg::TFMessage empty_message;
    (void)filter_tf_message(empty_message, quaternion_norm_tolerance_);

    const auto input_topic = get_node_base_interface()->resolve_topic_or_service_name(
      kInputTopic, false);
    const auto output_topic = get_node_base_interface()->resolve_topic_or_service_name(
      kOutputTopic, false);
    validate_relay_topics(input_topic, output_topic);

    freshness_monitor_ = std::make_unique<FreshnessMonitor>(
      std::chrono::duration<double>(timeout_sec),
      std::chrono::duration<double>(startup_grace_sec),
      FreshnessMonitor::Clock::now());

    tf_publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(
      kOutputTopic, tf2_ros::DynamicBroadcasterQoS());
    diagnostics_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      kDiagnosticsTopic, rclcpp::QoS(10U));

    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.ignore_local_publications = true;
    tf_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      kInputTopic,
      tf2_ros::DynamicListenerQoS(),
      std::bind(&TfRelayNode::on_tf, this, std::placeholders::_1),
      subscription_options);

    const auto diagnostic_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(diagnostic_period_sec));
    diagnostic_timer_ = create_wall_timer(
      diagnostic_period, std::bind(&TfRelayNode::publish_diagnostics, this));

    RCLCPP_INFO(
      get_logger(),
      "Strict TF relay ready: %s -> %s; only map -> base_link is allowed",
      input_topic.c_str(), output_topic.c_str());
  }

private:
  void on_tf(const tf2_msgs::msg::TFMessage::ConstSharedPtr input)
  {
    const auto result = filter_tf_message(*input, quaternion_norm_tolerance_);
    accepted_count_ += result.statistics.accepted;
    for (std::size_t index = 0U; index < rejected_counts_.size(); ++index) {
      rejected_counts_[index] += result.statistics.rejected[index];
    }

    if (!result.message.transforms.empty()) {
      freshness_monitor_->record_valid_transform(FreshnessMonitor::Clock::now());
      tf_publisher_->publish(result.message);
    }
  }

  void publish_diagnostics()
  {
    const auto now = FreshnessMonitor::Clock::now();
    const RelayHealth health = freshness_monitor_->health(now);

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "kcity_autoware_tf_relay/freshness";
    status.hardware_id = "MORAI /tf";
    switch (health) {
      case RelayHealth::Starting:
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Waiting for the first valid map -> base_link transform";
        break;
      case RelayHealth::Ok:
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "Valid map -> base_link transform is fresh";
        break;
      case RelayHealth::Error:
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "No valid map -> base_link transform within the configured timeout";
        break;
    }

    status.values.push_back(key_value("input_topic", kInputTopic));
    status.values.push_back(key_value("output_topic", kOutputTopic));
    status.values.push_back(
      key_value(
        "last_valid_age_sec",
        std::to_string(freshness_monitor_->age_seconds(now))));
    status.values.push_back(key_value("accepted_total", std::to_string(accepted_count_)));

    std::uint64_t rejected_total = 0U;
    for (std::size_t index = 0U; index < rejected_counts_.size(); ++index) {
      const auto reason = static_cast<RejectionReason>(index);
      rejected_total += rejected_counts_[index];
      status.values.push_back(
        key_value(
          std::string("rejected_") + rejection_reason_name(reason),
          std::to_string(rejected_counts_[index])));
    }
    status.values.push_back(key_value("rejected_total", std::to_string(rejected_total)));

    diagnostic_msgs::msg::DiagnosticArray diagnostics;
    diagnostics.header.stamp = get_clock()->now();
    diagnostics.status.push_back(std::move(status));
    diagnostics_publisher_->publish(diagnostics);

    if (health != last_health_) {
      if (health == RelayHealth::Error) {
        RCLCPP_ERROR(
          get_logger(),
          "TF relay is stale: no valid map -> base_link transform within timeout");
      } else if (last_health_ == RelayHealth::Error) {
        RCLCPP_INFO(get_logger(), "TF relay recovered with a valid map -> base_link transform");
      }
      last_health_ = health;
    }
  }

  double quaternion_norm_tolerance_{1.0e-3};
  std::unique_ptr<FreshnessMonitor> freshness_monitor_;
  RelayHealth last_health_{RelayHealth::Starting};
  std::uint64_t accepted_count_{0U};
  std::array<std::uint64_t, kRejectionReasonCount> rejected_counts_{};
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_subscription_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
};

}  // namespace kcity_autoware_tf_relay

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<kcity_autoware_tf_relay::TfRelayNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("kcity_autoware_tf_relay"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
