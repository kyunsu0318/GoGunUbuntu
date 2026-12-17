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

#ifndef INCLUDE__KCITY_AUTOWARE_TF_RELAY__TF_RELAY_CORE_HPP_
#define INCLUDE__KCITY_AUTOWARE_TF_RELAY__TF_RELAY_CORE_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <optional>
#include <string>

#include <tf2_msgs/msg/tf_message.hpp>

namespace kcity_autoware_tf_relay
{

enum class RejectionReason : std::size_t
{
  MalformedFrame = 0U,
  SelfTransform,
  NotAllowlisted,
  NonFiniteTranslation,
  NonFiniteQuaternion,
  InvalidQuaternionNorm,
  Count
};

constexpr std::size_t kRejectionReasonCount =
  static_cast<std::size_t>(RejectionReason::Count);

struct FilterStatistics
{
  std::size_t accepted{0U};
  std::array<std::size_t, kRejectionReasonCount> rejected{};

  [[nodiscard]] std::size_t rejected_total() const;
};

struct FilterResult
{
  tf2_msgs::msg::TFMessage message;
  FilterStatistics statistics;
};

/// Remove one optional leading slash while rejecting empty or multiply-prefixed frame IDs.
[[nodiscard]] std::optional<std::string> normalize_frame_id(const std::string & frame_id);

/// Return only finite, unit-quaternion map -> base_link transforms with canonical frame IDs.
[[nodiscard]] FilterResult filter_tf_message(
  const tf2_msgs::msg::TFMessage & input,
  double quaternion_norm_tolerance = 1.0e-3);

/// Reject endpoint configurations that can write to raw TF or feed the relay back into itself.
void validate_relay_topics(
  const std::string & resolved_input_topic,
  const std::string & resolved_output_topic);

[[nodiscard]] const char * rejection_reason_name(RejectionReason reason);

enum class RelayHealth
{
  Starting,
  Ok,
  Error
};

class FreshnessMonitor
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  FreshnessMonitor(
    std::chrono::duration<double> timeout,
    std::chrono::duration<double> startup_grace_period,
    TimePoint start_time);

  void record_valid_transform(TimePoint now);
  [[nodiscard]] RelayHealth health(TimePoint now) const;
  [[nodiscard]] double age_seconds(TimePoint now) const;

private:
  std::chrono::duration<double> timeout_;
  std::chrono::duration<double> startup_grace_period_;
  TimePoint start_time_;
  std::optional<TimePoint> last_valid_transform_;
};

}  // namespace kcity_autoware_tf_relay

#endif  // INCLUDE__KCITY_AUTOWARE_TF_RELAY__TF_RELAY_CORE_HPP_
