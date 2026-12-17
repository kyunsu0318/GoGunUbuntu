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

#include "kcity_autoware_tf_relay/tf_relay_core.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace kcity_autoware_tf_relay
{
namespace
{

std::size_t reason_index(const RejectionReason reason)
{
  return static_cast<std::size_t>(reason);
}

void reject(FilterStatistics & statistics, const RejectionReason reason)
{
  ++statistics.rejected.at(reason_index(reason));
}

bool finite_translation(const geometry_msgs::msg::Vector3 & translation)
{
  return std::isfinite(translation.x) && std::isfinite(translation.y) &&
         std::isfinite(translation.z);
}

bool finite_quaternion(const geometry_msgs::msg::Quaternion & rotation)
{
  return std::isfinite(rotation.x) && std::isfinite(rotation.y) &&
         std::isfinite(rotation.z) && std::isfinite(rotation.w);
}

bool unit_quaternion(
  const geometry_msgs::msg::Quaternion & rotation, const double tolerance)
{
  const double norm = std::hypot(
    std::hypot(rotation.x, rotation.y),
    std::hypot(rotation.z, rotation.w));
  return std::isfinite(norm) && norm > 0.0 && std::abs(norm - 1.0) <= tolerance;
}

}  // namespace

std::size_t FilterStatistics::rejected_total() const
{
  return std::accumulate(rejected.begin(), rejected.end(), std::size_t{0U});
}

std::optional<std::string> normalize_frame_id(const std::string & frame_id)
{
  if (frame_id.empty()) {
    return std::nullopt;
  }

  std::string normalized = frame_id;
  if (normalized.front() == '/') {
    normalized.erase(0U, 1U);
  }
  if (normalized.empty() || normalized.front() == '/') {
    return std::nullopt;
  }
  return normalized;
}

FilterResult filter_tf_message(
  const tf2_msgs::msg::TFMessage & input, const double quaternion_norm_tolerance)
{
  if (!std::isfinite(quaternion_norm_tolerance) || quaternion_norm_tolerance < 0.0 ||
    quaternion_norm_tolerance >= 1.0)
  {
    throw std::invalid_argument("quaternion norm tolerance must be finite and in [0, 1)");
  }

  FilterResult result;
  result.message.transforms.reserve(input.transforms.size());

  for (const auto & transform : input.transforms) {
    const auto parent = normalize_frame_id(transform.header.frame_id);
    const auto child = normalize_frame_id(transform.child_frame_id);
    if (!parent || !child) {
      reject(result.statistics, RejectionReason::MalformedFrame);
      continue;
    }
    if (*parent == *child) {
      reject(result.statistics, RejectionReason::SelfTransform);
      continue;
    }
    if (*parent != "map" || *child != "base_link") {
      reject(result.statistics, RejectionReason::NotAllowlisted);
      continue;
    }
    if (!finite_translation(transform.transform.translation)) {
      reject(result.statistics, RejectionReason::NonFiniteTranslation);
      continue;
    }
    if (!finite_quaternion(transform.transform.rotation)) {
      reject(result.statistics, RejectionReason::NonFiniteQuaternion);
      continue;
    }
    if (!unit_quaternion(transform.transform.rotation, quaternion_norm_tolerance)) {
      reject(result.statistics, RejectionReason::InvalidQuaternionNorm);
      continue;
    }

    auto normalized = transform;
    normalized.header.frame_id = *parent;
    normalized.child_frame_id = *child;
    result.message.transforms.push_back(std::move(normalized));
    ++result.statistics.accepted;
  }

  return result;
}

void validate_relay_topics(
  const std::string & resolved_input_topic, const std::string & resolved_output_topic)
{
  if (resolved_input_topic.empty() || resolved_output_topic.empty()) {
    throw std::invalid_argument("relay topic names must not be empty");
  }
  if (resolved_output_topic == "/tf" || resolved_output_topic == "/tf_static") {
    throw std::invalid_argument("relay output must never target raw /tf or /tf_static");
  }
  if (resolved_input_topic == resolved_output_topic) {
    throw std::invalid_argument("relay input and output resolve to the same topic");
  }
}

const char * rejection_reason_name(const RejectionReason reason)
{
  switch (reason) {
    case RejectionReason::MalformedFrame:
      return "malformed_frame";
    case RejectionReason::SelfTransform:
      return "self_transform";
    case RejectionReason::NotAllowlisted:
      return "not_allowlisted";
    case RejectionReason::NonFiniteTranslation:
      return "non_finite_translation";
    case RejectionReason::NonFiniteQuaternion:
      return "non_finite_quaternion";
    case RejectionReason::InvalidQuaternionNorm:
      return "invalid_quaternion_norm";
    case RejectionReason::Count:
      break;
  }
  return "unknown";
}

FreshnessMonitor::FreshnessMonitor(
  const std::chrono::duration<double> timeout,
  const std::chrono::duration<double> startup_grace_period,
  const TimePoint start_time)
: timeout_(timeout),
  startup_grace_period_(startup_grace_period),
  start_time_(start_time)
{
  if (!std::isfinite(timeout_.count()) || timeout_.count() <= 0.0) {
    throw std::invalid_argument("valid transform timeout must be finite and positive");
  }
  if (!std::isfinite(startup_grace_period_.count()) || startup_grace_period_.count() < 0.0) {
    throw std::invalid_argument("startup grace period must be finite and non-negative");
  }
}

void FreshnessMonitor::record_valid_transform(const TimePoint now)
{
  last_valid_transform_ = now;
}

RelayHealth FreshnessMonitor::health(const TimePoint now) const
{
  if (last_valid_transform_) {
    return now - *last_valid_transform_ <= timeout_ ? RelayHealth::Ok : RelayHealth::Error;
  }
  return now - start_time_ <= startup_grace_period_ ? RelayHealth::Starting : RelayHealth::Error;
}

double FreshnessMonitor::age_seconds(const TimePoint now) const
{
  const TimePoint reference = last_valid_transform_.value_or(start_time_);
  return std::max(0.0, std::chrono::duration<double>(now - reference).count());
}

}  // namespace kcity_autoware_tf_relay
