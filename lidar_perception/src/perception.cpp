// SPDX-License-Identifier: Apache-2.0
#include "perception.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace kcity
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
using Cell = std::array<int, 3>;

struct RayPoint
{
  double range;
  std::size_t index;
};

struct Voxel
{
  std::vector<std::size_t> indices;
  bool visited{false};
};

bool in_roi(const Point & point, const Config & c)
{
  for (std::size_t axis = 0; axis < point.size(); ++axis) {
    if (!(point[axis] >= c.roi_min[axis] && point[axis] <= c.roi_max[axis])) {
      return false;
    }
  }
  return true;
}

std::vector<Cluster> cluster(
  const std::vector<Point> & points, const std::vector<std::size_t> & indices, const Config & c)
{
  std::map<Cell, Voxel> voxels;
  for (const auto index : indices) {
    const auto & p = points[index];
    const Cell cell{static_cast<int>(std::floor(p[0] / c.voxel_size)),
      static_cast<int>(std::floor(p[1] / c.voxel_size)),
      static_cast<int>(std::floor(p[2] / c.voxel_size))};
    voxels[cell].indices.push_back(index);
  }

  std::vector<Cluster> clusters;
  std::vector<decltype(voxels)::iterator> queue;
  for (auto seed = voxels.begin(); seed != voxels.end(); ++seed) {
    if (seed->second.visited) {
      continue;
    }
    const auto & first = points[seed->second.indices.front()];
    Cluster component{first, first, first, std::numeric_limits<double>::infinity(), 0};
    queue.clear();
    queue.push_back(seed);
    seed->second.visited = true;
    for (std::size_t cursor = 0; cursor < queue.size(); ++cursor) {
      const auto & [cell, voxel] = *queue[cursor];
      for (const auto index : voxel.indices) {
        const auto & p = points[index];
        for (std::size_t axis = 0; axis < p.size(); ++axis) {
          component.min[axis] = std::min(component.min[axis], p[axis]);
          component.max[axis] = std::max(component.max[axis], p[axis]);
        }
        const auto distance = std::hypot(p[0], p[1]);
        if (std::pair{distance, p} < std::pair{component.distance, component.nearest}) {
          component.distance = distance;
          component.nearest = p;
        }
        ++component.count;
      }
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            auto neighbor = voxels.find({cell[0] + dx, cell[1] + dy, cell[2] + dz});
            if (neighbor != voxels.end() && !neighbor->second.visited) {
              neighbor->second.visited = true;
              queue.push_back(neighbor);
            }
          }
        }
      }
    }
    if (component.count >= c.min_cluster_points) {
      clusters.push_back(component);
    }
  }
  std::stable_sort(clusters.begin(), clusters.end(), [](const auto & a, const auto & b) {
    return a.distance < b.distance;
  });
  return clusters;
}
}  // namespace

void validate(const Config & c)
{
  const auto bounded = [](double value) {return std::isfinite(value) && std::abs(value) <= 10000;};
  for (std::size_t axis = 0; axis < c.roi_min.size(); ++axis) {
    if (!bounded(c.roi_min[axis]) || !bounded(c.roi_max[axis]) ||
      !bounded(c.lidar_origin[axis]) || c.roi_min[axis] >= c.roi_max[axis])
    {
      throw std::invalid_argument("invalid ROI bounds or lidar origin");
    }
  }
  if (!bounded(c.ground_z) || !(c.global_slope_deg >= 0 && c.global_slope_deg < 45) ||
    !(c.local_slope_deg >= 0 && c.local_slope_deg < 45) ||
    !(c.radial_bin_deg >= 0.1 && c.radial_bin_deg <= 45) ||
    !(c.ground_tolerance > 0 && c.ground_tolerance <= 2) ||
    !(c.ground_anchor_gap > 0 && c.ground_anchor_gap <= 20) ||
    !(c.voxel_size >= 0.02 && c.voxel_size <= 10) || c.min_cluster_points == 0)
  {
    throw std::invalid_argument("invalid ground segmentation or clustering parameters");
  }
}

Result detect(const std::vector<Point> & points, const Config & c)
{
  Result result;
  const auto bin_count = static_cast<std::size_t>(std::ceil(360.0 / c.radial_bin_deg));
  const auto global_slope = std::tan(c.global_slope_deg * kPi / 180.0);
  const auto local_slope = std::tan(c.local_slope_deg * kPi / 180.0);
  std::vector<std::vector<RayPoint>> rays(bin_count);
  std::vector<bool> ground(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    if (in_roi(p, c)) {
      result.roi.push_back(i);
      const auto x = p[0] - c.lidar_origin[0];
      const auto y = p[1] - c.lidar_origin[1];
      const auto angle_deg = std::atan2(y, x) * 180.0 / kPi + 180.0;
      const auto bin = static_cast<std::size_t>(angle_deg / c.radial_bin_deg) % bin_count;
      rays[bin].push_back({std::hypot(x, y), i});
    }
  }

  for (auto & ray : rays) {
    std::sort(ray.begin(), ray.end(), [&points](const auto & a, const auto & b) {
      return std::pair{a.range, points[a.index][2]} < std::pair{b.range, points[b.index][2]};
    });
    double anchor_range = -std::numeric_limits<double>::infinity();
    double anchor_z = c.ground_z;
    for (const auto & sample : ray) {
      const auto z = points[sample.index][2];
      const auto gap = sample.range - anchor_range;
      const auto limit = c.ground_tolerance + global_slope * sample.range;
      const bool adjacent = gap <= c.ground_anchor_gap;
      const auto expected_z = adjacent ? anchor_z : c.ground_z;
      const auto local_limit = c.ground_tolerance + (adjacent ? local_slope * gap : 0.0);
      if (std::abs(z - c.ground_z) <= limit && std::abs(z - expected_z) <= local_limit) {
        ground[sample.index] = true;
        // Keep the lowest accepted return as the anchor at identical range.
        if (sample.range > anchor_range) {
          anchor_range = sample.range;
          anchor_z = z;
        }
      }
    }
  }
  for (const auto index : result.roi) {
    (ground[index] ? result.ground : result.non_ground).push_back(index);
  }
  result.clusters = cluster(points, result.non_ground, c);
  return result;
}
}  // namespace kcity
