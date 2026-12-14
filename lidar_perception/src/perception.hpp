// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace kcity
{
using Point = std::array<double, 3>;

struct Config
{
  Point roi_min{3.8, -8.0, -0.8};
  Point roi_max{45.0, 8.0, 3.5};
  Point lidar_origin{2.58, 0.0, 1.59};
  double ground_z{0.0};
  double global_slope_deg{10.0};
  double local_slope_deg{13.0};
  double radial_bin_deg{1.0};
  double ground_tolerance{0.13};
  double ground_anchor_gap{1.0};
  double voxel_size{0.36};
  std::size_t min_cluster_points{4};
};

struct Cluster
{
  Point min;
  Point max;
  Point nearest;
  double distance;
  std::size_t count;
};

struct Result
{
  std::vector<std::size_t> roi;
  std::vector<std::size_t> ground;
  std::vector<std::size_t> non_ground;
  std::vector<Cluster> clusters;
};

void validate(const Config & config);
Result detect(const std::vector<Point> & points, const Config & config);
}  // namespace kcity
