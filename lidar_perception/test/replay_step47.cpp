// SPDX-License-Identifier: Apache-2.0
#include "perception.hpp"
#include <algorithm>
#include <cstdint>
#include <iostream>
#include <vector>

int main()
{
  kcity::Config config;
  std::uint32_t n;
  while (std::cin.read(reinterpret_cast<char *>(&n), sizeof(n))) {
    std::vector<kcity::Point> points;
    for (std::uint32_t i = 0; i < n; ++i) {
      float p[4];
      if (!std::cin.read(reinterpret_cast<char *>(p), sizeof(p))) {return 2;}
      points.push_back({p[0], p[1], p[2]});
    }
    auto roi = [](const auto & p) {
      return p[0] > 19.3 && p[0] < 20.7 && p[1] > -.7 && p[1] < .7;
    };
    const auto result = kcity::detect(points, config);
    const auto kept = std::count_if(result.non_ground.begin(), result.non_ground.end(), [&](auto i) {
      return roi(points[i]);
    });
    const auto clusters = std::count_if(result.clusters.begin(), result.clusters.end(),
      [&](const auto & cluster) {return roi(cluster.nearest);});
    std::cout << kept << ' ' << clusters << ' ' << result.clusters.size() << std::endl;
  }
}
