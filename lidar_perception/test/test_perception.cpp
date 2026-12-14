// SPDX-License-Identifier: Apache-2.0
#include "perception.hpp"

#include <limits>
#include <vector>

#include <gtest/gtest.h>

TEST(Perception, PartitionsRoiAndFindsNearestPoint)
{
  const std::vector<kcity::Point> points{
    {4.0, 0, 0}, {5.0, 0, 0}, {6.0, 0, 0},
    {8.0, 0, 0.55}, {8.1, 0.1, 0.6}, {8.2, 0.1, 0.55}, {8.3, 0.1, 0.58},
    {20, -1, 0.7}, {20.1, -1.1, 0.6}, {20.2, -1.2, 0.8}, {20.3, -1.3, 0.9},
    {4.0, -5.0, 1}, {2.58, 0, 1.59}, {46.0, 0, 1}, {5.0, 9.0, 1},
    {std::numeric_limits<double>::quiet_NaN(), 0, 0}};
  const auto result = kcity::detect(points, {});
  EXPECT_EQ(result.roi.size(), 12U);
  EXPECT_EQ(result.ground, (std::vector<std::size_t>{0, 1, 2}));
  EXPECT_EQ(result.non_ground.size(), 9U);
  ASSERT_EQ(result.clusters.size(), 2U);
  EXPECT_EQ(result.clusters[0].count, 4U);
  EXPECT_EQ(result.clusters[0].nearest, points[3]);
  EXPECT_DOUBLE_EQ(result.clusters[0].distance, 8.0);
  EXPECT_EQ(result.clusters[0].min, points[3]);
  EXPECT_EQ(result.clusters[0].max, (kcity::Point{8.3, 0.1, 0.6}));
  EXPECT_GT(result.clusters[1].distance, 20);
}

TEST(Perception, TracksGradualGradeAndDoesNotUseObstacleAsAnchor)
{
  const std::vector<kcity::Point> points{
    {4.0, 0, 0.04}, {4.5, 0, 0.12}, {4.5, 0, 0.80}, {5.0, 0, 0.22},
    {5.5, 0, 0.31}, {12.0, 0, 0.8}, {15.0, 0, 0.0}};
  const auto result = kcity::detect(points, {});
  EXPECT_EQ(result.ground, (std::vector<std::size_t>{0, 1, 3, 4, 6}));
  EXPECT_EQ(result.non_ground, (std::vector<std::size_t>{2, 5}));
  EXPECT_TRUE(result.clusters.empty());
}

TEST(Perception, KeepsBoundaryPointsAndHandlesEmptyInput)
{
  const auto result = kcity::detect({{3.8, -8.0, -0.8}, {45.0, 8.0, 3.5}}, {});
  EXPECT_EQ(result.roi.size(), 2U);
  EXPECT_TRUE(kcity::detect({}, {}).clusters.empty());
}

TEST(Perception, RejectsInvalidParameters)
{
  kcity::Config config;
  EXPECT_NO_THROW(kcity::validate(config));
  config.roi_min[1] = config.roi_max[1];
  EXPECT_THROW(kcity::validate(config), std::invalid_argument);
  config = {};
  config.voxel_size = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(kcity::validate(config), std::invalid_argument);
  config = {};
  config.min_cluster_points = 0;
  EXPECT_THROW(kcity::validate(config), std::invalid_argument);
}
