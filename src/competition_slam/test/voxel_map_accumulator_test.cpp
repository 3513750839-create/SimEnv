#include <gtest/gtest.h>

#include <competition_slam/voxel_map_accumulator.h>

#include <geometry_msgs/Transform.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <algorithm>
#include <vector>

namespace competition_slam {
namespace {

sensor_msgs::PointCloud2 makeCloud(const std::vector<float>& xs) {
  sensor_msgs::PointCloud2 cloud;
  cloud.header.frame_id = "fastlio_odom";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
      sensor_msgs::PointField::FLOAT32, "z", 1,
      sensor_msgs::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::PointField::FLOAT32);
  modifier.resize(xs.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(cloud, "intensity");
  for (std::size_t index = 0; index < xs.size(); ++index, ++x, ++y, ++z,
                   ++intensity) {
    *x = xs[index];
    *y = 0.01F;
    *z = 0.02F;
    *intensity = static_cast<float>(10 + index);
  }
  return cloud;
}

std::vector<float> readXCoordinates(const sensor_msgs::PointCloud2& cloud) {
  std::vector<float> values;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  for (; x != x.end(); ++x) {
    values.push_back(*x);
  }
  std::sort(values.begin(), values.end());
  return values;
}

TEST(VoxelMapAccumulatorTest,
     ConfirmsVoxelOnlyAfterTwoDifferentKeyframes) {
  VoxelMapAccumulator accumulator(0.1, 100, 2);
  geometry_msgs::Transform odom_from_cloud;
  odom_from_cloud.translation.x = 0.2;
  odom_from_cloud.rotation.w = 1.0;

  EXPECT_TRUE(accumulator.addCloud(
      makeCloud({0.01F, 0.01F, 0.01F, 0.01F}),
                                   odom_from_cloud));
  EXPECT_EQ(1U, accumulator.voxelCount());
  EXPECT_EQ(0U, accumulator.confirmedVoxelCount());
  EXPECT_EQ(0U, accumulator.buildCloud(ros::Time(11, 0), "odom").width);

  EXPECT_TRUE(accumulator.addCloud(makeCloud({0.09F}), odom_from_cloud));
  EXPECT_EQ(1U, accumulator.voxelCount());
  EXPECT_EQ(1U, accumulator.confirmedVoxelCount());

  const ros::Time stamp(12, 345);
  const auto map = accumulator.buildCloud(stamp, "odom");
  EXPECT_EQ("odom", map.header.frame_id);
  EXPECT_EQ(stamp, map.header.stamp);
  EXPECT_EQ(1U, map.width);
  const auto xs = readXCoordinates(map);
  ASSERT_EQ(1U, xs.size());
  // Each keyframe contributes one centroid, so a dense scan cannot dominate.
  EXPECT_NEAR(0.25, xs[0], 1e-6);
}

TEST(VoxelMapAccumulatorTest,
     ObservationsFromDifferentVoxelsRemainUnconfirmed) {
  VoxelMapAccumulator accumulator(0.1, 100, 2);
  geometry_msgs::Transform identity;
  identity.rotation.w = 1.0;

  EXPECT_TRUE(accumulator.addCloud(makeCloud({0.01F}), identity));
  EXPECT_TRUE(accumulator.addCloud(makeCloud({0.11F}), identity));

  EXPECT_EQ(2U, accumulator.voxelCount());
  EXPECT_EQ(0U, accumulator.confirmedVoxelCount());
  EXPECT_EQ(0U, accumulator.buildCloud(ros::Time(12, 0), "odom").width);
}

TEST(VoxelMapAccumulatorTest, RejectsCloudWithoutAnyFinitePoints) {
  VoxelMapAccumulator accumulator(0.1, 100, 2);
  geometry_msgs::Transform identity;
  identity.rotation.w = 1.0;

  EXPECT_FALSE(accumulator.addCloud(makeCloud({}), identity));
  EXPECT_EQ(0U, accumulator.voxelCount());
}

TEST(VoxelMapAccumulatorTest, LimitsMemoryAndCanBeCleared) {
  VoxelMapAccumulator accumulator(0.1, 2, 2);
  geometry_msgs::Transform identity;
  identity.rotation.w = 1.0;

  EXPECT_TRUE(accumulator.addCloud(makeCloud({0.01F, 0.11F, 0.21F}),
                                   identity));
  EXPECT_EQ(2U, accumulator.voxelCount());
  EXPECT_TRUE(accumulator.addCloud(makeCloud({0.01F, 0.11F, 0.21F}),
                                   identity));
  EXPECT_EQ(2U, accumulator.confirmedVoxelCount());
  accumulator.clear();
  EXPECT_EQ(0U, accumulator.voxelCount());
  EXPECT_EQ(0U, accumulator.confirmedVoxelCount());
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
