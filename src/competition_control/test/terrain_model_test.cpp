#include <competition_control/terrain_model.h>

#include <gtest/gtest.h>

#include <vector>

namespace competition_control {
namespace {

std::vector<ElevationSample> makePlatform(const double height,
                                          const double minimum_x,
                                          const double maximum_x,
                                          const double minimum_y,
                                          const double maximum_y,
                                          const int source = 1) {
  std::vector<ElevationSample> samples;
  for (double x = minimum_x; x <= maximum_x + 1e-9; x += 0.04) {
    for (double y = minimum_y; y <= maximum_y + 1e-9; y += 0.04) {
      ElevationSample sample;
      sample.x = x;
      sample.y = y;
      sample.height = height;
      sample.roughness = 0.002;
      sample.source = source;
      sample.confidence = 0.95;
      sample.age = 0.05;
      samples.push_back(sample);
    }
  }
  return samples;
}

TEST(TerrainModelTest, ConfirmsEightCentimeterStepAndProvidesLandingHeight) {
  TerrainModel model;
  std::vector<ElevationSample> samples =
      makePlatform(0.08, 0.90, 1.46, -0.32, 0.32);

  // 台阶立面的零散点和一个高离群点不应改变顶面估计。
  for (double height = 0.01; height < 0.08; height += 0.01) {
    samples.push_back({0.88, 0.0, height, 0.08, 1, 0.9, 0.05});
  }
  samples.push_back({1.10, 0.0, 0.25, 0.001, 1, 0.9, 0.05});

  const TerrainDetection first = model.update(samples, 0.0);
  const TerrainDetection second = model.update(samples, 0.0);
  const TerrainDetection third = model.update(samples, 0.0);

  EXPECT_FALSE(first.valid);
  EXPECT_FALSE(second.valid);
  ASSERT_TRUE(third.valid);
  EXPECT_NEAR(0.89, third.edge_x, 0.041);
  EXPECT_NEAR(0.08, third.height, 0.004);
  EXPECT_GE(third.landing_x, third.edge_x + 0.12);
  EXPECT_LE(third.landing_x, third.edge_x + 0.18);
  EXPECT_GE(third.width, 0.60);
  EXPECT_GT(third.confidence, 0.70);

  const TerrainHeight landing_height = model.heightAt(1.10, 0.0);
  ASSERT_TRUE(landing_height.valid);
  EXPECT_EQ(1, landing_height.source);
  EXPECT_NEAR(0.08, landing_height.height, 0.004);
}

TEST(TerrainModelTest, MapOnlyOutlierCannotTriggerStep) {
  TerrainModel model;
  std::vector<ElevationSample> samples =
      makePlatform(0.08, 0.90, 1.46, -0.32, 0.32, 0);
  samples.push_back({0.72, 0.0, 0.08, 0.001, 0, 1.0, 0.1});

  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_EQ(0u, model.confirmationCount());
}

TEST(TerrainModelTest, FourCentimeterRiseIsNotAStairStep) {
  TerrainModel model;
  const std::vector<ElevationSample> samples =
      makePlatform(0.04, 0.90, 1.46, -0.32, 0.32);

  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_EQ(0u, model.confirmationCount());
}

TEST(TerrainModelTest, NarrowObstacleDoesNotProvideSafeLandingWidth) {
  TerrainModel model;
  const std::vector<ElevationSample> samples =
      makePlatform(0.08, 0.90, 1.30, -0.08, 0.08);

  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_FALSE(model.update(samples, 0.0).valid);
  EXPECT_EQ(0u, model.confirmationCount());
}

TEST(TerrainModelTest, RealtimeHeightOverridesMapInSameCell) {
  TerrainModelConfig config;
  config.confirmation_frames = 1;
  TerrainModel model(config);
  std::vector<ElevationSample> samples =
      makePlatform(0.08, 0.90, 1.46, -0.32, 0.32);
  samples.push_back({1.10, 0.0, 0.20, 0.001, 0, 1.0, 0.1});

  ASSERT_TRUE(model.update(samples, 0.0).valid);
  const TerrainHeight query = model.heightAt(1.10, 0.0);
  ASSERT_TRUE(query.valid);
  EXPECT_EQ(1, query.source);
  EXPECT_NEAR(0.08, query.height, 0.004);
}

TEST(TerrainModelTest, SparseRealtimeEdgesCanConfirmSafeMappedPlatform) {
  // Fast-LIO supplies the continuous platform, while the depth camera only
  // sees a few cells on the two visible edges.  The old detector measured
  // realtime coverage by sample count and rejected this valid arrangement.
  TerrainModel model;
  std::vector<ElevationSample> samples =
      makePlatform(0.08, 0.60, 1.02, -0.32, 0.32, 0);
  for (double x = 0.60; x <= 1.02 + 1e-9; x += 0.04) {
    samples.push_back({x, -0.32, 0.08, 0.002, 1, 0.9, 0.05});
    samples.push_back({x, 0.32, 0.08, 0.002, 1, 0.9, 0.05});
  }

  const TerrainDetection first = model.update(samples, 0.0);
  const TerrainDetection second = model.update(samples, 0.0);
  const TerrainDetection third = model.update(samples, 0.0);

  EXPECT_FALSE(first.valid);
  EXPECT_FALSE(second.valid);
  ASSERT_TRUE(third.valid);
  EXPECT_NEAR(0.59, third.edge_x, 0.05);
  EXPECT_NEAR(0.08, third.height, 0.004);
}

}  // namespace
}  // namespace competition_control

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
