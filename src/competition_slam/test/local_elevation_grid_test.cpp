#include <competition_slam/local_elevation_grid.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace competition_slam {
namespace {

TEST(LocalElevationGridTest, RotatesRobotLocalWindowIntoOdomFrame) {
  LocalElevationGridConfig config;
  config.minimum_live_points = 1;
  LocalElevationGrid grid(config);
  grid.reset(2.0, 3.0, M_PI_2, 0.3);

  ASSERT_TRUE(grid.insertOdomPoint(2.0, 3.5, 0.0,
                                   ElevationSource::kCurrent));
  const std::vector<ElevationCell> cells = grid.buildCells();

  ASSERT_EQ(1u, cells.size());
  EXPECT_NEAR(2.0, cells.front().x, 0.04);
  EXPECT_NEAR(3.5, cells.front().y, 0.04);
  EXPECT_NEAR(0.0, cells.front().height, 1e-9);
}

TEST(LocalElevationGridTest, LiveLidarOverridesMapSupplement) {
  LocalElevationGridConfig config;
  config.minimum_live_points = 3;
  config.minimum_map_points = 1;
  LocalElevationGrid grid(config);
  grid.reset(0.0, 0.0, 0.0, 0.3);

  ASSERT_TRUE(grid.insertOdomPoint(0.5, 0.0, 0.0,
                                   ElevationSource::kMap));
  ASSERT_TRUE(grid.insertOdomPoint(0.5, 0.0, 0.17,
                                   ElevationSource::kCurrent));
  ASSERT_TRUE(grid.insertOdomPoint(0.5, 0.0, 0.171,
                                   ElevationSource::kCurrent));
  ASSERT_TRUE(grid.insertOdomPoint(0.5, 0.0, 0.169,
                                   ElevationSource::kCurrent));
  const std::vector<ElevationCell> cells = grid.buildCells();

  ASSERT_EQ(1u, cells.size());
  EXPECT_EQ(ElevationSource::kCurrent, cells.front().source);
  EXPECT_NEAR(0.17, cells.front().height, 0.002);
}

TEST(LocalElevationGridTest, DenseHeightLayerRejectsVerticalOutlier) {
  LocalElevationGridConfig config;
  config.minimum_live_points = 3;
  LocalElevationGrid grid(config);
  grid.reset(0.0, 0.0, 0.0, 0.3);

  for (const double height : {0.169, 0.170, 0.171, 0.172, 0.31}) {
    ASSERT_TRUE(grid.insertOdomPoint(0.8, 0.0, height,
                                     ElevationSource::kCurrent));
  }
  const std::vector<ElevationCell> cells = grid.buildCells();

  ASSERT_EQ(1u, cells.size());
  EXPECT_NEAR(0.1705, cells.front().height, 0.003);
}

TEST(LocalElevationGridTest, RejectsPointsOutsideWindowAndHeightBand) {
  LocalElevationGrid grid{LocalElevationGridConfig()};
  grid.reset(0.0, 0.0, 0.0, 0.3);

  EXPECT_FALSE(grid.insertOdomPoint(3.6, 0.0, 0.0,
                                    ElevationSource::kCurrent));
  EXPECT_FALSE(grid.insertOdomPoint(0.5, 2.6, 0.0,
                                    ElevationSource::kCurrent));
  EXPECT_FALSE(grid.insertOdomPoint(0.5, 0.0, 0.9,
                                    ElevationSource::kCurrent));
}

TEST(LocalElevationPointAccumulatorTest,
     KeepsAllAccumulatedThreeDimensionalVoxelsWithoutTimeExpiry) {
  LocalElevationGridConfig window;
  window.minimum_live_points = 1;
  LocalElevationPointAccumulator accumulator(0.04, 100);

  ASSERT_TRUE(accumulator.insertPoint(0.50, 0.0, 0.00, 1.0));
  ASSERT_TRUE(accumulator.insertPoint(0.50, 0.0, 0.08, 2.0));
  ASSERT_TRUE(accumulator.insertPoint(0.70, 0.0, 0.02, 3.0));

  std::vector<ElevationCell> cells;
  accumulator.buildCells(0.0, 0.0, 0.0, 0.3, 100.0, window, &cells);
  ASSERT_EQ(3u, cells.size());
  EXPECT_GT(cells.front().age, 90.0);
}

TEST(LocalElevationPointAccumulatorTest,
     DropsOnlyVoxelsOutsideMovingLocalWindow) {
  LocalElevationGridConfig window;
  LocalElevationPointAccumulator accumulator(0.04, 100);
  ASSERT_TRUE(accumulator.insertPoint(0.0, 0.0, 0.0, 1.0));
  ASSERT_TRUE(accumulator.insertPoint(3.0, 0.0, 0.0, 1.0));

  accumulator.retainWindow(0.0, 0.0, 0.0, 0.3, window);
  EXPECT_EQ(2u, accumulator.size());
  accumulator.retainWindow(4.0, 0.0, 0.0, 0.3, window);
  EXPECT_EQ(1u, accumulator.size());
}

TEST(LocalElevationPointAccumulatorTest,
     RayClearsHistoricalVoxelAfterThreeOfFiveFrames) {
  LocalElevationGridConfig window;
  window.minimum_live_points = 1;
  LocalElevationPointAccumulator accumulator(0.04, 100, 3, 5, 0.10, 0.05,
                                             3.0);
  ASSERT_TRUE(accumulator.insertPoint(1.0, 0.0, 0.20, 1.0));

  const ElevationPoint3d origin{0.0, 0.0, 0.20};
  const std::vector<ElevationPoint3d> farther_return{{2.0, 0.0, 0.20}};
  for (double stamp : {2.0, 3.0, 4.0}) {
    accumulator.beginObservation(stamp);
    accumulator.updateRayClearing(origin, farther_return, 0.0);
    ASSERT_TRUE(accumulator.insertPoint(2.0, 0.0, 0.20, stamp));
  }

  std::vector<ElevationCell> cells;
  accumulator.buildCells(0.0, 0.0, 0.0, 0.0, 4.0, window, &cells);
  EXPECT_TRUE(std::all_of(
      cells.begin(), cells.end(),
      [](const ElevationCell& cell) { return std::abs(cell.x - 1.0) > 0.08; }));
}

TEST(LocalElevationPointAccumulatorTest,
     RayDoesNotClearWhenReturnIsNotFartherThanHistoricalObstacle) {
  LocalElevationGridConfig window;
  window.minimum_live_points = 1;
  LocalElevationPointAccumulator accumulator(0.04, 100, 3, 5, 0.10, 0.05,
                                             3.0);
  ASSERT_TRUE(accumulator.insertPoint(1.0, 0.0, 0.20, 1.0));

  const ElevationPoint3d origin{0.0, 0.0, 0.20};
  const std::vector<ElevationPoint3d> wall_return{{1.01, 0.0, 0.20}};
  for (double stamp : {2.0, 3.0, 4.0, 5.0, 6.0}) {
    accumulator.beginObservation(stamp);
    accumulator.updateRayClearing(origin, wall_return, 0.0);
  }

  std::vector<ElevationCell> cells;
  accumulator.buildCells(0.0, 0.0, 0.0, 0.0, 6.0, window, &cells);
  EXPECT_TRUE(std::any_of(
      cells.begin(), cells.end(),
      [](const ElevationCell& cell) { return std::abs(cell.x - 1.0) < 0.08; }));
}

TEST(LocalElevationPointAccumulatorTest,
     RayClearsLowVoxelWithFartherFloorReturn) {
  LocalElevationGridConfig window;
  window.minimum_live_points = 1;
  LocalElevationPointAccumulator accumulator(0.04, 100, 3, 5, 0.03, 0.05,
                                             3.0, 0.30, 0.08);
  ASSERT_TRUE(accumulator.insertPoint(1.0, 0.0, 0.15, 1.0));

  // 旧门点在地面以上 15 cm；门打开后，低俯角射线落到更远处地面。
  const ElevationPoint3d origin{0.0, 0.0, 0.30};
  const std::vector<ElevationPoint3d> farther_floor{{2.0, 0.0, 0.0}};
  for (double stamp : {2.0, 3.0, 4.0}) {
    accumulator.beginObservation(stamp);
    accumulator.updateRayClearing(origin, farther_floor, 0.0);
  }

  std::vector<ElevationCell> cells;
  accumulator.buildCells(0.0, 0.0, 0.0, 0.0, 4.0, window, &cells);
  EXPECT_TRUE(std::all_of(
      cells.begin(), cells.end(),
      [](const ElevationCell& cell) { return std::abs(cell.x - 1.0) > 0.08; }));
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
