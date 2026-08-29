#include <competition_slam/scan_occupancy_grid.h>

#include <gtest/gtest.h>

namespace competition_slam {
namespace {

TEST(ScanOccupancyGridTest, MarksObservedRayFreeAndEndpointOccupied) {
  ScanOccupancyGridConfig config;
  config.minimum_x = -1.0;
  config.maximum_x = 3.0;
  config.minimum_y = -1.0;
  config.maximum_y = 1.0;
  config.resolution = 0.1;
  ScanOccupancyGrid grid(config);

  grid.update({0.0, 0.0}, {{2.0, 0.0}});

  const std::size_t row = 10;
  EXPECT_EQ(0, grid.data()[row * grid.width() + 20]);
  EXPECT_EQ(100, grid.data()[row * grid.width() + 30]);
}

TEST(ScanOccupancyGridTest, LaterRayClearsStaleObstacleBeforeNewEndpoint) {
  ScanOccupancyGridConfig config;
  config.minimum_x = -1.0;
  config.maximum_x = 3.0;
  config.minimum_y = -1.0;
  config.maximum_y = 1.0;
  config.resolution = 0.1;
  ScanOccupancyGrid grid(config);

  grid.update({0.0, 0.0}, {{1.0, 0.0}});
  for (int frame = 0; frame < 4; ++frame) {
    grid.update({0.0, 0.0}, {{2.0, 0.0}});
  }

  const std::size_t row = 10;
  EXPECT_EQ(0, grid.data()[row * grid.width() + 20]);
  EXPECT_EQ(100, grid.data()[row * grid.width() + 30]);
}

TEST(ScanOccupancyGridTest, ScanWithoutFiniteObstacleKeepsUnknown) {
  ScanOccupancyGridConfig config;
  config.minimum_x = -1.0;
  config.maximum_x = 3.0;
  config.minimum_y = -1.0;
  config.maximum_y = 1.0;
  config.resolution = 0.1;
  ScanOccupancyGrid grid(config);

  grid.update({0.0, 0.0}, {});

  const std::size_t row = 10;
  EXPECT_EQ(-1, grid.data()[row * grid.width() + 20]);
}

TEST(ScanOccupancyGridTest, VisibilityRayMarksFreeWithoutOccupiedEndpoint) {
  ScanOccupancyGridConfig config;
  config.minimum_x = -1.0;
  config.maximum_x = 3.0;
  config.minimum_y = -1.0;
  config.maximum_y = 1.0;
  config.resolution = 0.1;
  ScanOccupancyGrid grid(config);

  grid.update({0.0, 0.0}, {}, {{2.0, 0.0}});

  const std::size_t row = 10;
  EXPECT_EQ(0, grid.data()[row * grid.width() + 20]);
  EXPECT_EQ(-1, grid.data()[row * grid.width() + 30]);
}

TEST(ScanOccupancyGridTest, ObstacleEndpointWinsOverVisibilityRay) {
  ScanOccupancyGridConfig config;
  config.minimum_x = -1.0;
  config.maximum_x = 3.0;
  config.minimum_y = -1.0;
  config.maximum_y = 1.0;
  config.resolution = 0.1;
  ScanOccupancyGrid grid(config);

  grid.update({0.0, 0.0}, {{1.0, 0.0}}, {{2.0, 0.0}});

  const std::size_t row = 10;
  EXPECT_EQ(100, grid.data()[row * grid.width() + 20]);
}

TEST(ScanOccupancyGridTest, ForcesTwoConfiguredRectanglesWhite) {
  ScanOccupancyGridConfig config;
  config.minimum_x = -3.0;
  config.maximum_x = 3.0;
  config.minimum_y = -3.0;
  config.maximum_y = 1.0;
  config.resolution = 0.1;
  config.force_free_rectangle_1_enabled = true;
  config.force_free_rectangle_1_minimum_x = -2.5;
  config.force_free_rectangle_1_maximum_x = 2.25;
  config.force_free_rectangle_1_minimum_y = -2.8;
  config.force_free_rectangle_1_maximum_y = -0.5;
  config.force_free_rectangle_2_enabled = true;
  config.force_free_rectangle_2_minimum_x = -0.5;
  config.force_free_rectangle_2_maximum_x = 0.5;
  config.force_free_rectangle_2_minimum_y = -0.5;
  config.force_free_rectangle_2_maximum_y = 0.5;
  ScanOccupancyGrid grid(config);

  const auto cell = [&grid, &config](const double x, const double y) {
    const auto column = static_cast<std::size_t>(
        (x - config.minimum_x) / config.resolution);
    const auto row = static_cast<std::size_t>(
        (y - config.minimum_y) / config.resolution);
    return row * grid.width() + column;
  };

  // 构造三处障碍：两处落在强制白色矩形内，一处位于门洞侧边。
  grid.update({0.0, -2.95},
              {{-2.4, -2.7}, {0.0, 0.25}, {0.75, 0.25}});

  EXPECT_EQ(0, grid.data()[cell(-2.4, -2.7)]);
  EXPECT_EQ(0, grid.data()[cell(0.0, 0.25)]);
  EXPECT_EQ(100, grid.data()[cell(0.75, 0.25)]);
}

TEST(ScanOccupancyGridTest, RejectsInvalidForcedFreeRectangle) {
  ScanOccupancyGridConfig config;
  config.force_free_rectangle_2_enabled = true;
  config.force_free_rectangle_2_minimum_x = 0.5;
  config.force_free_rectangle_2_maximum_x = 0.5;
  config.force_free_rectangle_2_minimum_y = -0.5;
  config.force_free_rectangle_2_maximum_y = 0.5;

  EXPECT_THROW(ScanOccupancyGrid grid(config), std::invalid_argument);
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
