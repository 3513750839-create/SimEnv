#include "competition_topology/topology_map.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>

namespace competition_topology {
namespace {

GridMap occupiedMap(const int width, const int height,
                    const double resolution = 0.1) {
  GridMap map;
  map.width = width;
  map.height = height;
  map.resolution = resolution;
  map.data.assign(static_cast<std::size_t>(width * height), 100);
  return map;
}

void fillRectangle(GridMap* map, const int minimum_x, const int minimum_y,
                   const int maximum_x, const int maximum_y,
                   const std::int8_t value) {
  for (int y = minimum_y; y <= maximum_y; ++y) {
    for (int x = minimum_x; x <= maximum_x; ++x) {
      map->data[static_cast<std::size_t>(y * map->width + x)] = value;
    }
  }
}

TopologyConfig testConfig() {
  TopologyConfig config;
  config.minimum_gate_width = 0.55;
  config.maximum_doorway_width = 2.05;
  config.maximum_wall_thickness = 0.45;
  config.minimum_wall_length = 2.0;
  config.wall_support_occupancy_ratio = 0.85;
  config.maximum_wall_support_gap = 0.1;
  config.minimum_wall_elongation = 4.0;
  config.wall_angle_tolerance_deg = 12.0;
  config.collinear_tolerance = 0.12;
  config.minimum_gap_free_ratio = 0.80;
  config.maximum_gap_unknown_ratio = 0.10;
  config.maximum_gap_occupied_ratio = 0.03;
  config.minimum_region_area = 0.5;
  config.cut_endpoint_extension = 0.1;
  return config;
}

GridMap verticalDoorMap() {
  GridMap map = occupiedMap(90, 80, 0.1);
  fillRectangle(&map, 2, 2, 87, 77, 0);
  fillRectangle(&map, 40, 2, 42, 77, 100);
  fillRectangle(&map, 40, 35, 42, 44, 0);
  return map;
}

TEST(PureDoorwayDetector, DetectsTwoLongCollinearWallsInOneUpdate) {
  const TopologyResult result = buildTopology(verticalDoorMap(), testConfig());

  ASSERT_EQ(1U, result.gates.size());
  const Gate& door = result.gates.front();
  EXPECT_EQ(GateType::kDoorway, door.type);
  EXPECT_EQ(GateState::kConfirmed, door.state);
  EXPECT_EQ(GateRole::kRegionBoundary, door.role);
  EXPECT_EQ(GateOrientation::kVertical, door.orientation);
  EXPECT_NEAR(1.0, door.width, 0.11);
  EXPECT_GT(door.confidence, 0.85);
  EXPECT_NE(door.region_a, door.region_b);
  EXPECT_EQ(2U, result.regions.size());
}

TEST(PureDoorwayDetector, DetectsHorizontalDoor) {
  GridMap map = occupiedMap(90, 80, 0.1);
  fillRectangle(&map, 2, 2, 87, 77, 0);
  fillRectangle(&map, 2, 38, 87, 40, 100);
  fillRectangle(&map, 35, 38, 44, 40, 0);

  const TopologyResult result = buildTopology(map, testConfig());

  ASSERT_EQ(1U, result.gates.size());
  EXPECT_EQ(GateOrientation::kHorizontal, result.gates.front().orientation);
  EXPECT_NE(result.gates.front().region_a, result.gates.front().region_b);
  EXPECT_EQ(2U, result.regions.size());
}

TEST(PureDoorwayDetector, UnknownCannotSupportAConfirmedDoor) {
  GridMap map = verticalDoorMap();
  // Preserve the occupied cell directly at the opening, but remove the actual
  // upper wall observation. UNKNOWN must not count toward the required 2 m.
  fillRectangle(&map, 40, 46, 42, 77, -1);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(PureDoorwayDetector, UnknownInsideWallThicknessRejectsDoor) {
  GridMap map = verticalDoorMap();
  // One free scan line alone is insufficient: most of the opening through the
  // observed wall thickness remains unknown.
  fillRectangle(&map, 40, 35, 42, 44, -1);
  fillRectangle(&map, 40, 35, 40, 44, 0);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(PureDoorwayDetector, RejectsWallWhenOneSideIsShorterThanTwoMeters) {
  GridMap map = verticalDoorMap();
  fillRectangle(&map, 40, 60, 42, 77, 0);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(PureDoorwayDetector, RejectsPerpendicularCornerGap) {
  GridMap map = occupiedMap(90, 80, 0.1);
  fillRectangle(&map, 2, 2, 87, 77, 0);
  fillRectangle(&map, 40, 2, 42, 34, 100);
  fillRectangle(&map, 40, 45, 75, 47, 100);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(PureDoorwayDetector, RejectsFurnitureGap) {
  GridMap map = occupiedMap(80, 70, 0.1);
  fillRectangle(&map, 2, 2, 77, 67, 0);
  fillRectangle(&map, 28, 24, 43, 28, 100);
  fillRectangle(&map, 28, 39, 43, 43, 100);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(PureDoorwayDetector, RejectsEveryCrossSectionOfNarrowCorridor) {
  GridMap map = occupiedMap(100, 70, 0.1);
  fillRectangle(&map, 8, 29, 91, 39, 0);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(PureDoorwayDetector, WideOpeningIsNotDoor) {
  GridMap map = verticalDoorMap();
  fillRectangle(&map, 40, 28, 42, 51, 0);

  EXPECT_TRUE(detectGates(map, testConfig()).empty());
}

TEST(RegionBuilder, NoDoorLeavesConnectedFreeSpaceAsOneRegion) {
  GridMap map = occupiedMap(60, 50, 0.1);
  fillRectangle(&map, 2, 2, 57, 47, 0);

  const TopologyResult result = segmentRegions(map, testConfig(), {});
  EXPECT_TRUE(result.gates.empty());
  ASSERT_EQ(1U, result.regions.size());
  EXPECT_EQ(RegionType::kCommon, result.regions.front().type);
}

TEST(RegionBuilder, ExtendedCutClosesFlaredOpeningThroughThickWall) {
  GridMap map = occupiedMap(90, 80, 0.1);
  fillRectangle(&map, 2, 2, 87, 77, 0);
  // Model a thick wall whose costmap corners flare away from the narrowest
  // doorway cross-section. The detected opening is x=40..49, while the row
  // selected for the virtual cut remains free from x=35..54.
  fillRectangle(&map, 2, 37, 87, 41, 100);
  fillRectangle(&map, 40, 37, 49, 41, 0);
  fillRectangle(&map, 35, 39, 54, 39, 0);

  Gate door;
  door.orientation = GateOrientation::kHorizontal;
  door.line_coordinate = 39;
  door.cross_start = 40;
  door.cross_end = 49;
  door.axial_minimum = 37;
  door.axial_maximum = 41;

  TopologyConfig config = testConfig();
  config.cut_endpoint_extension = 0.5;
  const TopologyResult result = segmentRegions(map, config, {door});

  ASSERT_EQ(1U, result.gates.size());
  EXPECT_NE(result.gates.front().region_a, result.gates.front().region_b);
  EXPECT_EQ(2U, result.regions.size());
}

TEST(RegionSemantics, RootOverridesDegreeAndLeavesClassifyByUniqueNeighbors) {
  TopologyResult result;
  for (int id = 1; id <= 5; ++id) {
    Region region;
    region.id = id;
    result.regions.push_back(region);
  }
  Gate root_to_common;
  root_to_common.region_a = 1;
  root_to_common.region_b = 2;
  Gate common_to_room_a;
  common_to_room_a.region_a = 2;
  common_to_room_a.region_b = 3;
  Gate common_to_room_b;
  common_to_room_b.region_a = 2;
  common_to_room_b.region_b = 4;
  result.gates = {root_to_common, common_to_room_a, common_to_room_b};

  classifyRegionsByConnectivity(&result, 1);

  EXPECT_EQ(RegionType::kRoot, result.regions[0].type);
  EXPECT_EQ(RegionType::kCommon, result.regions[1].type);
  EXPECT_EQ(RegionType::kRoom, result.regions[2].type);
  EXPECT_EQ(RegionType::kRoom, result.regions[3].type);
  EXPECT_EQ(RegionType::kCommon, result.regions[4].type);
}

TEST(RegionSemantics, MainEntranceSideIsCommonEvenWithOneConnection) {
  TopologyResult result;
  for (int id = 1; id <= 3; ++id) {
    Region region;
    region.id = id;
    result.regions.push_back(region);
  }
  Gate birth_to_hall;
  birth_to_hall.region_a = 1;
  birth_to_hall.region_b = 2;
  result.gates = {birth_to_hall};

  classifyRegionsByConnectivity(&result, 1);

  EXPECT_EQ(RegionType::kRoot, result.regions[0].type);
  EXPECT_EQ(RegionType::kCommon, result.regions[1].type);
  EXPECT_EQ(RegionType::kCommon, result.regions[2].type);
}

}  // namespace
}  // namespace competition_topology

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
