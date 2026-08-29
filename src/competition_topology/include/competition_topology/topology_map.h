#pragma once

#include <cstdint>
#include <vector>

namespace competition_topology {

enum class CellType { kFree, kOccupied, kUnknown };

enum class GateType { kDoorway };

enum class GateRole {
  kGeneric,
  kRegionBoundary
};

enum class GateState { kConfirmed };

// Describes the direction of the virtual cut line.  A vertical gate is crossed
// along the grid X axis; a horizontal gate is crossed along grid Y.
enum class GateOrientation { kHorizontal, kVertical };

// Region semantics are intentionally downstream of doorway geometry.
enum class RegionType { kRoom, kCommon, kRoot };

struct GridMap {
  int width = 0;
  int height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_yaw = 0.0;
  std::vector<std::int8_t> data;
};

struct TopologyConfig {
  int free_threshold = 20;
  int occupied_threshold = 65;
  double minimum_gate_width = 0.55;
  double maximum_doorway_width = 2.05;
  // Maximum observed thickness of the free opening through a wall.  A narrow
  // corridor persists farther than this and is therefore not a doorway.
  double maximum_wall_thickness = 0.45;

  // Both sides of a doorway must independently provide this much continuous
  // occupied wall evidence. UNKNOWN cells never contribute to this evidence.
  double minimum_wall_length = 2.0;
  double wall_support_occupancy_ratio = 0.85;
  double maximum_wall_support_gap = 0.15;
  double minimum_wall_elongation = 4.0;
  double wall_angle_tolerance_deg = 12.0;
  // The fitted wall centre lines on both sides must agree at the opening.
  // At runtime the detector also permits 2.5 map cells to account for SLAM
  // raster noise, whichever tolerance is larger.
  double collinear_tolerance = 0.12;

  // Evidence inside the opening rectangle.  UNKNOWN is explicitly bounded
  // and can never be reinterpreted as a wall or as free doorway space.
  double minimum_gap_free_ratio = 0.80;
  double maximum_gap_unknown_ratio = 0.10;
  double maximum_gap_occupied_ratio = 0.03;

  // Nearby detections from adjacent cells in the same physical wall opening
  // are reduced to one doorway.
  double doorway_merge_distance = 0.35;
  double doorway_merge_width_tolerance = 0.30;

  // Region construction is intentionally downstream of doorway detection.
  // In the current validation mode every confirmed doorway is used as a cut.
  double minimum_region_area = 2.0;
  // Extend a virtual cut into the supporting wall by up to one wall
  // thickness. Costmap inflation/rounded wall corners can make the free gap
  // wider away from the wall centreline than the detected doorway width.
  double cut_endpoint_extension = 0.60;
};

struct Gate {
  int id = 0;
  GateType type = GateType::kDoorway;
  GateRole role = GateRole::kGeneric;
  GateState state = GateState::kConfirmed;
  GateOrientation orientation = GateOrientation::kVertical;
  int line_coordinate = 0;
  int cross_start = 0;
  int cross_end = 0;
  int axial_minimum = 0;
  int axial_maximum = 0;
  double center_x = 0.0;
  double center_y = 0.0;
  double start_x = 0.0;
  double start_y = 0.0;
  double end_x = 0.0;
  double end_y = 0.0;
  double width = 0.0;
  double depth = 0.0;
  double confidence = 0.0;
  int region_a = 0;
  int region_b = 0;
  double normal_yaw = 0.0;
};

struct Region {
  int id = 0;
  RegionType type = RegionType::kCommon;
  int cell_count = 0;
  double area = 0.0;
  double centroid_x = 0.0;
  double centroid_y = 0.0;
};

struct TopologyResult {
  std::vector<Gate> gates;
  std::vector<int> region_labels;
  std::vector<Region> regions;
};

bool validGrid(const GridMap& map);

std::vector<Gate> detectGates(const GridMap& map,
                              const TopologyConfig& config);

TopologyResult segmentRegions(const GridMap& map,
                              const TopologyConfig& config,
                              const std::vector<Gate>& gates);

TopologyResult buildTopology(const GridMap& map,
                             const TopologyConfig& config);

// Assign region semantics from the doorway graph. The region containing the
// robot birth pose is ROOT. Regions directly across a confirmed doorway from
// ROOT are COMMON (the main-entrance side), even when their graph degree is
// one. Remaining degree-one regions are ROOM and degree>1 regions are COMMON.
// Degree-zero regions remain COMMON because no doorway evidence classifies
// them as a room.
void classifyRegionsByConnectivity(TopologyResult* result,
                                   int root_region_id);

}  // namespace competition_topology
