#include "competition_topology/topology_map.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace competition_topology {
namespace {

struct RawCandidate {
  GateOrientation orientation = GateOrientation::kVertical;
  int axial = 0;
  int cross_start = 0;
  int cross_end = 0;
  int cross_center = 0;
  int width_cells = 0;
};

struct Masks {
  cv::Mat free;
  cv::Mat occupied;
};

struct WallEvidence {
  bool valid = false;
  double angle = 0.0;
  double normal_coordinate = 0.0;
  double minimum_normal_coordinate = 0.0;
  double maximum_normal_coordinate = 0.0;
  double occupied_ratio = 0.0;
  double elongation = 0.0;
};

CellType classifyCell(const std::int8_t value, const TopologyConfig& config) {
  const int occupancy = static_cast<int>(value);
  if (occupancy >= 0 && occupancy <= config.free_threshold)
    return CellType::kFree;
  if (occupancy >= config.occupied_threshold)
    return CellType::kOccupied;
  return CellType::kUnknown;
}

std::size_t indexOf(const GridMap& map, const int x, const int y) {
  return static_cast<std::size_t>(y) * static_cast<std::size_t>(map.width) +
         static_cast<std::size_t>(x);
}

bool inside(const GridMap& map, const int x, const int y) {
  return x >= 0 && y >= 0 && x < map.width && y < map.height;
}

bool maskValue(const cv::Mat& mask, const int x, const int y) {
  return x >= 0 && y >= 0 && x < mask.cols && y < mask.rows &&
         mask.at<std::uint8_t>(y, x) != 0U;
}

std::pair<double, double> cellCenter(const GridMap& map, const double x,
                                     const double y) {
  const double local_x = (x + 0.5) * map.resolution;
  const double local_y = (y + 0.5) * map.resolution;
  const double cosine = std::cos(map.origin_yaw);
  const double sine = std::sin(map.origin_yaw);
  return {map.origin_x + cosine * local_x - sine * local_y,
          map.origin_y + sine * local_x + cosine * local_y};
}

double positiveNormalYaw(const GridMap& map,
                         const GateOrientation orientation) {
  return map.origin_yaw +
         (orientation == GateOrientation::kHorizontal ? 0.5 * M_PI : 0.0);
}

Masks buildMasks(const GridMap& map, const TopologyConfig& config) {
  Masks masks{cv::Mat::zeros(map.height, map.width, CV_8U),
              cv::Mat::zeros(map.height, map.width, CV_8U)};
  for (int y = 0; y < map.height; ++y) {
    for (int x = 0; x < map.width; ++x) {
      const CellType type = classifyCell(map.data[indexOf(map, x, y)], config);
      if (type == CellType::kFree)
        masks.free.at<std::uint8_t>(y, x) = 255U;
      else if (type == CellType::kOccupied)
        masks.occupied.at<std::uint8_t>(y, x) = 255U;
    }
  }
  return masks;
}

std::vector<RawCandidate> extractCandidates(
    const GridMap& map, const TopologyConfig& config, const Masks& masks,
    const GateOrientation orientation) {
  std::vector<RawCandidate> candidates;
  const int minimum_cells = std::max(
      1, static_cast<int>(std::ceil(config.minimum_gate_width /
                                    map.resolution)));
  const int maximum_cells = std::max(
      minimum_cells,
      static_cast<int>(std::floor(config.maximum_doorway_width /
                                  map.resolution)));
  const int axial_limit = orientation == GateOrientation::kVertical
                              ? map.width
                              : map.height;
  const int cross_limit = orientation == GateOrientation::kVertical
                              ? map.height
                              : map.width;

  for (int axial = 1; axial + 1 < axial_limit; ++axial) {
    int cross = 1;
    while (cross + 1 < cross_limit) {
      const int x = orientation == GateOrientation::kVertical ? axial : cross;
      const int y = orientation == GateOrientation::kVertical ? cross : axial;
      if (!maskValue(masks.free, x, y)) {
        ++cross;
        continue;
      }

      const int start = cross;
      while (cross + 1 < cross_limit) {
        const int run_x = orientation == GateOrientation::kVertical
                              ? axial
                              : cross;
        const int run_y = orientation == GateOrientation::kVertical
                              ? cross
                              : axial;
        if (!maskValue(masks.free, run_x, run_y)) break;
        ++cross;
      }
      const int end = cross - 1;
      const int width = end - start + 1;
      const int before_x = orientation == GateOrientation::kVertical
                               ? axial
                               : start - 1;
      const int before_y = orientation == GateOrientation::kVertical
                               ? start - 1
                               : axial;
      const int after_x = orientation == GateOrientation::kVertical
                              ? axial
                              : end + 1;
      const int after_y = orientation == GateOrientation::kVertical
                              ? end + 1
                              : axial;

      // This is the fundamental doorway observation: known free cells bounded
      // by two real occupied cells. UNKNOWN is absent from both masks and can
      // therefore never close either side of the opening.
      if (width >= minimum_cells && width <= maximum_cells &&
          maskValue(masks.occupied, before_x, before_y) &&
          maskValue(masks.occupied, after_x, after_y)) {
        candidates.push_back({orientation, axial, start, end,
                              (start + end) / 2, width});
      }
    }
  }
  return candidates;
}

void setGateGeometry(const GridMap& map, Gate* gate) {
  const double cross_center = 0.5 * (gate->cross_start + gate->cross_end);
  std::pair<double, double> center;
  std::pair<double, double> start;
  std::pair<double, double> end;
  if (gate->orientation == GateOrientation::kVertical) {
    center = cellCenter(map, gate->line_coordinate, cross_center);
    start = cellCenter(map, gate->line_coordinate,
                       gate->cross_start - 0.5);
    end = cellCenter(map, gate->line_coordinate, gate->cross_end + 0.5);
  } else {
    center = cellCenter(map, cross_center, gate->line_coordinate);
    start = cellCenter(map, gate->cross_start - 0.5,
                       gate->line_coordinate);
    end = cellCenter(map, gate->cross_end + 0.5,
                     gate->line_coordinate);
  }
  gate->center_x = center.first;
  gate->center_y = center.second;
  gate->start_x = start.first;
  gate->start_y = start.second;
  gate->end_x = end.first;
  gate->end_y = end.second;
  gate->normal_yaw = positiveNormalYaw(map, gate->orientation);
}

std::vector<Gate> groupCandidates(
    const GridMap& map, const TopologyConfig& config,
    const std::vector<RawCandidate>& candidates,
    const GateOrientation orientation) {
  if (candidates.empty()) return {};

  cv::Mat centers = cv::Mat::zeros(map.height, map.width, CV_8U);
  for (const RawCandidate& candidate : candidates) {
    const int x = orientation == GateOrientation::kVertical
                      ? candidate.axial
                      : candidate.cross_center;
    const int y = orientation == GateOrientation::kVertical
                      ? candidate.cross_center
                      : candidate.axial;
    centers.at<std::uint8_t>(y, x) = 255U;
  }

  cv::Mat labels;
  const int component_count =
      cv::connectedComponents(centers, labels, 8, CV_32S);
  std::vector<std::vector<const RawCandidate*>> groups(
      static_cast<std::size_t>(component_count));
  for (const RawCandidate& candidate : candidates) {
    const int x = orientation == GateOrientation::kVertical
                      ? candidate.axial
                      : candidate.cross_center;
    const int y = orientation == GateOrientation::kVertical
                      ? candidate.cross_center
                      : candidate.axial;
    const int label = labels.at<int>(y, x);
    if (label > 0) groups[static_cast<std::size_t>(label)].push_back(&candidate);
  }

  const int maximum_depth_cells = std::max(
      1, static_cast<int>(std::ceil(config.maximum_wall_thickness /
                                    map.resolution)));
  std::vector<Gate> gates;
  for (std::size_t group_index = 1; group_index < groups.size(); ++group_index) {
    const auto& group = groups[group_index];
    if (group.empty()) continue;
    int axial_minimum = std::numeric_limits<int>::max();
    int axial_maximum = std::numeric_limits<int>::min();
    for (const RawCandidate* candidate : group) {
      axial_minimum = std::min(axial_minimum, candidate->axial);
      axial_maximum = std::max(axial_maximum, candidate->axial);
    }
    const int depth_cells = axial_maximum - axial_minimum + 1;
    if (depth_cells > maximum_depth_cells) continue;

    const double axial_center = 0.5 * (axial_minimum + axial_maximum);
    const RawCandidate* selected = *std::min_element(
        group.begin(), group.end(),
        [axial_center](const RawCandidate* left,
                       const RawCandidate* right) {
          if (left->width_cells != right->width_cells)
            return left->width_cells < right->width_cells;
          return std::abs(left->axial - axial_center) <
                 std::abs(right->axial - axial_center);
        });

    Gate gate;
    gate.type = GateType::kDoorway;
    gate.role = GateRole::kGeneric;
    gate.state = GateState::kConfirmed;
    gate.orientation = orientation;
    gate.line_coordinate = selected->axial;
    gate.cross_start = selected->cross_start;
    gate.cross_end = selected->cross_end;
    gate.axial_minimum = axial_minimum;
    gate.axial_maximum = axial_maximum;
    gate.width = selected->width_cells * map.resolution;
    gate.depth = depth_cells * map.resolution;
    setGateGeometry(map, &gate);
    gates.push_back(gate);
  }
  return gates;
}

double lineAngleDifference(const double left, const double right) {
  double difference = std::fmod(std::abs(left - right), M_PI);
  if (difference > 0.5 * M_PI) difference = M_PI - difference;
  return difference;
}

WallEvidence measureWallSupport(const GridMap& map,
                                const TopologyConfig& config,
                                const Masks& masks, const Gate& gate,
                                const bool positive_side) {
  WallEvidence evidence;
  const int required_steps = std::max(
      1, static_cast<int>(std::ceil(config.minimum_wall_length /
                                    map.resolution)));
  const int maximum_missing_run = std::max(
      0, static_cast<int>(std::ceil(config.maximum_wall_support_gap /
                                    map.resolution)));
  const double physical_tolerance =
      std::max(config.collinear_tolerance, 2.5 * map.resolution);
  const int normal_radius = std::max(
      1, static_cast<int>(std::ceil(physical_tolerance / map.resolution)));
  const int axial_center =
      static_cast<int>(std::lround(0.5 *
                                   (gate.axial_minimum + gate.axial_maximum)));

  std::vector<cv::Point2d> points;
  int occupied_steps = 0;
  int current_missing_run = 0;
  int longest_missing_run = 0;
  for (int step = 1; step <= required_steps; ++step) {
    const int cross = positive_side ? gate.cross_end + step
                                    : gate.cross_start - step;
    bool occupied_step = false;
    for (int offset = -normal_radius; offset <= normal_radius; ++offset) {
      const int axial = axial_center + offset;
      const int x = gate.orientation == GateOrientation::kVertical
                        ? axial
                        : cross;
      const int y = gate.orientation == GateOrientation::kVertical
                        ? cross
                        : axial;
      if (!inside(map, x, y) || !maskValue(masks.occupied, x, y)) continue;
      occupied_step = true;
      points.emplace_back(static_cast<double>(x), static_cast<double>(y));
    }
    if (occupied_step) {
      ++occupied_steps;
      current_missing_run = 0;
    } else {
      ++current_missing_run;
      longest_missing_run = std::max(longest_missing_run,
                                     current_missing_run);
    }
  }

  evidence.occupied_ratio =
      static_cast<double>(occupied_steps) / required_steps;
  if (evidence.occupied_ratio < config.wall_support_occupancy_ratio ||
      longest_missing_run > maximum_missing_run || points.size() < 6U) {
    return evidence;
  }

  double mean_x = 0.0;
  double mean_y = 0.0;
  for (const cv::Point2d& point : points) {
    mean_x += point.x;
    mean_y += point.y;
  }
  mean_x /= points.size();
  mean_y /= points.size();
  double xx = 0.0;
  double xy = 0.0;
  double yy = 0.0;
  for (const cv::Point2d& point : points) {
    const double dx = point.x - mean_x;
    const double dy = point.y - mean_y;
    xx += dx * dx;
    xy += dx * dy;
    yy += dy * dy;
  }
  xx /= points.size();
  xy /= points.size();
  yy /= points.size();
  const double half_trace = 0.5 * (xx + yy);
  const double discriminant =
      std::sqrt(std::max(0.0, 0.25 * (xx - yy) * (xx - yy) + xy * xy));
  const double lambda_max = half_trace + discriminant;
  const double lambda_min = std::max(1e-6, half_trace - discriminant);
  evidence.elongation = lambda_max / lambda_min;
  evidence.angle = 0.5 * std::atan2(2.0 * xy, xx - yy);
  evidence.normal_coordinate =
      gate.orientation == GateOrientation::kVertical ? mean_x : mean_y;
  evidence.minimum_normal_coordinate = std::numeric_limits<double>::infinity();
  evidence.maximum_normal_coordinate =
      -std::numeric_limits<double>::infinity();
  for (const cv::Point2d& point : points) {
    const double normal = gate.orientation == GateOrientation::kVertical
                              ? point.x
                              : point.y;
    evidence.minimum_normal_coordinate =
        std::min(evidence.minimum_normal_coordinate, normal);
    evidence.maximum_normal_coordinate =
        std::max(evidence.maximum_normal_coordinate, normal);
  }

  const double expected_angle =
      gate.orientation == GateOrientation::kVertical ? 0.5 * M_PI : 0.0;
  const double tolerance = config.wall_angle_tolerance_deg * M_PI / 180.0;
  evidence.valid =
      evidence.elongation >= config.minimum_wall_elongation &&
      lineAngleDifference(evidence.angle, expected_angle) <= tolerance;
  return evidence;
}

bool gapEvidenceIsValid(const GridMap& map, const TopologyConfig& config,
                        const Gate& gate, double* free_ratio_out) {
  int free_cells = 0;
  int occupied_cells = 0;
  int unknown_cells = 0;
  for (int axial = gate.axial_minimum; axial <= gate.axial_maximum; ++axial) {
    for (int cross = gate.cross_start; cross <= gate.cross_end; ++cross) {
      const int x = gate.orientation == GateOrientation::kVertical
                        ? axial
                        : cross;
      const int y = gate.orientation == GateOrientation::kVertical
                        ? cross
                        : axial;
      if (!inside(map, x, y)) {
        ++unknown_cells;
        continue;
      }
      switch (classifyCell(map.data[indexOf(map, x, y)], config)) {
        case CellType::kFree:
          ++free_cells;
          break;
        case CellType::kOccupied:
          ++occupied_cells;
          break;
        case CellType::kUnknown:
          ++unknown_cells;
          break;
      }
    }
  }
  const int total = free_cells + occupied_cells + unknown_cells;
  if (total <= 0) return false;
  const double free_ratio = static_cast<double>(free_cells) / total;
  const double occupied_ratio = static_cast<double>(occupied_cells) / total;
  const double unknown_ratio = static_cast<double>(unknown_cells) / total;
  if (free_ratio_out != nullptr) *free_ratio_out = free_ratio;
  return free_ratio >= config.minimum_gap_free_ratio &&
         occupied_ratio <= config.maximum_gap_occupied_ratio &&
         unknown_ratio <= config.maximum_gap_unknown_ratio;
}

bool doorwayHasStrongEvidence(const GridMap& map,
                              const TopologyConfig& config,
                              const Masks& masks, Gate* gate) {
  const WallEvidence negative =
      measureWallSupport(map, config, masks, *gate, false);
  const WallEvidence positive =
      measureWallSupport(map, config, masks, *gate, true);
  if (!negative.valid || !positive.valid) return false;

  const double angle_tolerance =
      config.wall_angle_tolerance_deg * M_PI / 180.0;
  if (lineAngleDifference(negative.angle, positive.angle) > angle_tolerance)
    return false;

  const double collinear_tolerance_cells =
      std::max(config.collinear_tolerance, 2.5 * map.resolution) /
      map.resolution;
  if (std::abs(negative.normal_coordinate - positive.normal_coordinate) >
      collinear_tolerance_cells) {
    return false;
  }

  // Infer the actually observed wall thickness from both supporting wall
  // patches.  This prevents a single free scan line from confirming a door
  // while the rest of the putative opening is still UNKNOWN.
  gate->axial_minimum = static_cast<int>(std::floor(std::min(
      negative.minimum_normal_coordinate,
      positive.minimum_normal_coordinate)));
  gate->axial_maximum = static_cast<int>(std::ceil(std::max(
      negative.maximum_normal_coordinate,
      positive.maximum_normal_coordinate)));
  gate->depth =
      (gate->axial_maximum - gate->axial_minimum + 1) * map.resolution;
  if (gate->depth > config.maximum_wall_thickness + map.resolution) return false;
  gate->line_coordinate =
      (gate->axial_minimum + gate->axial_maximum) / 2;
  setGateGeometry(map, gate);

  double free_ratio = 0.0;
  if (!gapEvidenceIsValid(map, config, *gate, &free_ratio)) return false;

  const double support_score =
      0.5 * (negative.occupied_ratio + positive.occupied_ratio);
  const double alignment_error =
      lineAngleDifference(negative.angle, positive.angle);
  const double alignment_score =
      1.0 - std::min(1.0, alignment_error /
                              std::max(1e-6, angle_tolerance));
  gate->confidence = std::clamp(0.55 + 0.20 * support_score +
                                    0.15 * free_ratio +
                                    0.10 * alignment_score,
                                0.0, 1.0);
  return true;
}

bool samePhysicalDoor(const Gate& left, const Gate& right,
                      const TopologyConfig& config) {
  if (left.orientation != right.orientation) return false;
  const double dx = left.center_x - right.center_x;
  const double dy = left.center_y - right.center_y;
  return dx * dx + dy * dy <=
             config.doorway_merge_distance * config.doorway_merge_distance &&
         std::abs(left.width - right.width) <=
             config.doorway_merge_width_tolerance;
}

std::vector<Gate> mergeDuplicateDoors(std::vector<Gate> gates,
                                      const TopologyConfig& config) {
  std::sort(gates.begin(), gates.end(), [](const Gate& left,
                                           const Gate& right) {
    return left.confidence > right.confidence;
  });
  std::vector<Gate> merged;
  for (const Gate& candidate : gates) {
    const bool duplicate = std::any_of(
        merged.begin(), merged.end(), [&](const Gate& kept) {
          return samePhysicalDoor(candidate, kept, config);
        });
    if (!duplicate) merged.push_back(candidate);
  }
  std::sort(merged.begin(), merged.end(), [](const Gate& left,
                                             const Gate& right) {
    if (left.center_y != right.center_y) return left.center_y < right.center_y;
    return left.center_x < right.center_x;
  });
  for (std::size_t index = 0; index < merged.size(); ++index)
    merged[index].id = static_cast<int>(index + 1U);
  return merged;
}

void applyDoorCuts(const GridMap& map, const TopologyConfig& config,
                   const std::vector<Gate>& gates, cv::Mat* walkable) {
  const int extension_cells = std::max(
      0, static_cast<int>(std::ceil(config.cut_endpoint_extension /
                                    map.resolution)));
  const auto extendTowardWall = [&](const Gate& gate, int cross,
                                    const int direction) {
    for (int step = 0; step < extension_cells; ++step,
             cross += direction) {
      const int x = gate.orientation == GateOrientation::kVertical
                        ? gate.line_coordinate
                        : cross;
      const int y = gate.orientation == GateOrientation::kVertical
                        ? cross
                        : gate.line_coordinate;
      if (!inside(map, x, y)) break;
      const std::int8_t value = map.data[indexOf(map, x, y)];
      // Only known FREE cells may be added to the virtual cut.  UNKNOWN and
      // intermediate cost values stop the extension; neither is a wall.
      if (value < 0 || value > config.free_threshold) break;
      if (value >= config.occupied_threshold) break;
      walkable->at<std::uint8_t>(y, x) = 0U;
    }
  };
  for (const Gate& gate : gates) {
    if (gate.state != GateState::kConfirmed ||
        gate.type != GateType::kDoorway) {
      continue;
    }
    if (gate.orientation == GateOrientation::kVertical) {
      for (int y = gate.cross_start - extension_cells;
           y <= gate.cross_end + extension_cells; ++y) {
        if (inside(map, gate.line_coordinate, y))
          walkable->at<std::uint8_t>(y, gate.line_coordinate) = 0U;
      }
      extendTowardWall(gate, gate.cross_start - 1, -1);
      extendTowardWall(gate, gate.cross_end + 1, 1);
    } else {
      for (int x = gate.cross_start - extension_cells;
           x <= gate.cross_end + extension_cells; ++x) {
        if (inside(map, x, gate.line_coordinate))
          walkable->at<std::uint8_t>(gate.line_coordinate, x) = 0U;
      }
      extendTowardWall(gate, gate.cross_start - 1, -1);
      extendTowardWall(gate, gate.cross_end + 1, 1);
    }
  }
}

int labelOnGateSide(const GridMap& map, const std::vector<int>& labels,
                    const cv::Mat& walkable, const Gate& gate,
                    const bool positive_side) {
  const int cross_center = (gate.cross_start + gate.cross_end) / 2;
  const int maximum_depth = std::max(
      6, static_cast<int>(std::ceil(0.6 / map.resolution)));
  for (int depth = 1; depth <= maximum_depth; ++depth) {
    const int axial = positive_side ? gate.axial_maximum + depth
                                    : gate.axial_minimum - depth;
    for (int lateral = 0; lateral <= 2; ++lateral) {
      for (const int sign : {-1, 1}) {
        if (lateral == 0 && sign < 0) continue;
        const int cross = cross_center + sign * lateral;
        const int x = gate.orientation == GateOrientation::kVertical
                          ? axial
                          : cross;
        const int y = gate.orientation == GateOrientation::kVertical
                          ? cross
                          : axial;
        if (!inside(map, x, y) || !maskValue(walkable, x, y)) continue;
        const int label = labels[indexOf(map, x, y)];
        if (label > 0) return label;
      }
    }
  }
  return 0;
}

}  // namespace

bool validGrid(const GridMap& map) {
  return map.width > 0 && map.height > 0 && map.resolution > 0.0 &&
         map.data.size() == static_cast<std::size_t>(map.width) *
                                static_cast<std::size_t>(map.height);
}

std::vector<Gate> detectGates(const GridMap& map,
                              const TopologyConfig& config) {
  if (!validGrid(map)) return {};
  const Masks masks = buildMasks(map, config);
  const auto vertical_candidates = extractCandidates(
      map, config, masks, GateOrientation::kVertical);
  const auto horizontal_candidates = extractCandidates(
      map, config, masks, GateOrientation::kHorizontal);
  std::vector<Gate> gates = groupCandidates(
      map, config, vertical_candidates, GateOrientation::kVertical);
  std::vector<Gate> horizontal = groupCandidates(
      map, config, horizontal_candidates, GateOrientation::kHorizontal);
  gates.insert(gates.end(), horizontal.begin(), horizontal.end());

  gates.erase(
      std::remove_if(gates.begin(), gates.end(),
                     [&](Gate& gate) {
                       return !doorwayHasStrongEvidence(map, config, masks,
                                                        &gate);
                     }),
      gates.end());
  return mergeDuplicateDoors(std::move(gates), config);
}

TopologyResult segmentRegions(const GridMap& map,
                              const TopologyConfig& config,
                              const std::vector<Gate>& gates) {
  TopologyResult result;
  result.gates = gates;
  if (!validGrid(map)) return result;

  const Masks masks = buildMasks(map, config);
  cv::Mat walkable = masks.free.clone();
  applyDoorCuts(map, config, gates, &walkable);
  result.region_labels.assign(map.data.size(), 0);

  constexpr int kDx[4] = {1, -1, 0, 0};
  constexpr int kDy[4] = {0, 0, 1, -1};
  int next_label = 0;
  for (int start_y = 0; start_y < map.height; ++start_y) {
    for (int start_x = 0; start_x < map.width; ++start_x) {
      const std::size_t start_index = indexOf(map, start_x, start_y);
      if (!maskValue(walkable, start_x, start_y) ||
          result.region_labels[start_index] != 0) {
        continue;
      }
      ++next_label;
      std::deque<std::pair<int, int>> queue;
      queue.emplace_back(start_x, start_y);
      result.region_labels[start_index] = next_label;
      int count = 0;
      double sum_x = 0.0;
      double sum_y = 0.0;
      while (!queue.empty()) {
        const auto cell = queue.front();
        queue.pop_front();
        ++count;
        const auto world = cellCenter(map, cell.first, cell.second);
        sum_x += world.first;
        sum_y += world.second;
        for (int direction = 0; direction < 4; ++direction) {
          const int x = cell.first + kDx[direction];
          const int y = cell.second + kDy[direction];
          if (!inside(map, x, y) || !maskValue(walkable, x, y)) continue;
          const std::size_t neighbor = indexOf(map, x, y);
          if (result.region_labels[neighbor] != 0) continue;
          result.region_labels[neighbor] = next_label;
          queue.emplace_back(x, y);
        }
      }
      Region region;
      region.id = next_label;
      region.type = RegionType::kCommon;
      region.cell_count = count;
      region.area = count * map.resolution * map.resolution;
      region.centroid_x = count > 0 ? sum_x / count : 0.0;
      region.centroid_y = count > 0 ? sum_y / count : 0.0;
      result.regions.push_back(region);
    }
  }

  std::vector<bool> valid(static_cast<std::size_t>(next_label + 1), false);
  for (const Region& region : result.regions) {
    if (region.area >= config.minimum_region_area)
      valid[static_cast<std::size_t>(region.id)] = true;
  }
  for (int& label : result.region_labels) {
    if (label > 0 && !valid[static_cast<std::size_t>(label)]) label = 0;
  }
  result.regions.erase(
      std::remove_if(result.regions.begin(), result.regions.end(),
                     [&](const Region& region) {
                       return !valid[static_cast<std::size_t>(region.id)];
                     }),
      result.regions.end());

  for (Gate& gate : result.gates) {
    gate.role = GateRole::kRegionBoundary;
    gate.region_a = labelOnGateSide(map, result.region_labels, walkable,
                                    gate, false);
    gate.region_b = labelOnGateSide(map, result.region_labels, walkable,
                                    gate, true);
  }
  return result;
}

TopologyResult buildTopology(const GridMap& map,
                             const TopologyConfig& config) {
  return segmentRegions(map, config, detectGates(map, config));
}

void classifyRegionsByConnectivity(TopologyResult* result,
                                   const int root_region_id) {
  if (result == nullptr) return;
  std::unordered_map<int, std::unordered_set<int>> neighbors;
  for (const Region& region : result->regions) neighbors[region.id];
  for (const Gate& gate : result->gates) {
    if (gate.region_a <= 0 || gate.region_b <= 0 ||
        gate.region_a == gate.region_b) {
      continue;
    }
    neighbors[gate.region_a].insert(gate.region_b);
    neighbors[gate.region_b].insert(gate.region_a);
  }

  // The first region reached through a confirmed doorway from the birth
  // region is the public/main-entrance side.  It is COMMON by definition,
  // regardless of its current graph degree.  This prevents a one-door hall
  // from being relabelled ROOM merely because it has only one observed gate.
  std::unordered_set<int> main_entrance_regions;
  if (root_region_id > 0) {
    const auto root_neighbors = neighbors.find(root_region_id);
    if (root_neighbors != neighbors.end()) {
      main_entrance_regions = root_neighbors->second;
    }
  }

  for (Region& region : result->regions) {
    if (region.id == root_region_id && root_region_id > 0) {
      region.type = RegionType::kRoot;
      continue;
    }
    if (main_entrance_regions.count(region.id) != 0U) {
      region.type = RegionType::kCommon;
      continue;
    }
    const std::size_t degree = neighbors[region.id].size();
    region.type = degree == 1U ? RegionType::kRoom : RegionType::kCommon;
  }
}

}  // namespace competition_topology
