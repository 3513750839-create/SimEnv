#include "competition_topology/topology_map.h"

#include <competition_topology/RegionEdge.h>
#include <competition_topology/RegionGraph.h>
#include <competition_topology/RegionLabelMap.h>
#include <competition_topology/RegionNode.h>
#include <competition_topology/TopologyPortal.h>
#include <geometry_msgs/PoseArray.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <std_msgs/ColorRGBA.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace competition_topology {
namespace {

constexpr std::uint8_t kRegionRootValue = 2U;

double yawFromQuaternion(const geometry_msgs::Quaternion& value) {
  const double sin_yaw = 2.0 * (value.w * value.z + value.x * value.y);
  const double cos_yaw =
      1.0 - 2.0 * (value.y * value.y + value.z * value.z);
  return std::atan2(sin_yaw, cos_yaw);
}

geometry_msgs::Point worldPoint(const GridMap& map, const double cell_x,
                                const double cell_y, const double z) {
  const double local_x = (cell_x + 0.5) * map.resolution;
  const double local_y = (cell_y + 0.5) * map.resolution;
  const double cosine = std::cos(map.origin_yaw);
  const double sine = std::sin(map.origin_yaw);
  geometry_msgs::Point point;
  point.x = map.origin_x + cosine * local_x - sine * local_y;
  point.y = map.origin_y + sine * local_x + cosine * local_y;
  point.z = z;
  return point;
}

std_msgs::ColorRGBA regionColor(const int id, const float alpha = 0.72F) {
  const double hue = std::fmod(id * 0.618033988749895, 1.0) * 6.0;
  const int sector = static_cast<int>(std::floor(hue));
  const double fraction = hue - sector;
  const double value = 0.95;
  const double saturation = 0.68;
  const double p = value * (1.0 - saturation);
  const double q = value * (1.0 - saturation * fraction);
  const double t = value * (1.0 - saturation * (1.0 - fraction));
  double red = value;
  double green = t;
  double blue = p;
  switch (sector % 6) {
    case 1:
      red = q;
      green = value;
      break;
    case 2:
      red = p;
      green = value;
      blue = t;
      break;
    case 3:
      red = p;
      green = q;
      blue = value;
      break;
    case 4:
      red = t;
      green = p;
      blue = value;
      break;
    case 5:
      green = p;
      blue = q;
      break;
    default:
      blue = p;
      break;
  }
  std_msgs::ColorRGBA color;
  color.r = static_cast<float>(red);
  color.g = static_cast<float>(green);
  color.b = static_cast<float>(blue);
  color.a = alpha;
  return color;
}

bool sameGeometry(const GridMap& left, const GridMap& right) {
  return left.width == right.width && left.height == right.height &&
         std::abs(left.resolution - right.resolution) < 1e-9 &&
         std::abs(left.origin_x - right.origin_x) < 1e-6 &&
         std::abs(left.origin_y - right.origin_y) < 1e-6 &&
         std::abs(left.origin_yaw - right.origin_yaw) < 1e-6;
}

double squaredDistance(const Gate& left, const Gate& right) {
  const double dx = left.center_x - right.center_x;
  const double dy = left.center_y - right.center_y;
  return dx * dx + dy * dy;
}

const char* regionTypeName(const RegionType type) {
  switch (type) {
    case RegionType::kRoot:
      return "ROOT";
    case RegionType::kRoom:
      return "ROOM";
    case RegionType::kCommon:
    default:
      return "COMMON";
  }
}

struct GateTrack {
  int id = 0;
  Gate gate;
  int confirmations = 0;
  int missed_updates = 0;
  ros::Time first_seen;
  ros::Time last_seen;
};

struct FloorState {
  nav_msgs::OccupancyGrid::ConstPtr pending_map;
  bool dirty = false;
  bool has_geometry = false;
  GridMap geometry;
  std::vector<GateTrack> gate_tracks;
  std::vector<int> previous_region_labels;
  int next_gate_id = 1;
  int next_region_id = 1;
  TopologyResult result;
  std::string frame_id = "map";
};

}  // namespace

class TopologyMapNode {
 public:
  TopologyMapNode() : private_node_handle_("~") {
    loadParameters();
    const std::array<std::string, 3> default_map_topics = {
        "/competition_slam/global_costmap_map",
        "/competition_slam/floor_1/global_costmap_map",
        "/competition_slam/floor_2/global_costmap_map"};
    const std::array<std::string, 3> default_region_topics = {
        "/competition_topology/floor_0/region_map",
        "/competition_topology/floor_1/region_map",
        "/competition_topology/floor_2/region_map"};
    const std::array<std::string, 3> default_gateway_topics = {
        "/competition_topology/floor_0/gateways",
        "/competition_topology/floor_1/gateways",
        "/competition_topology/floor_2/gateways"};
    const std::array<std::string, 3> default_label_topics = {
        "/competition_topology/floor_0/region_labels",
        "/competition_topology/floor_1/region_labels",
        "/competition_topology/floor_2/region_labels"};
    const std::array<std::string, 3> default_graph_topics = {
        "/competition_topology/floor_0/region_graph",
        "/competition_topology/floor_1/region_graph",
        "/competition_topology/floor_2/region_graph"};

    for (std::size_t floor = 0; floor < floors_.size(); ++floor) {
      const std::string prefix = "floor_" + std::to_string(floor) + "_";
      const std::string map_topic = parameter<std::string>(
          prefix + "map_topic", default_map_topics[floor]);
      const std::string region_topic = parameter<std::string>(
          prefix + "region_topic", default_region_topics[floor]);
      const std::string gateway_topic = parameter<std::string>(
          prefix + "gateway_topic", default_gateway_topics[floor]);
      const std::string label_topic = parameter<std::string>(
          prefix + "region_label_topic", default_label_topics[floor]);
      const std::string graph_topic = parameter<std::string>(
          prefix + "graph_topic", default_graph_topics[floor]);
      map_subscribers_[floor] = node_handle_.subscribe<nav_msgs::OccupancyGrid>(
          map_topic, 1,
          [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
            floors_[floor].pending_map = message;
            floors_[floor].dirty = true;
          });
      region_publishers_[floor] =
          node_handle_.advertise<nav_msgs::OccupancyGrid>(region_topic, 1, true);
      gateway_publishers_[floor] =
          node_handle_.advertise<geometry_msgs::PoseArray>(gateway_topic, 1,
                                                           true);
      label_publishers_[floor] =
          node_handle_.advertise<competition_topology::RegionLabelMap>(
              label_topic, 1, true);
      graph_publishers_[floor] =
          node_handle_.advertise<competition_topology::RegionGraph>(
              graph_topic, 1, true);
    }
    marker_publisher_ = node_handle_.advertise<visualization_msgs::MarkerArray>(
        marker_topic_, 1, true);
    status_publisher_ =
        node_handle_.advertise<std_msgs::String>(status_topic_, 1, true);
    timer_ = node_handle_.createWallTimer(
        ros::WallDuration(std::max(0.05, update_period_)),
        &TopologyMapNode::timerCallback, this);
    ROS_INFO("纯门洞拓扑节点已启动：双墙强证据单帧确认，区域显示保留。");
  }

 private:
  template <typename T>
  T parameter(const std::string& name, const T& fallback) {
    T value = fallback;
    private_node_handle_.param(name, value, fallback);
    return value;
  }

  void loadParameters() {
    config_.free_threshold = parameter<int>("free_threshold", 20);
    config_.occupied_threshold = parameter<int>("occupied_threshold", 65);
    config_.minimum_gate_width =
        parameter<double>("minimum_gate_width", 0.55);
    config_.maximum_doorway_width =
        parameter<double>("maximum_doorway_width", 2.05);
    config_.maximum_wall_thickness =
        parameter<double>("maximum_wall_thickness", 0.45);
    config_.minimum_wall_length =
        parameter<double>("minimum_wall_length", 2.0);
    config_.wall_support_occupancy_ratio =
        parameter<double>("wall_support_occupancy_ratio", 0.85);
    config_.maximum_wall_support_gap =
        parameter<double>("maximum_wall_support_gap", 0.15);
    config_.minimum_wall_elongation =
        parameter<double>("minimum_wall_elongation", 4.0);
    config_.wall_angle_tolerance_deg =
        parameter<double>("wall_angle_tolerance_deg", 12.0);
    config_.collinear_tolerance =
        parameter<double>("collinear_tolerance", 0.12);
    config_.minimum_gap_free_ratio =
        parameter<double>("minimum_gap_free_ratio", 0.80);
    config_.maximum_gap_unknown_ratio =
        parameter<double>("maximum_gap_unknown_ratio", 0.10);
    config_.maximum_gap_occupied_ratio =
        parameter<double>("maximum_gap_occupied_ratio", 0.03);
    config_.doorway_merge_distance =
        parameter<double>("doorway_merge_distance", 0.35);
    config_.doorway_merge_width_tolerance =
        parameter<double>("doorway_merge_width_tolerance", 0.30);
    config_.minimum_region_area =
        parameter<double>("minimum_region_area", 2.0);
    config_.cut_endpoint_extension =
        parameter<double>("cut_endpoint_extension", 0.60);
    root_floor_id_ = parameter<int>("root_floor_id", 0);
    root_x_ = parameter<double>("root_x", 0.0);
    root_y_ = parameter<double>("root_y", -3.2);
    root_search_radius_ = parameter<double>("root_search_radius", 1.0);

    update_period_ = parameter<double>("update_period", 0.25);
    gate_confirmation_updates_ =
        parameter<int>("gate_confirmation_updates", 1);
    gate_maximum_missed_updates_ =
        parameter<int>("gate_maximum_missed_updates", 3);
    gate_match_distance_ = parameter<double>("gate_match_distance", 0.35);
    region_overlap_ratio_ = parameter<double>("region_overlap_ratio", 0.20);
    visualization_stride_ = parameter<int>("visualization_stride", 2);
    region_circle_diameter_ =
        parameter<double>("region_circle_diameter", 0.50);
    topology_connection_width_ =
        parameter<double>("topology_connection_width", 0.07);
    marker_topic_ = parameter<std::string>(
        "marker_topic", "/competition_topology/markers");
    status_topic_ = parameter<std::string>(
        "status_topic", "/competition_topology/status");
    floor_z_[0] = parameter<double>("floor_0_z", 0.0);
    floor_z_[1] = parameter<double>("floor_1_z", 2.6);
    floor_z_[2] = parameter<double>("floor_2_z", 5.2);

    config_.minimum_gate_width = std::max(0.10, config_.minimum_gate_width);
    config_.maximum_doorway_width = std::max(
        config_.minimum_gate_width, config_.maximum_doorway_width);
    config_.maximum_wall_thickness =
        std::max(0.05, config_.maximum_wall_thickness);
    config_.minimum_wall_length = std::max(0.20, config_.minimum_wall_length);
    config_.wall_support_occupancy_ratio = std::clamp(
        config_.wall_support_occupancy_ratio, 0.0, 1.0);
    config_.maximum_wall_support_gap =
        std::max(0.0, config_.maximum_wall_support_gap);
    config_.minimum_wall_elongation =
        std::max(1.0, config_.minimum_wall_elongation);
    config_.wall_angle_tolerance_deg = std::clamp(
        config_.wall_angle_tolerance_deg, 0.0, 45.0);
    config_.collinear_tolerance =
        std::max(0.01, config_.collinear_tolerance);
    config_.minimum_gap_free_ratio =
        std::clamp(config_.minimum_gap_free_ratio, 0.0, 1.0);
    config_.maximum_gap_unknown_ratio =
        std::clamp(config_.maximum_gap_unknown_ratio, 0.0, 1.0);
    config_.maximum_gap_occupied_ratio =
        std::clamp(config_.maximum_gap_occupied_ratio, 0.0, 1.0);
    config_.doorway_merge_distance =
        std::max(0.05, config_.doorway_merge_distance);
    config_.doorway_merge_width_tolerance =
        std::max(0.01, config_.doorway_merge_width_tolerance);
    config_.minimum_region_area = std::max(0.0, config_.minimum_region_area);
    config_.cut_endpoint_extension =
        std::max(0.0, config_.cut_endpoint_extension);
    root_floor_id_ = std::clamp(root_floor_id_, 0, 2);
    root_search_radius_ = std::max(0.0, root_search_radius_);
    update_period_ = std::max(0.05, update_period_);
    gate_confirmation_updates_ = std::max(1, gate_confirmation_updates_);
    gate_maximum_missed_updates_ =
        std::max(0, gate_maximum_missed_updates_);
    gate_match_distance_ = std::max(0.05, gate_match_distance_);
    region_overlap_ratio_ = std::clamp(region_overlap_ratio_, 0.0, 1.0);
    visualization_stride_ = std::max(1, visualization_stride_);
    region_circle_diameter_ = std::max(0.10, region_circle_diameter_);
    topology_connection_width_ =
        std::max(0.01, topology_connection_width_);
  }

  GridMap convertMap(const nav_msgs::OccupancyGrid& message) const {
    GridMap map;
    map.width = static_cast<int>(message.info.width);
    map.height = static_cast<int>(message.info.height);
    map.resolution = message.info.resolution;
    map.origin_x = message.info.origin.position.x;
    map.origin_y = message.info.origin.position.y;
    map.origin_yaw = yawFromQuaternion(message.info.origin.orientation);
    map.data = message.data;
    return map;
  }

  void resetFloor(FloorState* state, const GridMap& geometry) {
    state->has_geometry = true;
    state->geometry = geometry;
    state->gate_tracks.clear();
    state->previous_region_labels.clear();
    state->next_gate_id = 1;
    state->next_region_id = 1;
    state->result = TopologyResult();
  }

  std::vector<Gate> stabilizeGates(FloorState* state,
                                   const std::vector<Gate>& detections) {
    const ros::Time now = ros::Time::now();
    std::vector<bool> matched(detections.size(), false);
    const double maximum_distance_squared =
        gate_match_distance_ * gate_match_distance_;
    for (GateTrack& track : state->gate_tracks) {
      std::size_t best = detections.size();
      double best_distance = maximum_distance_squared;
      for (std::size_t index = 0; index < detections.size(); ++index) {
        if (matched[index] ||
            detections[index].orientation != track.gate.orientation ||
            std::abs(detections[index].width - track.gate.width) >
                config_.doorway_merge_width_tolerance) {
          continue;
        }
        const double distance = squaredDistance(track.gate, detections[index]);
        if (distance <= best_distance) {
          best_distance = distance;
          best = index;
        }
      }
      if (best < detections.size()) {
        const int id = track.id;
        track.gate = detections[best];
        track.gate.id = id;
        track.confirmations = std::min(track.confirmations + 1, 1000000);
        track.missed_updates = 0;
        track.last_seen = now;
        matched[best] = true;
      } else {
        ++track.missed_updates;
      }
    }
    for (std::size_t index = 0; index < detections.size(); ++index) {
      if (matched[index]) continue;
      GateTrack track;
      track.id = state->next_gate_id++;
      track.gate = detections[index];
      track.gate.id = track.id;
      track.confirmations = 1;
      track.first_seen = now;
      track.last_seen = now;
      state->gate_tracks.push_back(track);
    }
    state->gate_tracks.erase(
        std::remove_if(state->gate_tracks.begin(), state->gate_tracks.end(),
                       [&](const GateTrack& track) {
                         return track.missed_updates >
                                gate_maximum_missed_updates_;
                       }),
        state->gate_tracks.end());

    std::vector<Gate> stable;
    for (const GateTrack& track : state->gate_tracks) {
      if (track.confirmations >= gate_confirmation_updates_)
        stable.push_back(track.gate);
    }
    return stable;
  }

  void stabilizeRegionIds(FloorState* state, TopologyResult* result) {
    if (result->regions.empty()) {
      state->previous_region_labels = result->region_labels;
      return;
    }
    std::map<std::pair<int, int>, int> overlap;
    if (state->previous_region_labels.size() == result->region_labels.size()) {
      for (std::size_t index = 0; index < result->region_labels.size(); ++index) {
        const int current = result->region_labels[index];
        const int previous = state->previous_region_labels[index];
        if (current > 0 && previous > 0) ++overlap[{current, previous}];
      }
    }

    std::unordered_map<int, int> remap;
    std::set<int> used_previous;
    std::vector<const Region*> ordered;
    for (const Region& region : result->regions) ordered.push_back(&region);
    std::sort(ordered.begin(), ordered.end(), [](const Region* left,
                                                 const Region* right) {
      return left->cell_count > right->cell_count;
    });
    for (const Region* region : ordered) {
      int best_previous = 0;
      int best_overlap = 0;
      for (const auto& item : overlap) {
        if (item.first.first != region->id ||
            used_previous.count(item.first.second) != 0U) {
          continue;
        }
        if (item.second > best_overlap) {
          best_overlap = item.second;
          best_previous = item.first.second;
        }
      }
      const double ratio = region->cell_count > 0
                               ? static_cast<double>(best_overlap) /
                                     region->cell_count
                               : 0.0;
      if (best_previous > 0 && ratio >= region_overlap_ratio_) {
        remap[region->id] = best_previous;
        used_previous.insert(best_previous);
        state->next_region_id =
            std::max(state->next_region_id, best_previous + 1);
      } else {
        remap[region->id] = state->next_region_id++;
      }
    }

    for (int& label : result->region_labels) {
      const auto found = remap.find(label);
      if (found != remap.end()) label = found->second;
    }
    for (Region& region : result->regions) region.id = remap[region.id];
    for (Gate& gate : result->gates) {
      const auto first = remap.find(gate.region_a);
      const auto second = remap.find(gate.region_b);
      if (first != remap.end()) gate.region_a = first->second;
      if (second != remap.end()) gate.region_b = second->second;
    }
    state->previous_region_labels = result->region_labels;
  }

  const GateTrack* trackForGate(const FloorState& state, const int id) const {
    const auto found = std::find_if(
        state.gate_tracks.begin(), state.gate_tracks.end(),
        [id](const GateTrack& track) { return track.id == id; });
    return found == state.gate_tracks.end() ? nullptr : &*found;
  }

  int rootRegionId(const std::size_t floor, const GridMap& map,
                   const TopologyResult& result) const {
    if (static_cast<int>(floor) != root_floor_id_ ||
        result.region_labels.size() != map.data.size()) {
      return 0;
    }
    const double dx = root_x_ - map.origin_x;
    const double dy = root_y_ - map.origin_y;
    const double cosine = std::cos(map.origin_yaw);
    const double sine = std::sin(map.origin_yaw);
    const double local_x = cosine * dx + sine * dy;
    const double local_y = -sine * dx + cosine * dy;
    const int requested_x = static_cast<int>(
        std::lround(local_x / map.resolution - 0.5));
    const int requested_y = static_cast<int>(
        std::lround(local_y / map.resolution - 0.5));
    const int radius = static_cast<int>(
        std::ceil(root_search_radius_ / map.resolution));

    int best_region = 0;
    int best_squared_distance = std::numeric_limits<int>::max();
    for (int y = requested_y - radius; y <= requested_y + radius; ++y) {
      for (int x = requested_x - radius; x <= requested_x + radius; ++x) {
        if (x < 0 || y < 0 || x >= map.width || y >= map.height) continue;
        const int squared_distance =
            (x - requested_x) * (x - requested_x) +
            (y - requested_y) * (y - requested_y);
        if (squared_distance > radius * radius ||
            squared_distance >= best_squared_distance) {
          continue;
        }
        const int region = result.region_labels[
            static_cast<std::size_t>(y) * map.width + x];
        if (region <= 0) continue;
        best_region = region;
        best_squared_distance = squared_distance;
      }
    }
    return best_region;
  }

  void processFloor(const std::size_t floor) {
    FloorState& state = floors_[floor];
    if (!state.dirty || state.pending_map == nullptr) return;
    const nav_msgs::OccupancyGrid::ConstPtr source = state.pending_map;
    state.dirty = false;
    const GridMap map = convertMap(*source);
    if (!validGrid(map)) return;
    if (!state.has_geometry || !sameGeometry(state.geometry, map))
      resetFloor(&state, map);
    else
      state.geometry = map;

    const std::vector<Gate> detections = detectGates(map, config_);
    const std::vector<Gate> stable = stabilizeGates(&state, detections);
    TopologyResult result = segmentRegions(map, config_, stable);
    stabilizeRegionIds(&state, &result);
    classifyRegionsByConnectivity(&result, rootRegionId(floor, map, result));
    state.result = std::move(result);
    state.frame_id = source->header.frame_id.empty() ? "map"
                                                      : source->header.frame_id;
    publishRegionMap(floor, *source, state.result);
    publishRegionLabels(floor, *source, state.result);
    publishRegionGraph(floor, state);
    publishGateways(floor, state);
    ROS_INFO_THROTTLE(
        2.0,
        "第 %zu 层纯门洞拓扑：%zu 个区域，%zu 个稳定门洞（本帧强候选 %zu）。",
        floor, state.result.regions.size(), state.result.gates.size(),
        detections.size());
  }

  void publishRegionMap(const std::size_t floor,
                        const nav_msgs::OccupancyGrid& source,
                        const TopologyResult& result) {
    nav_msgs::OccupancyGrid output = source;
    output.header.stamp = ros::Time::now();
    output.data.assign(source.data.size(), -1);
    for (std::size_t index = 0; index < output.data.size() &&
                                index < result.region_labels.size();
         ++index) {
      const int id = result.region_labels[index];
      if (id > 0) output.data[index] = static_cast<std::int8_t>(1 + (id - 1) % 100);
    }
    region_publishers_[floor].publish(output);
  }

  void publishRegionLabels(const std::size_t floor,
                           const nav_msgs::OccupancyGrid& source,
                           const TopologyResult& result) {
    competition_topology::RegionLabelMap output;
    output.header = source.header;
    output.header.stamp = ros::Time::now();
    output.info = source.info;
    output.labels.assign(result.region_labels.begin(),
                         result.region_labels.end());
    label_publishers_[floor].publish(output);
  }

  void publishRegionGraph(const std::size_t floor, const FloorState& state) {
    competition_topology::RegionGraph graph;
    graph.header.frame_id = state.frame_id;
    graph.header.stamp = ros::Time::now();
    graph.floor_id = static_cast<int>(floor);
    for (const Region& region : state.result.regions) {
      competition_topology::RegionNode node;
      node.region_id = region.id;
      node.type = competition_topology::RegionNode::TYPE_REAL;
      if (region.type == RegionType::kRoot)
        node.region_type = kRegionRootValue;
      else if (region.type == RegionType::kRoom)
        node.region_type = competition_topology::RegionNode::REGION_ROOM;
      else
        node.region_type = competition_topology::RegionNode::REGION_COMMON;
      node.area = static_cast<float>(region.area);
      node.centroid.x = region.centroid_x;
      node.centroid.y = region.centroid_y;
      node.exploration_state =
          competition_topology::RegionNode::EXPLORATION_UNKNOWN;
      node.confidence = 1.0F;
      graph.regions.push_back(node);
    }
    for (const Gate& gate : state.result.gates) {
      const GateTrack* track = trackForGate(state, gate.id);
      competition_topology::TopologyPortal portal;
      portal.id = static_cast<std::uint32_t>(gate.id);
      portal.floor_id = static_cast<int>(floor);
      portal.pose.position.x = gate.center_x;
      portal.pose.position.y = gate.center_y;
      portal.pose.orientation.z = std::sin(0.5 * gate.normal_yaw);
      portal.pose.orientation.w = std::cos(0.5 * gate.normal_yaw);
      portal.start.x = gate.start_x;
      portal.start.y = gate.start_y;
      portal.end.x = gate.end_x;
      portal.end.y = gate.end_y;
      portal.normal_yaw = static_cast<float>(gate.normal_yaw);
      portal.width = static_cast<float>(gate.width);
      portal.state = track != nullptr && track->missed_updates > 0
                         ? competition_topology::TopologyPortal::STATE_STALE
                         : competition_topology::TopologyPortal::STATE_CONFIRMED;
      portal.role = competition_topology::TopologyPortal::ROLE_REGION_BOUNDARY;
      portal.kind = competition_topology::TopologyPortal::KIND_DOORWAY;
      portal.upstream_region_id = gate.region_a;
      portal.downstream_region_id = gate.region_b;
      portal.virtual_region_id = 0;
      portal.confidence = static_cast<float>(gate.confidence);
      if (track != nullptr) {
        portal.first_seen = track->first_seen;
        portal.last_seen = track->last_seen;
      }
      graph.portals.push_back(portal);
      if (gate.region_a > 0 && gate.region_b > 0 &&
          gate.region_a != gate.region_b) {
        competition_topology::RegionEdge edge;
        edge.portal_id = portal.id;
        edge.region_a = gate.region_a;
        edge.region_b = gate.region_b;
        edge.boundary_role =
            competition_topology::TopologyPortal::ROLE_REGION_BOUNDARY;
        graph.edges.push_back(edge);
      }
    }
    graph_publishers_[floor].publish(graph);
  }

  void publishGateways(const std::size_t floor, const FloorState& state) {
    geometry_msgs::PoseArray output;
    output.header.frame_id = state.frame_id;
    output.header.stamp = ros::Time::now();
    for (const Gate& gate : state.result.gates) {
      geometry_msgs::Pose pose;
      pose.position.x = gate.center_x;
      pose.position.y = gate.center_y;
      pose.position.z = floor_z_[floor];
      pose.orientation.z = std::sin(0.5 * gate.normal_yaw);
      pose.orientation.w = std::cos(0.5 * gate.normal_yaw);
      output.poses.push_back(pose);
    }
    gateway_publishers_[floor].publish(output);
  }

  visualization_msgs::Marker markerBase(const FloorState& state,
                                         const std::string& name,
                                         const int id, const int type) const {
    visualization_msgs::Marker marker;
    marker.header.frame_id = state.frame_id;
    marker.header.stamp = ros::Time::now();
    marker.ns = name;
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  void appendFloorMarkers(const std::size_t floor,
                          visualization_msgs::MarkerArray* output) const {
    const FloorState& state = floors_[floor];
    if (!state.has_geometry || state.result.region_labels.empty()) return;
    const double z = floor_z_[floor];

    auto region_points = markerBase(
        state, "topology_regions", 1000 + static_cast<int>(floor),
        visualization_msgs::Marker::POINTS);
    region_points.scale.x = state.geometry.resolution * visualization_stride_;
    region_points.scale.y = region_points.scale.x;
    for (int y = 0; y < state.geometry.height; y += visualization_stride_) {
      for (int x = 0; x < state.geometry.width; x += visualization_stride_) {
        const std::size_t index =
            static_cast<std::size_t>(y) * state.geometry.width + x;
        const int id = state.result.region_labels[index];
        if (id <= 0) continue;
        region_points.points.push_back(worldPoint(state.geometry, x, y, z));
        region_points.colors.push_back(regionColor(id, 0.48F));
      }
    }
    output->markers.push_back(std::move(region_points));

    std::unordered_map<int, const Region*> regions;
    for (const Region& region : state.result.regions) {
      regions[region.id] = &region;
      auto circle = markerBase(
          state, "topology_region_centers",
          10000 + static_cast<int>(floor) * 1000 + region.id,
          visualization_msgs::Marker::CYLINDER);
      circle.pose.position.x = region.centroid_x;
      circle.pose.position.y = region.centroid_y;
      circle.pose.position.z = z + 0.06;
      circle.scale.x = region_circle_diameter_;
      circle.scale.y = region_circle_diameter_;
      circle.scale.z = 0.08;
      circle.color = regionColor(region.id, 0.95F);
      output->markers.push_back(circle);

      auto text = markerBase(
          state, "topology_region_labels",
          20000 + static_cast<int>(floor) * 1000 + region.id,
          visualization_msgs::Marker::TEXT_VIEW_FACING);
      text.pose.position = circle.pose.position;
      text.pose.position.z += 0.28;
      text.scale.z = 0.22;
      text.color.r = 1.0F;
      text.color.g = 0.0F;
      text.color.b = 0.0F;
      text.color.a = 1.0F;
      text.text = "R" + std::to_string(region.id) + " " +
                  regionTypeName(region.type);
      output->markers.push_back(text);
    }

    // Keep the robot birth location visible independently of the region
    // centroid.  ROOT denotes the region containing this seed; this marker
    // makes it clear where the robot actually started, even when that region
    // is large or its centroid lies in the hall.
    if (static_cast<int>(floor) == root_floor_id_) {
      auto birth = markerBase(
          state, "topology_birth", 25000 + static_cast<int>(floor),
          visualization_msgs::Marker::SPHERE);
      birth.pose.position.x = root_x_;
      birth.pose.position.y = root_y_;
      birth.pose.position.z = z + 0.16;
      birth.scale.x = 0.32;
      birth.scale.y = 0.32;
      birth.scale.z = 0.32;
      birth.color.r = 1.0F;
      birth.color.g = 0.75F;
      birth.color.b = 0.05F;
      birth.color.a = 1.0F;
      output->markers.push_back(birth);

      auto birth_text = markerBase(
          state, "topology_birth_label", 26000 + static_cast<int>(floor),
          visualization_msgs::Marker::TEXT_VIEW_FACING);
      birth_text.pose.position.x = root_x_;
      birth_text.pose.position.y = root_y_;
      birth_text.pose.position.z = z + 0.48;
      birth_text.scale.z = 0.20;
      birth_text.color.r = 1.0F;
      birth_text.color.g = 0.0F;
      birth_text.color.b = 0.0F;
      birth_text.color.a = 1.0F;
      birth_text.text = "BIRTH / ROOT";
      output->markers.push_back(birth_text);
    }

    auto door_lines = markerBase(
        state, "topology_doorways", 30000 + static_cast<int>(floor),
        visualization_msgs::Marker::LINE_LIST);
    door_lines.scale.x = 0.08;
    auto graph_lines = markerBase(
        state, "topology_connections", 40000 + static_cast<int>(floor),
        visualization_msgs::Marker::LINE_LIST);
    graph_lines.scale.x = topology_connection_width_;
    graph_lines.color.r = 0.55F;
    graph_lines.color.g = 0.55F;
    graph_lines.color.b = 0.55F;
    graph_lines.color.a = 0.85F;
    for (const Gate& gate : state.result.gates) {
      const GateTrack* track = trackForGate(state, gate.id);
      geometry_msgs::Point start;
      start.x = gate.start_x;
      start.y = gate.start_y;
      start.z = z + 0.10;
      geometry_msgs::Point end;
      end.x = gate.end_x;
      end.y = gate.end_y;
      end.z = z + 0.10;
      door_lines.points.push_back(start);
      door_lines.points.push_back(end);
      std_msgs::ColorRGBA color;
      if (track != nullptr && track->missed_updates > 0) {
        color.r = 1.0F;
        color.g = 0.80F;
        color.b = 0.05F;
      } else {
        color.r = 1.0F;
        color.g = 0.08F;
        color.b = 0.05F;
      }
      color.a = 0.95F;
      door_lines.colors.push_back(color);
      door_lines.colors.push_back(color);

      auto text = markerBase(
          state, "topology_doorway_labels",
          50000 + static_cast<int>(floor) * 1000 + gate.id,
          visualization_msgs::Marker::TEXT_VIEW_FACING);
      text.pose.position.x = gate.center_x;
      text.pose.position.y = gate.center_y;
      text.pose.position.z = z + 0.30;
      text.scale.z = 0.18;
      text.color = color;
      std::ostringstream label;
      label << "D" << gate.id << " " << gate.width << "m "
            << static_cast<int>(std::lround(gate.confidence * 100.0)) << "%";
      text.text = label.str();
      output->markers.push_back(text);

      const auto first = regions.find(gate.region_a);
      const auto second = regions.find(gate.region_b);
      geometry_msgs::Point center;
      center.x = gate.center_x;
      center.y = gate.center_y;
      center.z = z + 0.06;
      if (first != regions.end()) {
        geometry_msgs::Point point;
        point.x = first->second->centroid_x;
        point.y = first->second->centroid_y;
        point.z = center.z;
        graph_lines.points.push_back(point);
        graph_lines.points.push_back(center);
      }
      if (second != regions.end()) {
        geometry_msgs::Point point;
        point.x = second->second->centroid_x;
        point.y = second->second->centroid_y;
        point.z = center.z;
        graph_lines.points.push_back(center);
        graph_lines.points.push_back(point);
      }
    }
    output->markers.push_back(std::move(door_lines));
    output->markers.push_back(std::move(graph_lines));
  }

  void publishMarkers() {
    visualization_msgs::MarkerArray output;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    output.markers.push_back(clear);
    for (std::size_t floor = 0; floor < floors_.size(); ++floor)
      appendFloorMarkers(floor, &output);
    marker_publisher_.publish(output);
  }

  void publishStatus() {
    std::size_t regions = 0;
    std::size_t doors = 0;
    std::size_t stale = 0;
    for (const FloorState& floor : floors_) {
      regions += floor.result.regions.size();
      doors += floor.result.gates.size();
      for (const Gate& gate : floor.result.gates) {
        const GateTrack* track = trackForGate(floor, gate.id);
        if (track != nullptr && track->missed_updates > 0) ++stale;
      }
    }
    std_msgs::String message;
    std::ostringstream stream;
    stream << "纯门洞拓扑：门洞=" << doors << "（短暂漏检=" << stale
           << "），区域=" << regions;
    message.data = stream.str();
    status_publisher_.publish(message);
  }

  void timerCallback(const ros::WallTimerEvent&) {
    bool changed = false;
    for (std::size_t floor = 0; floor < floors_.size(); ++floor) {
      if (floors_[floor].dirty) changed = true;
      processFloor(floor);
    }
    if (changed) {
      publishMarkers();
      publishStatus();
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  TopologyConfig config_;
  std::array<FloorState, 3> floors_;
  std::array<ros::Subscriber, 3> map_subscribers_;
  std::array<ros::Publisher, 3> region_publishers_;
  std::array<ros::Publisher, 3> gateway_publishers_;
  std::array<ros::Publisher, 3> label_publishers_;
  std::array<ros::Publisher, 3> graph_publishers_;
  ros::Publisher marker_publisher_;
  ros::Publisher status_publisher_;
  ros::WallTimer timer_;
  std::array<double, 3> floor_z_{{0.0, 2.6, 5.2}};
  double update_period_ = 0.25;
  int gate_confirmation_updates_ = 1;
  int gate_maximum_missed_updates_ = 3;
  double gate_match_distance_ = 0.35;
  double region_overlap_ratio_ = 0.20;
  int visualization_stride_ = 2;
  double region_circle_diameter_ = 0.50;
  double topology_connection_width_ = 0.07;
  int root_floor_id_ = 0;
  double root_x_ = 0.0;
  double root_y_ = -3.2;
  double root_search_radius_ = 1.0;
  std::string marker_topic_ = "/competition_topology/markers";
  std::string status_topic_ = "/competition_topology/status";
};

}  // namespace competition_topology

int main(int argc, char** argv) {
  ros::init(argc, argv, "competition_topology_map");
  competition_topology::TopologyMapNode node;
  ros::spin();
  return 0;
}
