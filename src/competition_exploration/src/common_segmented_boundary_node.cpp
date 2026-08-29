#include <competition_exploration/ExplorationRegionState.h>
#include <competition_topology/RegionGraph.h>
#include <competition_topology/RegionLabelMap.h>
#include <competition_topology/RegionNode.h>
#include <competition_topology/TopologyPortal.h>
#include <geometry_msgs/Point.h>
#include <nav_msgs/OccupancyGrid.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

namespace competition_exploration {
namespace {

constexpr int kRootRegionType = 2;

double pointDistance(const geometry_msgs::Point& first,
                     const geometry_msgs::Point& second) {
  return std::hypot(first.x - second.x, first.y - second.y);
}

double pointToSegmentDistance(const geometry_msgs::Point& point,
                              const geometry_msgs::Point& start,
                              const geometry_msgs::Point& end) {
  const double dx = end.x - start.x;
  const double dy = end.y - start.y;
  const double length_squared = dx * dx + dy * dy;
  if (length_squared <= 1e-12) return pointDistance(point, start);
  const double projection =
      std::max(0.0, std::min(1.0, ((point.x - start.x) * dx +
                                   (point.y - start.y) * dy) /
                                      length_squared));
  geometry_msgs::Point closest = start;
  closest.x += projection * dx;
  closest.y += projection * dy;
  return pointDistance(point, closest);
}

double polylineLength(const std::vector<geometry_msgs::Point>& points) {
  double length = 0.0;
  for (std::size_t index = 1; index < points.size(); ++index)
    length += pointDistance(points[index - 1U], points[index]);
  return length;
}

std::string fixedNumber(const double value, const int precision = 2) {
  std::ostringstream stream;
  stream.setf(std::ios::fixed);
  stream.precision(precision);
  stream << value;
  return stream.str();
}

struct SegmentedBoundaryModel {
  int region_id = -1;
  ros::Time label_stamp;
  ros::Time occupancy_stamp;
  std::vector<std::vector<geometry_msgs::Point>> structural_segments;
  std::vector<std::vector<geometry_msgs::Point>> internal_obstacles;
  std::vector<std::vector<geometry_msgs::Point>> topology_cuts;
  std::vector<std::vector<geometry_msgs::Point>> short_segments;
  std::vector<geometry_msgs::Point> virtual_support_samples;
  std::vector<geometry_msgs::Point> occupied_samples;
  double structural_length = 0.0;

  void clear() { *this = SegmentedBoundaryModel(); }
  bool valid() const { return region_id > 0; }
};

struct TruthWallSegment {
  geometry_msgs::Point start;
  geometry_msgs::Point end;
};

}  // namespace

class CommonSegmentedBoundaryNode {
 public:
  CommonSegmentedBoundaryNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    loadParameters();
    region_state_subscriber_ = node_handle_.subscribe(
        region_state_topic_, 2,
        &CommonSegmentedBoundaryNode::regionStateCallback, this);
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2,
        &CommonSegmentedBoundaryNode::floorCallback, this);

    const std::array<std::string, 3> label_topics{
        floor_0_region_label_topic_, floor_1_region_label_topic_,
        floor_2_region_label_topic_};
    const std::array<std::string, 3> graph_topics{
        floor_0_region_graph_topic_, floor_1_region_graph_topic_,
        floor_2_region_graph_topic_};
    const std::array<std::string, 3> occupancy_topics{
        floor_0_occupancy_topic_, floor_1_occupancy_topic_,
        floor_2_occupancy_topic_};
    for (std::size_t floor = 0; floor < 3U; ++floor) {
      label_subscribers_.push_back(
          node_handle_.subscribe<competition_topology::RegionLabelMap>(
              label_topics[floor], 1,
              [this, floor](
                  const competition_topology::RegionLabelMap::ConstPtr& msg) {
                if (msg != nullptr) labels_[floor] = msg;
              }));
      graph_subscribers_.push_back(
          node_handle_.subscribe<competition_topology::RegionGraph>(
              graph_topics[floor], 1,
              [this, floor](
                  const competition_topology::RegionGraph::ConstPtr& msg) {
                if (msg != nullptr) graphs_[floor] = msg;
              }));
      occupancy_subscribers_.push_back(
          node_handle_.subscribe<nav_msgs::OccupancyGrid>(
              occupancy_topics[floor], 1,
              [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& msg) {
                if (msg != nullptr) occupancy_maps_[floor] = msg;
              }));
    }

    marker_publisher_ =
        node_handle_.advertise<visualization_msgs::MarkerArray>(
            marker_topic_, 1, true);
    status_publisher_ =
        node_handle_.advertise<std_msgs::String>(status_topic_, 1, true);
    timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / update_rate_),
        &CommonSegmentedBoundaryNode::timerCallback, this);
    publishStatus("COMMON-SB等待拓扑与占据地图");
  }

 private:
  static bool xmlRpcNumber(const XmlRpc::XmlRpcValue& value,
                           double* output) {
    if (output == nullptr) return false;
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
      *output = static_cast<int>(value);
      return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
      *output = static_cast<double>(value);
      return true;
    }
    return false;
  }

  void loadTruthWallSegments() {
    truth_wall_segments_.clear();
    XmlRpc::XmlRpcValue value;
    if (!private_node_handle_.getParam("truth_wall_segments", value)) return;
    if (value.getType() != XmlRpc::XmlRpcValue::TypeArray) {
      ROS_WARN("COMMON-SB truth_wall_segments must be an array");
      return;
    }

    auto appendSegment = [this](const XmlRpc::XmlRpcValue& item) {
      if (item.getType() != XmlRpc::XmlRpcValue::TypeArray ||
          item.size() != 4) {
        ROS_WARN("COMMON-SB ignores malformed truth wall segment");
        return;
      }
      double values[4] = {};
      for (int index = 0; index < 4; ++index) {
        if (!xmlRpcNumber(item[index], &values[index])) {
          ROS_WARN("COMMON-SB ignores non-numeric truth wall segment");
          return;
        }
      }
      TruthWallSegment segment;
      segment.start.x = values[0];
      segment.start.y = values[1];
      segment.end.x = values[2];
      segment.end.y = values[3];
      truth_wall_segments_.push_back(std::move(segment));
    };

    if (value.size() > 0 &&
        value[0].getType() == XmlRpc::XmlRpcValue::TypeArray) {
      for (int index = 0; index < value.size(); ++index)
        appendSegment(value[index]);
    } else if (value.size() % 4 == 0) {
      for (int index = 0; index < value.size(); index += 4) {
        XmlRpc::XmlRpcValue item;
        item.setSize(4);
        for (int offset = 0; offset < 4; ++offset)
          item[offset] = value[index + offset];
        appendSegment(item);
      }
    } else {
      ROS_WARN("COMMON-SB truth_wall_segments has invalid length");
    }
    ROS_INFO("COMMON-SB loaded %zu Gazebo truth wall segments",
             truth_wall_segments_.size());
  }

  bool nearTruthWall(const geometry_msgs::Point& point) const {
    if (!truth_wall_filter_enabled_ || truth_wall_segments_.empty())
      return true;
    for (const auto& segment : truth_wall_segments_) {
      const double dx = segment.end.x - segment.start.x;
      const double dy = segment.end.y - segment.start.y;
      const double length_squared = dx * dx + dy * dy;
      const double projection = length_squared <= 1e-12
                                    ? 0.0
                                    : ((point.x - segment.start.x) * dx +
                                       (point.y - segment.start.y) * dy) /
                                          length_squared;
      const bool outside_endpoint = projection < 0.0 || projection > 1.0;
      const double distance =
          pointToSegmentDistance(point, segment.start, segment.end);
      // Dilating occupied cells is useful along a wall, but must not bridge
      // a doorway at a segment endpoint.  Use a much tighter endpoint gate
      // so the south entrance and room door gaps remain open.
      const double allowed_distance =
          outside_endpoint ? truth_wall_endpoint_radius_
                           : truth_wall_match_radius_;
      if (distance <= allowed_distance)
        return true;
    }
    return false;
  }

  void loadParameters() {
    private_node_handle_.param("enabled", enabled_, true);
    private_node_handle_.param("update_rate", update_rate_, 2.0);
    private_node_handle_.param("boundary_roi_margin",
                               boundary_roi_margin_, 2.0);
    private_node_handle_.param("unknown_as_virtual_free",
                               unknown_as_virtual_free_, true);
    private_node_handle_.param("exclude_other_regions",
                               exclude_other_regions_, true);
    private_node_handle_.param("portal_gate_enabled",
                               portal_gate_enabled_, true);
    private_node_handle_.param("portal_gate_thickness",
                               portal_gate_thickness_, 0.18);
    private_node_handle_.param("occupied_threshold",
                               occupied_threshold_, 65);
    private_node_handle_.param("wall_contact_radius",
                               wall_contact_radius_, 0.15);
    private_node_handle_.param("minimum_segment_length",
                               minimum_segment_length_, 0.80);
    private_node_handle_.param("minimum_rejected_length",
                               minimum_rejected_length_, 0.30);
    private_node_handle_.param("reject_internal_obstacles",
                               reject_internal_obstacles_, true);
    private_node_handle_.param("support_sample_resolution",
                               support_sample_resolution_, 0.15);
    private_node_handle_.param("truth_wall_filter_enabled",
                               truth_wall_filter_enabled_, true);
    private_node_handle_.param("truth_wall_match_radius",
                               truth_wall_match_radius_, 0.30);
    private_node_handle_.param("truth_wall_endpoint_radius",
                               truth_wall_endpoint_radius_, 0.06);
    loadTruthWallSegments();
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param<std::string>(
        "region_state_topic", region_state_topic_,
        "/competition_exploration/region_state");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    private_node_handle_.param<std::string>(
        "marker_topic", marker_topic_,
        "/competition_exploration/common_segmented_boundary_markers");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_,
        "/competition_exploration/common_segmented_boundary_status");

    for (int floor = 0; floor < 3; ++floor) {
      const std::string prefix = "floor_" + std::to_string(floor);
      std::string* labels = floor == 0 ? &floor_0_region_label_topic_
                            : floor == 1 ? &floor_1_region_label_topic_
                                         : &floor_2_region_label_topic_;
      std::string* graph = floor == 0 ? &floor_0_region_graph_topic_
                           : floor == 1 ? &floor_1_region_graph_topic_
                                        : &floor_2_region_graph_topic_;
      std::string* occupancy = floor == 0 ? &floor_0_occupancy_topic_
                               : floor == 1 ? &floor_1_occupancy_topic_
                                            : &floor_2_occupancy_topic_;
      private_node_handle_.param<std::string>(
          prefix + "_region_label_topic", *labels,
          "/competition_topology/" + prefix + "/region_labels");
      private_node_handle_.param<std::string>(
          prefix + "_region_graph_topic", *graph,
          "/competition_topology/" + prefix + "/region_graph");
      const std::string default_occupancy =
          floor == 0
              ? "/competition_slam/global_costmap_map"
              : "/competition_slam/" + prefix + "/global_costmap_map";
      private_node_handle_.param<std::string>(
          prefix + "_occupancy_topic", *occupancy, default_occupancy);
    }

    update_rate_ = std::max(0.2, update_rate_);
    boundary_roi_margin_ = std::max(0.2, boundary_roi_margin_);
    portal_gate_thickness_ = std::max(0.03, portal_gate_thickness_);
    occupied_threshold_ = std::max(1, std::min(100, occupied_threshold_));
    wall_contact_radius_ = std::max(0.03, wall_contact_radius_);
    minimum_segment_length_ = std::max(0.10, minimum_segment_length_);
    minimum_rejected_length_ = std::max(0.05, minimum_rejected_length_);
    support_sample_resolution_ = std::max(0.05,
                                          support_sample_resolution_);
    truth_wall_match_radius_ = std::max(0.03, truth_wall_match_radius_);
    truth_wall_endpoint_radius_ = std::max(0.01, truth_wall_endpoint_radius_);
  }

  void regionStateCallback(
      const ExplorationRegionState::ConstPtr& message) {
    if (message != nullptr) region_state_ = message;
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr) return;
    const int floor = std::max(0, std::min(2, message->data));
    if (floor == active_floor_) return;
    active_floor_ = floor;
    region_state_.reset();
    model_.clear();
  }

  bool inputsValid() const {
    const std::size_t floor = static_cast<std::size_t>(active_floor_);
    if (labels_[floor] == nullptr || graphs_[floor] == nullptr ||
        occupancy_maps_[floor] == nullptr) {
      return false;
    }
    const auto& labels = *labels_[floor];
    const auto& occupancy = *occupancy_maps_[floor];
    return labels.info.width > 0 && labels.info.height > 0 &&
           labels.info.resolution > 0.0 &&
           labels.labels.size() ==
               static_cast<std::size_t>(labels.info.width) *
                   labels.info.height &&
           occupancy.info.width > 0 && occupancy.info.height > 0 &&
           occupancy.info.resolution > 0.0 &&
           occupancy.data.size() ==
               static_cast<std::size_t>(occupancy.info.width) *
                   occupancy.info.height;
  }

  int regionType(const int region_id) const {
    if (!inputsValid() || region_id <= 0) return -1;
    for (const auto& region :
         graphs_[static_cast<std::size_t>(active_floor_)]->regions) {
      if (region.region_id == region_id) return region.region_type;
    }
    return -1;
  }

  int connectedCommonRegion(const int room_region) const {
    if (!inputsValid() || room_region <= 0) return -1;
    for (const auto& portal :
         graphs_[static_cast<std::size_t>(active_floor_)]->portals) {
      if (portal.state == competition_topology::TopologyPortal::STATE_STALE)
        continue;
      int other = -1;
      if (portal.upstream_region_id == room_region &&
          portal.downstream_region_id != room_region) {
        other = portal.downstream_region_id;
      } else if (portal.downstream_region_id == room_region &&
                 portal.upstream_region_id != room_region) {
        other = portal.upstream_region_id;
      }
      if (other > 0 &&
          regionType(other) == competition_topology::RegionNode::REGION_COMMON)
        return other;
    }
    return -1;
  }

  geometry_msgs::Point labelCellToWorld(const int x, const int y) const {
    const auto& info =
        labels_[static_cast<std::size_t>(active_floor_)]->info;
    const double yaw = tf2::getYaw(info.origin.orientation);
    const double local_x = (static_cast<double>(x) + 0.5) * info.resolution;
    const double local_y = (static_cast<double>(y) + 0.5) * info.resolution;
    geometry_msgs::Point point;
    point.x = info.origin.position.x + std::cos(yaw) * local_x -
              std::sin(yaw) * local_y;
    point.y = info.origin.position.y + std::sin(yaw) * local_x +
              std::cos(yaw) * local_y;
    point.z = info.origin.position.z;
    return point;
  }

  bool worldToLabelCell(const geometry_msgs::Point& point,
                        cv::Point* cell) const {
    if (cell == nullptr || !inputsValid()) return false;
    const auto& info =
        labels_[static_cast<std::size_t>(active_floor_)]->info;
    const double yaw = tf2::getYaw(info.origin.orientation);
    const double dx = point.x - info.origin.position.x;
    const double dy = point.y - info.origin.position.y;
    const double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    cell->x = static_cast<int>(std::floor(local_x / info.resolution));
    cell->y = static_cast<int>(std::floor(local_y / info.resolution));
    return cell->x >= 0 && cell->y >= 0 &&
           cell->x < static_cast<int>(info.width) &&
           cell->y < static_cast<int>(info.height);
  }

  bool worldToOccupancyCell(const geometry_msgs::Point& point,
                            cv::Point* cell) const {
    if (cell == nullptr || !inputsValid()) return false;
    const auto& info =
        occupancy_maps_[static_cast<std::size_t>(active_floor_)]->info;
    const double yaw = tf2::getYaw(info.origin.orientation);
    const double dx = point.x - info.origin.position.x;
    const double dy = point.y - info.origin.position.y;
    const double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    cell->x = static_cast<int>(std::floor(local_x / info.resolution));
    cell->y = static_cast<int>(std::floor(local_y / info.resolution));
    return cell->x >= 0 && cell->y >= 0 &&
           cell->x < static_cast<int>(info.width) &&
           cell->y < static_cast<int>(info.height);
  }

  int occupancyAtLabelCell(const int x, const int y) const {
    const geometry_msgs::Point world = labelCellToWorld(x, y);
    cv::Point cell;
    if (!worldToOccupancyCell(world, &cell)) return 100;
    const auto& occupancy =
        *occupancy_maps_[static_cast<std::size_t>(active_floor_)];
    return occupancy.data[static_cast<std::size_t>(cell.y) *
                              occupancy.info.width + cell.x];
  }

  std::vector<geometry_msgs::Point> contourPoints(
      const std::vector<cv::Point>& contour, const bool close) const {
    std::vector<geometry_msgs::Point> points;
    points.reserve(contour.size() + (close ? 1U : 0U));
    for (const auto& cell : contour)
      points.push_back(labelCellToWorld(cell.x, cell.y));
    if (close && !points.empty()) points.push_back(points.front());
    return points;
  }

  void appendRuns(
      const std::vector<cv::Point>& contour,
      const std::vector<bool>& selected,
      std::vector<std::vector<geometry_msgs::Point>>* accepted,
      std::vector<std::vector<geometry_msgs::Point>>* rejected,
      double* accepted_length) const {
    if (accepted == nullptr || contour.size() < 2U ||
        selected.size() != contour.size())
      return;
    const std::size_t count = contour.size();
    const auto first_false = std::find(selected.begin(), selected.end(), false);
    if (first_false == selected.end()) {
      auto points = contourPoints(contour, true);
      const double length = polylineLength(points);
      if (length >= minimum_segment_length_) {
        accepted->push_back(std::move(points));
        if (accepted_length != nullptr) *accepted_length += length;
      } else if (rejected != nullptr && length >= minimum_rejected_length_) {
        rejected->push_back(std::move(points));
      }
      return;
    }

    const std::size_t start =
        (static_cast<std::size_t>(
             std::distance(selected.begin(), first_false)) + 1U) % count;
    std::vector<geometry_msgs::Point> run;
    for (std::size_t step = 0; step <= count; ++step) {
      const std::size_t index = (start + step) % count;
      if (step < count && selected[index]) {
        run.push_back(labelCellToWorld(contour[index].x, contour[index].y));
        continue;
      }
      if (run.size() >= 2U) {
        const double length = polylineLength(run);
        if (length >= minimum_segment_length_) {
          accepted->push_back(std::move(run));
          if (accepted_length != nullptr) *accepted_length += length;
        } else if (rejected != nullptr &&
                   length >= minimum_rejected_length_) {
          rejected->push_back(std::move(run));
        }
      }
      run.clear();
    }
  }

  bool buildModel(const int common_region) {
    model_.clear();
    if (!inputsValid() || common_region <= 0) return false;
    const std::size_t floor = static_cast<std::size_t>(active_floor_);
    const auto& labels = *labels_[floor];
    const auto& occupancy_map = *occupancy_maps_[floor];
    const int rows = static_cast<int>(labels.info.height);
    const int columns = static_cast<int>(labels.info.width);

    cv::Mat common(rows, columns, CV_8UC1, cv::Scalar(0));
    for (int y = 0; y < rows; ++y) {
      std::uint8_t* row = common.ptr<std::uint8_t>(y);
      for (int x = 0; x < columns; ++x) {
        if (labels.labels[static_cast<std::size_t>(y) * labels.info.width +
                          x] == common_region)
          row[x] = 255;
      }
    }
    if (cv::countNonZero(common) == 0) return false;

    cv::Mat distance_input;
    cv::bitwise_not(common, distance_input);
    cv::Mat distance_to_common;
    cv::distanceTransform(distance_input, distance_to_common,
                          cv::DIST_L2, cv::DIST_MASK_PRECISE);
    cv::Mat roi;
    cv::compare(distance_to_common,
                boundary_roi_margin_ / labels.info.resolution,
                roi, cv::CMP_LE);

    cv::Mat occupied(rows, columns, CV_8UC1, cv::Scalar(0));
    cv::Mat traversable(rows, columns, CV_8UC1, cv::Scalar(0));
    for (int y = 0; y < rows; ++y) {
      const std::uint8_t* roi_row = roi.ptr<std::uint8_t>(y);
      std::uint8_t* occupied_row = occupied.ptr<std::uint8_t>(y);
      std::uint8_t* traversable_row = traversable.ptr<std::uint8_t>(y);
      for (int x = 0; x < columns; ++x) {
        if (roi_row[x] == 0) continue;
        const int label = labels.labels[
            static_cast<std::size_t>(y) * labels.info.width + x];
        const int occupancy = occupancyAtLabelCell(x, y);
        if (occupancy >= occupied_threshold_) {
          occupied_row[x] = 255;
          continue;
        }
        if (exclude_other_regions_ && label > 0 && label != common_region)
          continue;
        if (label == common_region || occupancy >= 0 ||
            (occupancy < 0 && unknown_as_virtual_free_))
          traversable_row[x] = 255;
      }
    }

    cv::Mat portal_gates(rows, columns, CV_8UC1, cv::Scalar(0));
    if (portal_gate_enabled_) {
      const int gate_pixels = std::max(
          1, static_cast<int>(std::ceil(
                 portal_gate_thickness_ / labels.info.resolution)));
      for (const auto& portal : graphs_[floor]->portals) {
        if (portal.state ==
                competition_topology::TopologyPortal::STATE_STALE ||
            portal.role !=
                competition_topology::TopologyPortal::ROLE_REGION_BOUNDARY)
          continue;
        int other = -1;
        if (portal.upstream_region_id == common_region &&
            portal.downstream_region_id != common_region)
          other = portal.downstream_region_id;
        else if (portal.downstream_region_id == common_region &&
                 portal.upstream_region_id != common_region)
          other = portal.upstream_region_id;
        if (other <= 0) continue;
        cv::Point first;
        cv::Point second;
        if (!worldToLabelCell(portal.start, &first) ||
            !worldToLabelCell(portal.end, &second))
          continue;
        cv::line(portal_gates, first, second, cv::Scalar(255), gate_pixels,
                 cv::LINE_8);
        model_.topology_cuts.push_back({portal.start, portal.end});
      }
      traversable.setTo(0, portal_gates);
    }

    cv::Mat component_labels;
    const int component_count = cv::connectedComponents(
        traversable, component_labels, 8, CV_32S);
    if (component_count <= 1) return false;
    std::vector<bool> keep(static_cast<std::size_t>(component_count), false);
    for (int y = 0; y < rows; ++y) {
      const std::uint8_t* common_row = common.ptr<std::uint8_t>(y);
      const int* component_row = component_labels.ptr<int>(y);
      for (int x = 0; x < columns; ++x) {
        if (common_row[x] && component_row[x] > 0)
          keep[static_cast<std::size_t>(component_row[x])] = true;
      }
    }
    cv::Mat support(rows, columns, CV_8UC1, cv::Scalar(0));
    for (int y = 0; y < rows; ++y) {
      const int* component_row = component_labels.ptr<int>(y);
      std::uint8_t* support_row = support.ptr<std::uint8_t>(y);
      for (int x = 0; x < columns; ++x) {
        const int component = component_row[x];
        if (component > 0 && keep[static_cast<std::size_t>(component)])
          support_row[x] = 255;
      }
    }
    if (cv::countNonZero(support) == 0) return false;

    const int contact_pixels = std::max(
        1, static_cast<int>(std::ceil(
               wall_contact_radius_ / labels.info.resolution)));
    cv::Mat wall_support;
    cv::dilate(occupied, wall_support,
               cv::getStructuringElement(
                   cv::MORPH_ELLIPSE,
                   cv::Size(2 * contact_pixels + 1,
                            2 * contact_pixels + 1)));

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(support.clone(), contours, hierarchy, cv::RETR_TREE,
                     cv::CHAIN_APPROX_NONE);
    for (std::size_t index = 0; index < contours.size(); ++index) {
      const auto& contour = contours[index];
      if (contour.size() < 2U) continue;
      const bool internal = !hierarchy.empty() && hierarchy[index][3] >= 0;
      std::vector<bool> structural(contour.size(), false);
      bool truth_wall_contact = false;
      for (std::size_t point = 0; point < contour.size(); ++point) {
        const int x = contour[point].x;
        const int y = contour[point].y;
        if (x >= 0 && y >= 0 && x < columns && y < rows) {
          const bool occupied_contact =
              wall_support.at<std::uint8_t>(y, x) != 0;
          const bool truth_wall_match =
              nearTruthWall(labelCellToWorld(x, y));
          // A scan hit is still required.  The truth geometry only gates
          // which occupied contour points are allowed to become COMMON's
          // outer wall; it never turns an unobserved/unknown cell into a wall.
          structural[point] =
              occupied_contact && truth_wall_match;
          truth_wall_contact = truth_wall_contact || structural[point];
        }
      }
      // With unknown_as_virtual_free enabled, a real outside wall can appear
      // as an inner contour (a hole) because virtual free space surrounds the
      // building.  Promote such a contour when its occupied support matches a
      // configured Gazebo wall; only unmatched holes remain internal obstacles.
      if (internal && reject_internal_obstacles_ && !truth_wall_contact) {
        auto points = contourPoints(contour, true);
        if (polylineLength(points) >= minimum_rejected_length_)
          model_.internal_obstacles.push_back(std::move(points));
        continue;
      }
      appendRuns(contour, structural, &model_.structural_segments,
                 &model_.short_segments, &model_.structural_length);
    }

    const int sample_step = std::max(
        1, static_cast<int>(std::round(
               support_sample_resolution_ / labels.info.resolution)));
    for (int y = 0; y < rows; y += sample_step) {
      const std::uint8_t* support_row = support.ptr<std::uint8_t>(y);
      const std::uint8_t* occupied_row = occupied.ptr<std::uint8_t>(y);
      for (int x = 0; x < columns; x += sample_step) {
        if (support_row[x])
          model_.virtual_support_samples.push_back(labelCellToWorld(x, y));
        if (occupied_row[x])
          model_.occupied_samples.push_back(labelCellToWorld(x, y));
      }
    }
    model_.region_id = common_region;
    model_.label_stamp = labels.header.stamp;
    model_.occupancy_stamp = occupancy_map.header.stamp;
    return true;
  }

  bool currentPose(geometry_msgs::Pose* pose) const {
    if (pose == nullptr || !inputsValid()) return false;
    const std::string& frame =
        labels_[static_cast<std::size_t>(active_floor_)]->header.frame_id;
    try {
      const auto transform = transform_buffer_.lookupTransform(
          frame, base_frame_, ros::Time(0), ros::Duration(0.04));
      pose->position.x = transform.transform.translation.x;
      pose->position.y = transform.transform.translation.y;
      pose->position.z = transform.transform.translation.z;
      pose->orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void appendSegmentMarkers(
      visualization_msgs::MarkerArray* output, const ros::Time& now,
      const std::string& frame, const std::string& marker_namespace,
      const std::vector<std::vector<geometry_msgs::Point>>& segments,
      const float red, const float green, const float blue,
      const float alpha, const double width) const {
    if (output == nullptr) return;
    int marker_id = 0;
    for (const auto& segment : segments) {
      if (segment.size() < 2U) continue;
      visualization_msgs::Marker marker;
      marker.header.stamp = now;
      marker.header.frame_id = frame;
      marker.ns = marker_namespace;
      marker.id = marker_id++;
      marker.type = visualization_msgs::Marker::LINE_STRIP;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = width;
      marker.color.r = red;
      marker.color.g = green;
      marker.color.b = blue;
      marker.color.a = alpha;
      marker.points = segment;
      output->markers.push_back(std::move(marker));
    }
  }

  void publishMarkers(const ros::Time& now) {
    visualization_msgs::MarkerArray output;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    clear.pose.orientation.w = 1.0;
    output.markers.push_back(clear);
    if (!model_.valid() || !inputsValid()) {
      marker_publisher_.publish(output);
      return;
    }
    const std::string& frame =
        labels_[static_cast<std::size_t>(active_floor_)]->header.frame_id;

    visualization_msgs::Marker support;
    support.header.stamp = now;
    support.header.frame_id = frame;
    support.ns = "common_sb_virtual_support";
    support.id = 1;
    support.type = visualization_msgs::Marker::POINTS;
    support.action = visualization_msgs::Marker::ADD;
    support.pose.orientation.w = 1.0;
    support.scale.x = support_sample_resolution_ * 0.75;
    support.scale.y = support_sample_resolution_ * 0.75;
    support.color.r = 1.0f;
    support.color.g = 0.85f;
    support.color.a = 0.16f;
    support.points = model_.virtual_support_samples;
    output.markers.push_back(std::move(support));

    visualization_msgs::Marker occupied;
    occupied.header.stamp = now;
    occupied.header.frame_id = frame;
    occupied.ns = "common_sb_occupied_support";
    occupied.id = 1;
    occupied.type = visualization_msgs::Marker::POINTS;
    occupied.action = visualization_msgs::Marker::ADD;
    occupied.pose.orientation.w = 1.0;
    occupied.scale.x = support_sample_resolution_ * 0.70;
    occupied.scale.y = support_sample_resolution_ * 0.70;
    occupied.color.r = occupied.color.g = occupied.color.b = 1.0f;
    occupied.color.a = 0.45f;
    occupied.points = model_.occupied_samples;
    output.markers.push_back(std::move(occupied));

    appendSegmentMarkers(&output, now, frame,
                         "common_sb_structural_segments",
                         model_.structural_segments,
                         0.80f, 0.05f, 1.0f, 1.0f, 0.12);
    appendSegmentMarkers(&output, now, frame,
                         "common_sb_rejected_internal_obstacles",
                         model_.internal_obstacles,
                         1.0f, 0.10f, 0.10f, 0.80f, 0.065);
    appendSegmentMarkers(&output, now, frame,
                         "common_sb_portal_cuts",
                         model_.topology_cuts,
                         1.0f, 0.35f, 0.0f, 0.95f, 0.085);
    appendSegmentMarkers(&output, now, frame,
                         "common_sb_rejected_short_segments",
                         model_.short_segments,
                         0.95f, 0.25f, 0.25f, 0.55f, 0.045);

    visualization_msgs::Marker text;
    text.header.stamp = now;
    text.header.frame_id = frame;
    text.ns = "common_sb_status";
    text.id = 1;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::Marker::ADD;
    text.pose.orientation.w = 1.0;
    if (!currentPose(&text.pose)) {
      text.pose.position.x = 0.0;
      text.pose.position.y = 0.0;
    }
    text.pose.position.z += 1.25;
    text.scale.z = 0.18;
    text.color.r = 0.90f;
    text.color.g = 0.75f;
    text.color.b = 1.0f;
    text.color.a = 1.0f;
    text.text = "COMMON-SB R" + std::to_string(model_.region_id) +
                " wall=" +
                std::to_string(model_.structural_segments.size()) +
                "/" + fixedNumber(model_.structural_length) +
                "m internal=" +
                std::to_string(model_.internal_obstacles.size()) +
                " portals=" +
                std::to_string(model_.topology_cuts.size());
    output.markers.push_back(std::move(text));
    marker_publisher_.publish(output);
  }

  void publishStatus(const std::string& value) {
    std_msgs::String message;
    message.data = value;
    status_publisher_.publish(message);
  }

  void timerCallback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    if (!enabled_ || !inputsValid() || region_state_ == nullptr ||
        region_state_->floor_id != active_floor_) {
      model_.clear();
      publishMarkers(now);
      publishStatus("COMMON-SB等待当前楼层拓扑与占据地图");
      return;
    }
    const int current_region = region_state_->current_region_id;
    const int type = regionType(current_region);
    int common_region = -1;
    if (type == competition_topology::RegionNode::REGION_COMMON)
      common_region = current_region;
    else if (type == competition_topology::RegionNode::REGION_ROOM)
      common_region = connectedCommonRegion(current_region);
    else if (type == kRootRegionType)
      common_region = connectedCommonRegion(current_region);

    if (common_region <= 0) {
      model_.clear();
      publishMarkers(now);
      publishStatus("COMMON-SB当前没有关联COMMON区域");
      return;
    }
    const std::size_t floor = static_cast<std::size_t>(active_floor_);
    const bool stale = model_.region_id != common_region ||
        model_.label_stamp != labels_[floor]->header.stamp ||
        model_.occupancy_stamp != occupancy_maps_[floor]->header.stamp;
    if (stale && !buildModel(common_region)) {
      publishMarkers(now);
      publishStatus("COMMON-SB尚未形成有效结构边界");
      return;
    }
    publishMarkers(now);
    publishStatus("COMMON-SB R" + std::to_string(common_region) +
                  "：分段结构边界仅用于识别可视化");
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ros::Subscriber region_state_subscriber_;
  ros::Subscriber floor_subscriber_;
  std::vector<ros::Subscriber> label_subscribers_;
  std::vector<ros::Subscriber> graph_subscribers_;
  std::vector<ros::Subscriber> occupancy_subscribers_;
  ros::Publisher marker_publisher_;
  ros::Publisher status_publisher_;
  ros::Timer timer_;

  std::array<competition_topology::RegionLabelMap::ConstPtr, 3> labels_;
  std::array<competition_topology::RegionGraph::ConstPtr, 3> graphs_;
  std::array<nav_msgs::OccupancyGrid::ConstPtr, 3> occupancy_maps_;
  ExplorationRegionState::ConstPtr region_state_;
  SegmentedBoundaryModel model_;
  int active_floor_ = 0;

  bool enabled_ = true;
  double update_rate_ = 2.0;
  double boundary_roi_margin_ = 2.0;
  bool unknown_as_virtual_free_ = true;
  bool exclude_other_regions_ = true;
  bool portal_gate_enabled_ = true;
  double portal_gate_thickness_ = 0.18;
  int occupied_threshold_ = 65;
  double wall_contact_radius_ = 0.15;
  double minimum_segment_length_ = 0.80;
  double minimum_rejected_length_ = 0.30;
  bool reject_internal_obstacles_ = true;
  double support_sample_resolution_ = 0.15;
  bool truth_wall_filter_enabled_ = true;
  double truth_wall_match_radius_ = 0.30;
  double truth_wall_endpoint_radius_ = 0.06;
  std::vector<TruthWallSegment> truth_wall_segments_;
  std::string base_frame_;
  std::string region_state_topic_;
  std::string active_floor_topic_;
  std::string marker_topic_;
  std::string status_topic_;
  std::string floor_0_region_label_topic_;
  std::string floor_1_region_label_topic_;
  std::string floor_2_region_label_topic_;
  std::string floor_0_region_graph_topic_;
  std::string floor_1_region_graph_topic_;
  std::string floor_2_region_graph_topic_;
  std::string floor_0_occupancy_topic_;
  std::string floor_1_occupancy_topic_;
  std::string floor_2_occupancy_topic_;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "competition_common_segmented_boundary");
  competition_exploration::CommonSegmentedBoundaryNode node;
  ros::spin();
  return 0;
}
