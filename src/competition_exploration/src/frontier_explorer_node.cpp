#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Vector3.h>
#include <competition_exploration/ViewpointCandidate.h>
#include <competition_exploration/ViewpointCandidateArray.h>
#include <nav_msgs/GetPlan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <std_srvs/SetBool.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace competition_exploration {

struct Cell {
  int x = 0;
  int y = 0;
};

struct FrontierCluster {
  std::vector<Cell> cells;
  Cell goal_cell;
  geometry_msgs::PoseStamped goal;
  double gain_area = 0.0;
  double straight_distance = 0.0;
  double path_length = std::numeric_limits<double>::infinity();
  double heading_error = 0.0;
  double selection_score = -std::numeric_limits<double>::infinity();
  double score = -std::numeric_limits<double>::infinity();
  bool room_goal = false;
  bool unknown_backed = false;
  bool topology_valuable = false;
};

struct UnknownRegion {
  int cells = 0;
  double area = 0.0;
  bool large_enough = false;
};

struct BlacklistEntry {
  geometry_msgs::Point point;
  ros::Time expires;
};

struct CandidateSample {
  geometry_msgs::Pose pose;
  geometry_msgs::Point frontier_anchor;
  geometry_msgs::Vector3 frontier_normal;
  Cell cell;
  double preliminary_gain = 0.0;
  double standoff = 0.0;
  double lateral_offset = 0.0;
  int map_cost = 0;
};

struct CandidatePointCluster {
  std::vector<CandidateSample> points;
  geometry_msgs::Point centroid;
  double mean_yaw = 0.0;
  std::uint64_t frontier_id = 0;
  std::uint64_t cluster_id = 0;
};

struct TrackedGeometry {
  std::uint64_t id = 0;
  std::uint64_t parent_id = 0;
  geometry_msgs::Point centroid;
  double yaw = 0.0;
  ros::Time stamp;
};

struct CandidateFunnel {
  std::size_t anchors = 0;
  std::size_t raw = 0;
  std::size_t reject_roi = 0;
  std::size_t reject_map = 0;
  std::size_t reject_unknown_or_cost = 0;
  std::size_t reject_visibility = 0;
  std::size_t reject_unreachable = 0;
  std::size_t duplicate = 0;
  std::size_t geometric_valid = 0;
  std::size_t valid = 0;
  std::size_t clusters = 0;
};

struct CandidateGeneration {
  geometry_msgs::PoseArray poses;
  competition_exploration::ViewpointCandidateArray structured;
  CandidateFunnel funnel;
  std::vector<std::uint8_t> reachable_frontiers;
};

double pointDistance(const geometry_msgs::Point& first,
                     const geometry_msgs::Point& second) {
  return std::hypot(first.x - second.x, first.y - second.y);
}

class FrontierExplorer {
 public:
  FrontierExplorer()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_) {
    loadParameters();

    const std::array<std::string, 3> map_topics{
        floor_0_map_topic_, floor_1_map_topic_, floor_2_map_topic_};
    for (std::size_t floor = 0; floor < map_topics.size(); ++floor) {
      map_subscribers_.push_back(node_handle_.subscribe<nav_msgs::OccupancyGrid>(
          map_topics[floor], 1,
          [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
            if (message != nullptr) maps_[floor] = message;
          }));
    }
    const std::array<std::string, 3> gateway_topics{
        floor_0_gateway_topic_, floor_1_gateway_topic_,
        floor_2_gateway_topic_};
    for (std::size_t floor = 0; floor < gateway_topics.size(); ++floor) {
      gateway_subscribers_.push_back(
          node_handle_.subscribe<geometry_msgs::PoseArray>(
              gateway_topics[floor], 1,
              [this, floor](const geometry_msgs::PoseArray::ConstPtr& message) {
                if (message != nullptr) topology_gateways_[floor] = message;
              }));
    }
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2, &FrontierExplorer::floorCallback, this);
    // Legacy direct goal selection is disabled by default. Even when enabled
    // explicitly it publishes an internal proposal, never the final
    // /move_base_simple/goal topic.
    if (publish_goals_) {
      goal_publisher_ = node_handle_.advertise<geometry_msgs::PoseStamped>(
          goal_topic_, 1, false);
    }
    if (room_sequence_enabled_) {
      goal_subscriber_ = node_handle_.subscribe(
          navigation_goal_topic_, 2, &FrontierExplorer::goalCallback, this);
    }
    marker_publisher_ = node_handle_.advertise<visualization_msgs::MarkerArray>(
        marker_topic_, 1, true);
    raw_cluster_publisher_ = node_handle_.advertise<geometry_msgs::PoseArray>(
        raw_frontier_cluster_topic_, 1, false);
    cluster_publisher_ = node_handle_.advertise<geometry_msgs::PoseArray>(
        frontier_cluster_topic_, 1, false);
    viewpoint_candidate_publisher_ =
        node_handle_.advertise<geometry_msgs::PoseArray>(
            viewpoint_candidate_topic_, 1, false);
    structured_candidate_publisher_ =
        node_handle_.advertise<competition_exploration::ViewpointCandidateArray>(
            structured_candidate_topic_, 1, false);
    planner_reset_publisher_ = node_handle_.advertise<std_msgs::Empty>(
        planner_reset_topic_, 1, false);
    status_publisher_ = node_handle_.advertise<std_msgs::String>(
        status_topic_, 1, true);
    plan_client_ = node_handle_.serviceClient<nav_msgs::GetPlan>(plan_service_);
    enable_service_ = private_node_handle_.advertiseService(
        "set_enabled", &FrontierExplorer::setEnabled, this);
    timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / update_rate_), &FrontierExplorer::timerCallback,
        this);

    publishStatus(enabled_
                      ? (publish_goals_
                             ? "等待当前楼层全局代价地图和导航服务"
                             : "等待地图并生成多条件 Frontier（目标输出关闭）")
                      : "自主探索已关闭");
    ROS_INFO("Frontier 节点已启动：map=%s goal_output=%s rate=%.2f Hz。",
             floor_0_map_topic_.c_str(),
             publish_goals_ ? goal_topic_.c_str() : "disabled", update_rate_);
    if (restrict_to_floor_interior_) {
      ROS_INFO("探索目标限制在楼层内部：x=[%.2f, %.2f] m，y=[%.2f, %.2f] m。",
               interior_minimum_x_, interior_maximum_x_, interior_minimum_y_,
               interior_maximum_y_);
    }
    if (room_focused_exploration_) {
      ROS_INFO("房间优先探索已启用：房间 |x|=[%.2f, %.2f] m、y=[%.2f, %.2f] m；"
               "中央走廊仅作为搜索通道。",
               room_minimum_absolute_x_, room_maximum_absolute_x_,
               room_minimum_y_, room_maximum_y_);
    }
    if (frontier_value_filter_enabled_) {
      ROS_INFO("通用 Frontier 价值过滤已启用：最小未知面积 %.3f m^2；"
               "检测层不执行距离排序或候选截断。",
               minimum_unknown_area_);
    }
    if (room_sequence_enabled_) {
      ROS_INFO("房间顺序锁定已启用：每层 %d 个房间，未知率阈值 %.1f%%。",
               rooms_per_floor_, room_completion_unknown_ratio_ * 100.0);
    }
  }

 private:
  void loadParameters() {
    private_node_handle_.param("enabled", enabled_, true);
    private_node_handle_.param("publish_goals", publish_goals_, false);
    private_node_handle_.param("update_rate", update_rate_, 1.0);
    private_node_handle_.param("map_maximum_age", map_maximum_age_, 3.0);
    private_node_handle_.param("free_threshold", free_threshold_, 78);
    private_node_handle_.param("occupied_threshold", occupied_threshold_, 99);
    private_node_handle_.param("minimum_frontier_cells",
                               minimum_frontier_cells_, 20);
    private_node_handle_.param("unknown_backed_frontier_cells",
                               unknown_backed_frontier_cells_, 10);
    private_node_handle_.param("topology_frontier_cells",
                               topology_frontier_cells_, 5);
    private_node_handle_.param("large_unknown_region_area",
                               large_unknown_region_area_, 1.0);
    private_node_handle_.param("topology_gateway_radius",
                               topology_gateway_radius_, 0.80);
    private_node_handle_.param("geometric_narrow_passage_fallback",
                               geometric_narrow_passage_fallback_, true);
    private_node_handle_.param("geometric_narrow_passage_maximum_width",
                               geometric_narrow_passage_maximum_width_, 1.60);
    private_node_handle_.param("geometric_narrow_passage_search_distance",
                               geometric_narrow_passage_search_distance_,
                               2.0);
    private_node_handle_.param("frontier_value_filter_enabled",
                               frontier_value_filter_enabled_, true);
    private_node_handle_.param("minimum_goal_distance", minimum_goal_distance_,
                               0.60);
    private_node_handle_.param("goal_tolerance", goal_tolerance_, 0.40);
    private_node_handle_.param("goal_clearance", goal_clearance_, 0.30);
    private_node_handle_.param("information_gain_radius",
                               information_gain_radius_, 1.20);
    private_node_handle_.param("information_gain_weight",
                               information_gain_weight_, 1.0);
    private_node_handle_.param("path_distance_weight", path_distance_weight_,
                               0.35);
    private_node_handle_.param("heading_cost_weight", heading_cost_weight_,
                               0.80);
    private_node_handle_.param("reverse_heading_threshold",
                               reverse_heading_threshold_, 2.35619449);
    private_node_handle_.param("reverse_heading_penalty",
                               reverse_heading_penalty_, 2.0);
    private_node_handle_.param("maximum_plan_candidates",
                               maximum_plan_candidates_, 12);
    private_node_handle_.param("minimum_goal_hold_time",
                               minimum_goal_hold_time_, 4.0);
    private_node_handle_.param("frontier_match_distance",
                               frontier_match_distance_, 0.80);
    private_node_handle_.param("goal_switch_relative_improvement",
                               goal_switch_relative_improvement_, 0.30);
    private_node_handle_.param("goal_switch_minimum_improvement",
                               goal_switch_minimum_improvement_, 0.50);
    private_node_handle_.param("goal_timeout", goal_timeout_, 90.0);
    private_node_handle_.param("progress_timeout", progress_timeout_, 20.0);
    private_node_handle_.param("progress_distance", progress_distance_, 0.15);
    private_node_handle_.param("frontier_valid_radius", frontier_valid_radius_,
                               0.45);
    private_node_handle_.param("blacklist_radius", blacklist_radius_, 0.60);
    private_node_handle_.param("blacklist_duration", blacklist_duration_,
                               60.0);
    private_node_handle_.param("no_frontier_confirm_cycles",
                               no_frontier_confirm_cycles_, 5);
    private_node_handle_.param("minimum_unknown_area",
                               minimum_unknown_area_, 0.08);
    private_node_handle_.param("room_sequence_enabled",
                               room_sequence_enabled_, false);
    private_node_handle_.param("rooms_per_floor", rooms_per_floor_, 4);
    private_node_handle_.param("room_completion_unknown_ratio",
                               room_completion_unknown_ratio_, 0.10);
    private_node_handle_.param("room_completion_max_frontier_clusters",
                               room_completion_max_frontier_clusters_, 2);
    private_node_handle_.param("restrict_to_floor_interior",
                               restrict_to_floor_interior_, true);
    private_node_handle_.param("interior_minimum_x", interior_minimum_x_,
                               -10.0);
    private_node_handle_.param("interior_maximum_x", interior_maximum_x_,
                               10.0);
    private_node_handle_.param("interior_minimum_y", interior_minimum_y_,
                               0.0);
    private_node_handle_.param("interior_maximum_y", interior_maximum_y_,
                               36.0);
    private_node_handle_.param("room_focused_exploration",
                               room_focused_exploration_, false);
    private_node_handle_.param("room_minimum_absolute_x",
                               room_minimum_absolute_x_, 1.10);
    private_node_handle_.param("room_maximum_absolute_x",
                               room_maximum_absolute_x_, 9.50);
    private_node_handle_.param("room_minimum_y", room_minimum_y_, 7.85);
    private_node_handle_.param("room_maximum_y", room_maximum_y_, 35.91);
    private_node_handle_.param("room_boundary_margin", room_boundary_margin_,
                               0.30);
    private_node_handle_.param("corridor_route_minimum_x",
                               corridor_route_minimum_x_, -1.50);
    private_node_handle_.param("corridor_route_maximum_x",
                               corridor_route_maximum_x_, 1.50);
    private_node_handle_.param("corridor_route_minimum_y",
                               corridor_route_minimum_y_, 0.0);
    private_node_handle_.param("corridor_route_maximum_y",
                               corridor_route_maximum_y_, 35.60);
    private_node_handle_.param("room_goal_priority_bonus",
                               room_goal_priority_bonus_, 0.0);
    private_node_handle_.param<std::string>("base_frame", base_frame_, "base");
    private_node_handle_.param<std::string>(
        "goal_topic", goal_topic_,
        "/competition_exploration/frontier_goal_proposal");
    private_node_handle_.param<std::string>(
        "navigation_goal_topic", navigation_goal_topic_,
        "/move_base_simple/goal");
    private_node_handle_.param<std::string>(
        "plan_service", plan_service_,
        "/competition_navigation/cost_aware_plan");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_, "/competition_exploration/status");
    private_node_handle_.param<std::string>(
        "marker_topic", marker_topic_, "/competition_exploration/frontiers");
    private_node_handle_.param<std::string>(
        "frontier_cluster_topic", frontier_cluster_topic_,
        "/competition_exploration/frontier_clusters");
    private_node_handle_.param<std::string>(
        "raw_frontier_cluster_topic", raw_frontier_cluster_topic_,
        "/competition_exploration/raw_frontier_clusters");
    private_node_handle_.param<std::string>(
        "viewpoint_candidate_topic", viewpoint_candidate_topic_,
        "/competition_exploration/viewpoint_candidates");
    private_node_handle_.param<std::string>(
        "structured_candidate_topic", structured_candidate_topic_,
        "/competition_exploration/clustered_viewpoint_candidates");
    private_node_handle_.param("viewpoint_anchor_spacing",
                               viewpoint_anchor_spacing_, 0.80);
    private_node_handle_.param("viewpoint_maximum_anchors",
                               viewpoint_maximum_anchors_, 3);
    private_node_handle_.param("viewpoint_normal_search_radius",
                               viewpoint_normal_search_radius_, 0.60);
    private_node_handle_.param("viewpoint_clearance",
                               viewpoint_clearance_, 0.0);
    private_node_handle_.param("viewpoint_maximum_cost",
                               viewpoint_maximum_cost_, 0);
    private_node_handle_.param("reachability_maximum_cost",
                               reachability_maximum_cost_, 78);
    private_node_handle_.param("reachability_seed_search_radius",
                               reachability_seed_search_radius_, 0.30);
    private_node_handle_.param("viewpoint_min_distance",
                               viewpoint_min_distance_, 0.45);
    private_node_handle_.param("viewpoint_max_distance",
                               viewpoint_max_distance_, 1.20);
    private_node_handle_.param("viewpoint_distance_step",
                               viewpoint_distance_step_, 0.15);
    private_node_handle_.param("viewpoint_lateral_min",
                               viewpoint_lateral_min_, -0.45);
    private_node_handle_.param("viewpoint_lateral_max",
                               viewpoint_lateral_max_, 0.45);
    private_node_handle_.param("viewpoint_lateral_step",
                               viewpoint_lateral_step_, 0.15);
    private_node_handle_.param("viewpoint_sample_decimation",
                               viewpoint_sample_decimation_, 2);
    private_node_handle_.param("candidate_cluster_connect_distance",
                               candidate_cluster_connect_distance_, 0.23);
    private_node_handle_.param("candidate_cluster_tracking_distance",
                               candidate_cluster_tracking_distance_, 0.60);
    private_node_handle_.param("frontier_tracking_distance",
                               frontier_tracking_distance_, 1.00);
    private_node_handle_.param<std::string>(
        "planner_reset_topic", planner_reset_topic_, "/planning/reset");
    private_node_handle_.param<std::string>(
        "floor_0_map_topic", floor_0_map_topic_,
        "/global_costmap/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_1_map_topic", floor_1_map_topic_,
        "/global_costmap_floor_1/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_2_map_topic", floor_2_map_topic_,
        "/global_costmap_floor_2/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_0_gateway_topic", floor_0_gateway_topic_,
        "/competition_topology/floor_0/gateways");
    private_node_handle_.param<std::string>(
        "floor_1_gateway_topic", floor_1_gateway_topic_,
        "/competition_topology/floor_1/gateways");
    private_node_handle_.param<std::string>(
        "floor_2_gateway_topic", floor_2_gateway_topic_,
        "/competition_topology/floor_2/gateways");

    update_rate_ = std::max(0.1, update_rate_);
    map_maximum_age_ = std::max(0.5, map_maximum_age_);
    minimum_frontier_cells_ = std::max(1, minimum_frontier_cells_);
    unknown_backed_frontier_cells_ = std::max(1,
        std::min(minimum_frontier_cells_, unknown_backed_frontier_cells_));
    topology_frontier_cells_ = std::max(
        1, std::min(unknown_backed_frontier_cells_, topology_frontier_cells_));
    large_unknown_region_area_ = std::max(0.0, large_unknown_region_area_);
    topology_gateway_radius_ = std::max(0.05, topology_gateway_radius_);
    geometric_narrow_passage_maximum_width_ =
        std::max(0.20, geometric_narrow_passage_maximum_width_);
    geometric_narrow_passage_search_distance_ = std::max(
        geometric_narrow_passage_maximum_width_,
        geometric_narrow_passage_search_distance_);
    maximum_plan_candidates_ = std::max(1, maximum_plan_candidates_);
    no_frontier_confirm_cycles_ = std::max(1, no_frontier_confirm_cycles_);
    if (interior_minimum_x_ > interior_maximum_x_)
      std::swap(interior_minimum_x_, interior_maximum_x_);
    if (interior_minimum_y_ > interior_maximum_y_)
      std::swap(interior_minimum_y_, interior_maximum_y_);
    if (room_minimum_absolute_x_ > room_maximum_absolute_x_)
      std::swap(room_minimum_absolute_x_, room_maximum_absolute_x_);
    if (room_minimum_y_ > room_maximum_y_)
      std::swap(room_minimum_y_, room_maximum_y_);
    if (corridor_route_minimum_x_ > corridor_route_maximum_x_)
      std::swap(corridor_route_minimum_x_, corridor_route_maximum_x_);
    if (corridor_route_minimum_y_ > corridor_route_maximum_y_)
      std::swap(corridor_route_minimum_y_, corridor_route_maximum_y_);
    room_boundary_margin_ = std::max(0.0, room_boundary_margin_);
    heading_cost_weight_ = std::max(0.0, heading_cost_weight_);
    reverse_heading_threshold_ =
        std::max(0.0, std::min(M_PI, reverse_heading_threshold_));
    reverse_heading_penalty_ = std::max(0.0, reverse_heading_penalty_);
    frontier_match_distance_ = std::max(0.0, frontier_match_distance_);
    goal_switch_relative_improvement_ =
        std::max(0.0, goal_switch_relative_improvement_);
    goal_switch_minimum_improvement_ =
        std::max(0.0, goal_switch_minimum_improvement_);
    minimum_unknown_area_ = std::max(0.0, minimum_unknown_area_);
    rooms_per_floor_ = std::max(1, rooms_per_floor_);
    room_completion_unknown_ratio_ = std::max(
        0.0, std::min(1.0, room_completion_unknown_ratio_));
    room_completion_max_frontier_clusters_ =
        std::max(0, room_completion_max_frontier_clusters_);
    viewpoint_anchor_spacing_ = std::max(0.20, viewpoint_anchor_spacing_);
    viewpoint_maximum_anchors_ = std::max(1, viewpoint_maximum_anchors_);
    viewpoint_normal_search_radius_ =
        std::max(0.10, viewpoint_normal_search_radius_);
    viewpoint_clearance_ = std::max(0.0, viewpoint_clearance_);
    viewpoint_maximum_cost_ =
        std::max(0, std::min(free_threshold_, viewpoint_maximum_cost_));
    // Candidate landing safety and route connectivity have different
    // semantics.  A viewpoint must still lie on a zero-cost cell, while the
    // connectivity flood may cross non-lethal inflation cells.  Clamping the
    // latter to viewpoint_maximum_cost_ made every narrow inflated doorway
    // look disconnected before Cost-aware A* could validate it.
    reachability_maximum_cost_ =
        std::max(0, std::min(free_threshold_,
                             reachability_maximum_cost_));
    reachability_seed_search_radius_ =
        std::max(0.0, reachability_seed_search_radius_);
    viewpoint_min_distance_ = std::max(0.05, viewpoint_min_distance_);
    viewpoint_max_distance_ =
        std::max(viewpoint_min_distance_, viewpoint_max_distance_);
    viewpoint_distance_step_ = std::max(0.03, viewpoint_distance_step_);
    if (viewpoint_lateral_min_ > viewpoint_lateral_max_)
      std::swap(viewpoint_lateral_min_, viewpoint_lateral_max_);
    viewpoint_lateral_step_ = std::max(0.03, viewpoint_lateral_step_);
    viewpoint_sample_decimation_ = std::max(1, viewpoint_sample_decimation_);
    candidate_cluster_connect_distance_ =
        std::max(viewpoint_distance_step_,
                 candidate_cluster_connect_distance_);
    candidate_cluster_tracking_distance_ =
        std::max(candidate_cluster_connect_distance_,
                 candidate_cluster_tracking_distance_);
    frontier_tracking_distance_ = std::max(
        candidate_cluster_tracking_distance_, frontier_tracking_distance_);
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr) return;
    const int next_floor = std::max(0, std::min(2, message->data));
    if (next_floor == active_floor_) return;
    if (active_goal_) publishHoldGoal();
    active_floor_ = next_floor;
    active_goal_ = false;
    active_room_id_ = -1;
    no_frontier_cycles_ = 0;
    completion_hold_sent_ = false;
    publishEmptyFrontiers("");
    publishStatus("楼层切换，等待第 " + std::to_string(active_floor_ + 1) +
                  " 层地图更新");
  }

  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
    if (message == nullptr || !room_sequence_enabled_) return;
    const int selected_room = roomIdForPoint(message->pose.position);
    if (selected_room < 0) return;
    if (selected_room != active_room_id_) {
      active_room_id_ = selected_room;
      ROS_INFO("收到导航目标，锁定第 %d 个房间。", active_room_id_ + 1);
    }
  }

  bool setEnabled(std_srvs::SetBool::Request& request,
                  std_srvs::SetBool::Response& response) {
    enabled_ = request.data;
    active_goal_ = false;
    if (!enabled_) active_room_id_ = -1;
    no_frontier_cycles_ = 0;
    completion_hold_sent_ = false;
    if (!enabled_) {
      publishHoldGoal();
      publishEmptyFrontiers("");
    }
    response.success = true;
    response.message = enabled_ ? "自主探索已启用" : "自主探索已关闭";
    publishStatus(response.message);
    return true;
  }

  void publishStatus(const std::string& text) {
    std_msgs::String message;
    message.data = text;
    status_publisher_.publish(message);
  }

  static std::size_t indexOf(const nav_msgs::OccupancyGrid& map, int x,
                             int y) {
    return static_cast<std::size_t>(y) * map.info.width +
           static_cast<std::size_t>(x);
  }

  static bool inside(const nav_msgs::OccupancyGrid& map, int x, int y) {
    return x >= 0 && y >= 0 && x < static_cast<int>(map.info.width) &&
           y < static_cast<int>(map.info.height);
  }

  bool isFree(const nav_msgs::OccupancyGrid& map, int x, int y) const {
    if (!inside(map, x, y)) return false;
    const int value = map.data[indexOf(map, x, y)];
    return value >= 0 && value <= free_threshold_;
  }

  bool isUnknown(const nav_msgs::OccupancyGrid& map, int x, int y) const {
    return inside(map, x, y) && map.data[indexOf(map, x, y)] < 0;
  }

  bool pointInFloorInterior(const geometry_msgs::Point& point) const {
    if (!restrict_to_floor_interior_) return true;
    return point.x >= interior_minimum_x_ &&
           point.x <= interior_maximum_x_ &&
           point.y >= interior_minimum_y_ &&
           point.y <= interior_maximum_y_;
  }

  bool pointInRoomArea(const geometry_msgs::Point& point) const {
    if (!pointInFloorInterior(point)) return false;
    const double absolute_x = std::abs(point.x);
    return absolute_x >=
               room_minimum_absolute_x_ + room_boundary_margin_ &&
           absolute_x <=
               room_maximum_absolute_x_ - room_boundary_margin_ &&
           point.y >= room_minimum_y_ + room_boundary_margin_ &&
           point.y <= room_maximum_y_ - room_boundary_margin_;
  }

  bool pointInCorridorRoute(const geometry_msgs::Point& point) const {
    if (!pointInFloorInterior(point)) return false;
    return point.x >= corridor_route_minimum_x_ &&
           point.x <= corridor_route_maximum_x_ &&
           point.y >= corridor_route_minimum_y_ &&
           point.y <= corridor_route_maximum_y_;
  }

  bool inExplorationArea(const nav_msgs::OccupancyGrid& map, int x,
                         int y) const {
    if (!inside(map, x, y)) return false;
    const geometry_msgs::Point point = cellToWorld(map, Cell{x, y});
    if (room_focused_exploration_) {
      return pointInRoomArea(point) || pointInCorridorRoute(point);
    }
    return pointInFloorInterior(point);
  }

  bool cellInRoomArea(const nav_msgs::OccupancyGrid& map, int x,
                      int y) const {
    return inside(map, x, y) &&
           pointInRoomArea(cellToWorld(map, Cell{x, y}));
  }

  int roomIdForPoint(const geometry_msgs::Point& point) const {
    if (!room_sequence_enabled_ || !pointInRoomArea(point)) return -1;
    const int pair_count = (rooms_per_floor_ + 1) / 2;
    if (pair_count <= 0) return -1;
    const double segment_length =
        (room_maximum_y_ - room_minimum_y_) /
        static_cast<double>(pair_count);
    if (segment_length <= 0.0) return -1;
    int segment = static_cast<int>(std::floor(
        (point.y - room_minimum_y_) / segment_length));
    segment = std::max(0, std::min(pair_count - 1, segment));
    const bool right_room = point.x >= 0.0;
    const int room_id = segment * 2 + (right_room ? 1 : 0);
    return room_id < rooms_per_floor_ ? room_id : -1;
  }

  bool clusterBelongsToRoom(const nav_msgs::OccupancyGrid& map,
                            const FrontierCluster& cluster,
                            int room_id) const {
    if (room_id < 0) return true;
    for (const Cell& cell : cluster.cells) {
      if (roomIdForPoint(cellToWorld(map, cell)) == room_id) return true;
    }
    return false;
  }

  std::vector<FrontierCluster> filterClustersToRoom(
      const nav_msgs::OccupancyGrid& map,
      const std::vector<FrontierCluster>& clusters, int room_id) const {
    if (!room_sequence_enabled_ || room_id < 0) return clusters;
    std::vector<FrontierCluster> filtered;
    filtered.reserve(clusters.size());
    for (const FrontierCluster& cluster : clusters) {
      if (clusterBelongsToRoom(map, cluster, room_id))
        filtered.push_back(cluster);
    }
    return filtered;
  }

  bool roomIsComplete(const nav_msgs::OccupancyGrid& map,
                      const std::vector<FrontierCluster>& clusters,
                      int room_id) const {
    if (!room_sequence_enabled_ || room_id < 0) return true;
    std::size_t room_cells = 0;
    std::size_t unknown_cells = 0;
    for (int y = 0; y < static_cast<int>(map.info.height); ++y) {
      for (int x = 0; x < static_cast<int>(map.info.width); ++x) {
        if (roomIdForPoint(cellToWorld(map, Cell{x, y})) != room_id)
          continue;
        ++room_cells;
        if (isUnknown(map, x, y)) ++unknown_cells;
      }
    }
    if (room_cells == 0) return false;
    const double unknown_ratio = static_cast<double>(unknown_cells) /
                                 static_cast<double>(room_cells);
    int frontier_clusters = 0;
    for (const FrontierCluster& cluster : clusters) {
      if (clusterBelongsToRoom(map, cluster, room_id)) ++frontier_clusters;
    }
    return unknown_ratio <= room_completion_unknown_ratio_ &&
           frontier_clusters <= room_completion_max_frontier_clusters_;
  }

  bool isInteriorUnknown(const nav_msgs::OccupancyGrid& map, int x,
                         int y) const {
    return inExplorationArea(map, x, y) && isUnknown(map, x, y);
  }

  bool isFrontierCell(const nav_msgs::OccupancyGrid& map, int x, int y) const {
    if (!inExplorationArea(map, x, y) || !isFree(map, x, y)) return false;
    constexpr int dx[4] = {1, -1, 0, 0};
    constexpr int dy[4] = {0, 0, 1, -1};
    for (int i = 0; i < 4; ++i) {
      if (isInteriorUnknown(map, x + dx[i], y + dy[i])) return true;
    }
    return false;
  }

  double originYaw(const nav_msgs::OccupancyGrid& map) const {
    return tf2::getYaw(map.info.origin.orientation);
  }

  geometry_msgs::Point cellToWorld(const nav_msgs::OccupancyGrid& map,
                                   const Cell& cell) const {
    const double yaw = originYaw(map);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double local_x = (static_cast<double>(cell.x) + 0.5) *
                           map.info.resolution;
    const double local_y = (static_cast<double>(cell.y) + 0.5) *
                           map.info.resolution;
    geometry_msgs::Point point;
    point.x = map.info.origin.position.x + c * local_x - s * local_y;
    point.y = map.info.origin.position.y + s * local_x + c * local_y;
    point.z = map.info.origin.position.z;
    return point;
  }

  bool worldToCell(const nav_msgs::OccupancyGrid& map,
                   const geometry_msgs::Point& point, Cell* cell) const {
    if (cell == nullptr) return false;
    const double yaw = originYaw(map);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double dx = point.x - map.info.origin.position.x;
    const double dy = point.y - map.info.origin.position.y;
    const double local_x = c * dx + s * dy;
    const double local_y = -s * dx + c * dy;
    cell->x = static_cast<int>(std::floor(local_x / map.info.resolution));
    cell->y = static_cast<int>(std::floor(local_y / map.info.resolution));
    return inside(map, cell->x, cell->y);
  }

  bool strictlyTraversable(const nav_msgs::OccupancyGrid& map, int x,
                           int y) const {
    if (!inside(map, x, y)) return false;
    const int value = map.data[indexOf(map, x, y)];
    return value >= 0 && value <= reachability_maximum_cost_;
  }

  std::vector<std::uint8_t> traversableReachableMask(
      const nav_msgs::OccupancyGrid& map,
      const geometry_msgs::Point& robot,
      bool* seed_found) const {
    const std::size_t cell_count =
        static_cast<std::size_t>(map.info.width) * map.info.height;
    std::vector<std::uint8_t> reachable(cell_count, 0U);
    if (seed_found != nullptr) *seed_found = false;
    if (cell_count == 0U || map.data.size() != cell_count) return reachable;

    Cell requested_seed;
    if (!worldToCell(map, robot, &requested_seed)) return reachable;
    Cell seed = requested_seed;
    if (!strictlyTraversable(map, seed.x, seed.y)) {
      bool found = false;
      const int requested_value = map.data[indexOf(
          map, requested_seed.x, requested_seed.y)];
      if (requested_value >= 0 && requested_value < occupied_threshold_) {
        std::queue<Cell> seed_search;
        std::vector<std::uint8_t> seed_visited(cell_count, 0U);
        seed_search.push(requested_seed);
        seed_visited[indexOf(map, requested_seed.x, requested_seed.y)] = 1U;
        constexpr int seed_dx[4] = {1, -1, 0, 0};
        constexpr int seed_dy[4] = {0, 0, 1, -1};
        while (!seed_search.empty() && !found) {
          const Cell current = seed_search.front();
          seed_search.pop();
          if (strictlyTraversable(map, current.x, current.y)) {
            seed = current;
            found = true;
            break;
          }
          for (int direction = 0; direction < 4; ++direction) {
            const Cell next{current.x + seed_dx[direction],
                            current.y + seed_dy[direction]};
            if (!inside(map, next.x, next.y)) continue;
            const double distance = std::hypot(
                static_cast<double>(next.x - requested_seed.x),
                static_cast<double>(next.y - requested_seed.y)) *
                map.info.resolution;
            if (distance > reachability_seed_search_radius_ + 1e-6) continue;
            const std::size_t next_index = indexOf(map, next.x, next.y);
            const int next_value = map.data[next_index];
            if (seed_visited[next_index] || next_value < 0 ||
                next_value >= occupied_threshold_) {
              continue;
            }
            seed_visited[next_index] = 1U;
            seed_search.push(next);
          }
        }
      }
      if (!found) return reachable;
    }

    if (seed_found != nullptr) *seed_found = true;
    std::queue<Cell> pending;
    pending.push(seed);
    reachable[indexOf(map, seed.x, seed.y)] = 1U;
    constexpr int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    constexpr int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!pending.empty()) {
      const Cell current = pending.front();
      pending.pop();
      for (int direction = 0; direction < 8; ++direction) {
        const Cell next{current.x + dx[direction],
                        current.y + dy[direction]};
        if (!strictlyTraversable(map, next.x, next.y)) continue;
        const std::size_t next_index = indexOf(map, next.x, next.y);
        if (reachable[next_index]) continue;
        if (dx[direction] != 0 && dy[direction] != 0 &&
            (!strictlyTraversable(map, current.x + dx[direction],
                                  current.y) ||
             !strictlyTraversable(map, current.x,
                                  current.y + dy[direction]))) {
          continue;
        }
        reachable[next_index] = 1U;
        pending.push(next);
      }
    }
    return reachable;
  }

  bool nearTopologyGateway(const nav_msgs::OccupancyGrid& map,
                           const FrontierCluster& cluster) const {
    if (cluster.cells.empty()) return false;
    const auto& gateways =
        topology_gateways_[static_cast<std::size_t>(active_floor_)];
    if (gateways == nullptr || gateways->poses.empty() ||
        (!gateways->header.frame_id.empty() &&
         gateways->header.frame_id != map.header.frame_id)) {
      return false;
    }
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const Cell& cell : cluster.cells) {
      const geometry_msgs::Point point = cellToWorld(map, cell);
      mean_x += point.x;
      mean_y += point.y;
    }
    mean_x /= cluster.cells.size();
    mean_y /= cluster.cells.size();
    return std::any_of(
        gateways->poses.begin(), gateways->poses.end(),
        [this, mean_x, mean_y](const geometry_msgs::Pose& gateway) {
          return std::hypot(gateway.position.x - mean_x,
                            gateway.position.y - mean_y) <=
                 topology_gateway_radius_;
        });
  }

  bool nearGeometricNarrowPassage(
      const nav_msgs::OccupancyGrid& map,
      const FrontierCluster& cluster) const {
    if (!geometric_narrow_passage_fallback_ || cluster.cells.empty() ||
        map.info.resolution <= 0.0) {
      return false;
    }
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const Cell& cell : cluster.cells) {
      mean_x += cell.x;
      mean_y += cell.y;
    }
    const int center_x = static_cast<int>(std::lround(
        mean_x / static_cast<double>(cluster.cells.size())));
    const int center_y = static_cast<int>(std::lround(
        mean_y / static_cast<double>(cluster.cells.size())));
    const int maximum_steps = static_cast<int>(std::ceil(
        geometric_narrow_passage_search_distance_ / map.info.resolution));
    auto wall_distance = [&](const int dx, const int dy) -> double {
      for (int step = 1; step <= maximum_steps; ++step) {
        const int x = center_x + dx * step;
        const int y = center_y + dy * step;
        if (!inside(map, x, y) || !inExplorationArea(map, x, y))
          return step * map.info.resolution;
        const int8_t value = map.data[indexOf(map, x, y)];
        if (value < 0) return std::numeric_limits<double>::infinity();
        if (value >= occupied_threshold_)
          return step * map.info.resolution;
      }
      return std::numeric_limits<double>::infinity();
    };
    const double horizontal = wall_distance(-1, 0) + wall_distance(1, 0);
    const double vertical = wall_distance(0, -1) + wall_distance(0, 1);
    const double minimum_width = 2.0 * goal_clearance_;
    return (std::isfinite(horizontal) && horizontal >= minimum_width &&
            horizontal <= geometric_narrow_passage_maximum_width_) ||
           (std::isfinite(vertical) && vertical >= minimum_width &&
            vertical <= geometric_narrow_passage_maximum_width_);
  }

  std::vector<FrontierCluster> extractFrontiers(
      const nav_msgs::OccupancyGrid& map) const {
    const std::size_t count = static_cast<std::size_t>(map.info.width) *
                              map.info.height;
    std::vector<std::uint8_t> frontier(count, 0);
    std::vector<std::uint8_t> visited(count, 0);
    for (int y = 0; y < static_cast<int>(map.info.height); ++y) {
      for (int x = 0; x < static_cast<int>(map.info.width); ++x) {
        if (isFrontierCell(map, x, y)) frontier[indexOf(map, x, y)] = 1;
      }
    }

    std::vector<FrontierCluster> clusters;
    for (int y = 0; y < static_cast<int>(map.info.height); ++y) {
      for (int x = 0; x < static_cast<int>(map.info.width); ++x) {
        const std::size_t seed_index = indexOf(map, x, y);
        if (!frontier[seed_index] || visited[seed_index]) continue;
        FrontierCluster cluster;
        std::queue<Cell> queue;
        queue.push({x, y});
        visited[seed_index] = 1;
        while (!queue.empty()) {
          const Cell cell = queue.front();
          queue.pop();
          cluster.cells.push_back(cell);
          for (int oy = -1; oy <= 1; ++oy) {
            for (int ox = -1; ox <= 1; ++ox) {
              if (ox == 0 && oy == 0) continue;
              const int nx = cell.x + ox;
              const int ny = cell.y + oy;
              if (!inside(map, nx, ny)) continue;
              const std::size_t next_index = indexOf(map, nx, ny);
              if (frontier[next_index] && !visited[next_index]) {
                visited[next_index] = 1;
                queue.push({nx, ny});
              }
            }
          }
        }
        // Do not discard a cluster with the ordinary threshold here.  Small
        // clusters may border a large unknown component or mark a Gateway.
        if (static_cast<int>(cluster.cells.size()) >=
            topology_frontier_cells_)
          clusters.push_back(std::move(cluster));
      }
    }
    if (clusters.empty() || map.info.resolution <= 0.0)
      return clusters;

    // Label each connected unknown component once. This also lets every
    // Frontier use the same hard minimum unknown-region area threshold.
    std::vector<int> labels(count, -1);
    std::vector<UnknownRegion> regions;
    constexpr int dx[4] = {1, -1, 0, 0};
    constexpr int dy[4] = {0, 0, 1, -1};
    for (int y = 0; y < static_cast<int>(map.info.height); ++y) {
      for (int x = 0; x < static_cast<int>(map.info.width); ++x) {
        const std::size_t seed_index = indexOf(map, x, y);
        if (!isInteriorUnknown(map, x, y) || labels[seed_index] >= 0)
          continue;

        const int region_id = static_cast<int>(regions.size());
        regions.emplace_back();
        std::queue<Cell> queue;
        queue.push({x, y});
        labels[seed_index] = region_id;
        while (!queue.empty()) {
          const Cell cell = queue.front();
          queue.pop();
          ++regions[region_id].cells;
          for (int i = 0; i < 4; ++i) {
            const int nx = cell.x + dx[i];
            const int ny = cell.y + dy[i];
            if (!isInteriorUnknown(map, nx, ny)) continue;
            const std::size_t next_index = indexOf(map, nx, ny);
            if (labels[next_index] >= 0) continue;
            labels[next_index] = region_id;
            queue.push({nx, ny});
          }
        }

        const double area = regions[region_id].cells *
                            map.info.resolution * map.info.resolution;
        regions[region_id].area = area;
        if (area < minimum_unknown_area_) continue;
        regions[region_id].large_enough = true;
      }
    }

    std::vector<FrontierCluster> filtered;
    filtered.reserve(clusters.size());
    for (FrontierCluster& cluster : clusters) {
      bool adjacent_unknown = false;
      bool adjacent_valuable_unknown = false;
      bool adjacent_large_unknown = false;
      for (const Cell& cell : cluster.cells) {
        for (int i = 0; i < 4; ++i) {
          const int nx = cell.x + dx[i];
          const int ny = cell.y + dy[i];
          if (!inside(map, nx, ny) || !isInteriorUnknown(map, nx, ny))
            continue;
          const int region_id = labels[indexOf(map, nx, ny)];
          if (region_id < 0) continue;
          adjacent_unknown = true;
          adjacent_valuable_unknown =
              adjacent_valuable_unknown || regions[region_id].large_enough;
          adjacent_large_unknown = adjacent_large_unknown ||
              regions[region_id].area >= large_unknown_region_area_;
        }
      }
      const int cell_count = static_cast<int>(cluster.cells.size());
      const bool normal_frontier =
          cell_count >= minimum_frontier_cells_ && adjacent_unknown &&
          (!frontier_value_filter_enabled_ || adjacent_valuable_unknown);
      const bool unknown_backed =
          cell_count >= unknown_backed_frontier_cells_ &&
          adjacent_large_unknown;
      const bool topology_valuable =
          cell_count >= topology_frontier_cells_ && adjacent_valuable_unknown &&
          (nearTopologyGateway(map, cluster) ||
           nearGeometricNarrowPassage(map, cluster));
      if (adjacent_valuable_unknown &&
          (normal_frontier || unknown_backed || topology_valuable)) {
        cluster.unknown_backed = unknown_backed;
        cluster.topology_valuable = topology_valuable;
        filtered.push_back(std::move(cluster));
      }
    }
    return filtered;
  }

  geometry_msgs::Pose frontierClusterPose(
      const nav_msgs::OccupancyGrid& map,
      const FrontierCluster& cluster) const {
    geometry_msgs::Pose pose;
    pose.orientation.w = 1.0;
    if (cluster.cells.empty()) return pose;

    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const Cell& cell : cluster.cells) {
      mean_x += static_cast<double>(cell.x);
      mean_y += static_cast<double>(cell.y);
    }
    mean_x /= static_cast<double>(cluster.cells.size());
    mean_y /= static_cast<double>(cluster.cells.size());

    // 不能直接发布簇坐标的算术平均值。弯曲、U形或环形 Frontier 的
    // 平均点可能落在已知自由区、障碍物内部，甚至未知区，导致 RViz
    // 和 NBV 出现“白色区域里的幽灵 Frontier”。选取距离均值最近的
    // 真实 Frontier 格，保证发布点自身为 free 且四邻域确有 unknown。
    const Cell* representative = &cluster.cells.front();
    double nearest_squared = std::numeric_limits<double>::infinity();
    for (const Cell& cell : cluster.cells) {
      const double dx = static_cast<double>(cell.x) - mean_x;
      const double dy = static_cast<double>(cell.y) - mean_y;
      const double squared = dx * dx + dy * dy;
      if (squared < nearest_squared) {
        nearest_squared = squared;
        representative = &cell;
      }
    }
    pose.position = cellToWorld(map, *representative);

    double unknown_dx = 0.0;
    double unknown_dy = 0.0;
    constexpr int dx[4] = {1, -1, 0, 0};
    constexpr int dy[4] = {0, 0, 1, -1};
    for (int index = 0; index < 4; ++index) {
      if (isInteriorUnknown(map, representative->x + dx[index],
                            representative->y + dy[index])) {
        unknown_dx += static_cast<double>(dx[index]);
        unknown_dy += static_cast<double>(dy[index]);
      }
    }

    const double local_yaw =
        std::hypot(unknown_dx, unknown_dy) > 1e-6
            ? std::atan2(unknown_dy, unknown_dx)
            : 0.0;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, originYaw(map) + local_yaw);
    pose.orientation = tf2::toMsg(orientation);
    return pose;
  }

  void publishFrontierClusters(
      const nav_msgs::OccupancyGrid& map,
      const std::vector<FrontierCluster>& clusters,
      const ros::Publisher& publisher) {
    geometry_msgs::PoseArray message;
    message.header.frame_id = map.header.frame_id;
    message.header.stamp = ros::Time::now();
    message.poses.reserve(clusters.size());
    for (const FrontierCluster& cluster : clusters) {
      const geometry_msgs::Pose pose = frontierClusterPose(map, cluster);
      Cell representative;
      if (!worldToCell(map, pose.position, &representative) ||
          !isFrontierCell(map, representative.x, representative.y)) {
        ROS_ERROR_THROTTLE(
            2.0,
            "拒绝发布非法 Frontier：代表点不是 free→unknown 的真实边界格。"
            "这通常表示簇中心计算或地图坐标转换存在错误。");
        continue;
      }
      message.poses.push_back(pose);
    }
    publisher.publish(message);
  }

  std::vector<Cell> frontierAnchors(
      const nav_msgs::OccupancyGrid& map,
      const FrontierCluster& cluster) const {
    if (cluster.cells.empty()) return {};

    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const Cell& cell : cluster.cells) {
      mean_x += cell.x;
      mean_y += cell.y;
    }
    mean_x /= static_cast<double>(cluster.cells.size());
    mean_y /= static_cast<double>(cluster.cells.size());

    double covariance_xx = 0.0;
    double covariance_xy = 0.0;
    double covariance_yy = 0.0;
    for (const Cell& cell : cluster.cells) {
      const double dx = static_cast<double>(cell.x) - mean_x;
      const double dy = static_cast<double>(cell.y) - mean_y;
      covariance_xx += dx * dx;
      covariance_xy += dx * dy;
      covariance_yy += dy * dy;
    }
    const double axis_yaw = 0.5 * std::atan2(
        2.0 * covariance_xy, covariance_xx - covariance_yy);
    const double axis_x = std::cos(axis_yaw);
    const double axis_y = std::sin(axis_yaw);

    std::vector<std::pair<double, Cell>> ordered;
    ordered.reserve(cluster.cells.size());
    for (const Cell& cell : cluster.cells) {
      const double projection =
          (static_cast<double>(cell.x) - mean_x) * axis_x +
          (static_cast<double>(cell.y) - mean_y) * axis_y;
      ordered.push_back({projection, cell});
    }
    std::sort(ordered.begin(), ordered.end(),
              [](const std::pair<double, Cell>& left,
                 const std::pair<double, Cell>& right) {
                if (left.first != right.first) return left.first < right.first;
                if (left.second.x != right.second.x)
                  return left.second.x < right.second.x;
                return left.second.y < right.second.y;
              });

    const double frontier_length =
        (ordered.back().first - ordered.front().first) * map.info.resolution;
    const int anchor_count = std::min(
        viewpoint_maximum_anchors_,
        std::max(1, 1 + static_cast<int>(std::floor(
                            frontier_length / viewpoint_anchor_spacing_))));
    std::vector<Cell> anchors;
    anchors.reserve(static_cast<std::size_t>(anchor_count));
    std::unordered_set<std::size_t> used;
    for (int index = 0; index < anchor_count; ++index) {
      const double quantile = static_cast<double>(index + 1) /
                              static_cast<double>(anchor_count + 1);
      const std::size_t ordered_index = static_cast<std::size_t>(std::lround(
          quantile * static_cast<double>(ordered.size() - 1)));
      const Cell anchor = ordered[ordered_index].second;
      if (used.insert(indexOf(map, anchor.x, anchor.y)).second)
        anchors.push_back(anchor);
    }
    if (anchors.empty()) anchors.push_back(ordered[ordered.size() / 2].second);
    return anchors;
  }

  bool localUnknownDirection(const nav_msgs::OccupancyGrid& map,
                             const Cell& anchor, double* world_x,
                             double* world_y) const {
    if (world_x == nullptr || world_y == nullptr ||
        map.info.resolution <= 0.0) {
      return false;
    }
    const int radius = std::max(
        1, static_cast<int>(std::ceil(viewpoint_normal_search_radius_ /
                                     map.info.resolution)));
    double sum_x = 0.0;
    double sum_y = 0.0;
    double nearest_distance = std::numeric_limits<double>::infinity();
    double nearest_x = 0.0;
    double nearest_y = 0.0;
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (ox == 0 && oy == 0) continue;
        const double distance = std::hypot(static_cast<double>(ox),
                                           static_cast<double>(oy));
        if (distance > static_cast<double>(radius) ||
            !isInteriorUnknown(map, anchor.x + ox, anchor.y + oy)) {
          continue;
        }
        const double weight = 1.0 / std::max(1.0, distance * distance);
        sum_x += static_cast<double>(ox) * weight;
        sum_y += static_cast<double>(oy) * weight;
        if (distance < nearest_distance) {
          nearest_distance = distance;
          nearest_x = static_cast<double>(ox);
          nearest_y = static_cast<double>(oy);
        }
      }
    }
    if (!std::isfinite(nearest_distance)) return false;
    if (std::hypot(sum_x, sum_y) < 1e-6) {
      sum_x = nearest_x;
      sum_y = nearest_y;
    }

    const double map_yaw = originYaw(map);
    const double c = std::cos(map_yaw);
    const double s = std::sin(map_yaw);
    const double rotated_x = c * sum_x - s * sum_y;
    const double rotated_y = s * sum_x + c * sum_y;
    const double norm = std::hypot(rotated_x, rotated_y);
    if (norm < 1e-6) return false;
    *world_x = rotated_x / norm;
    *world_y = rotated_y / norm;
    return true;
  }

  bool viewpointFootprintSafe(const nav_msgs::OccupancyGrid& map,
                              const Cell& center) const {
    if (!inside(map, center.x, center.y) ||
        !inExplorationArea(map, center.x, center.y)) {
      return false;
    }
    const int radius = std::max(
        0, static_cast<int>(std::ceil(viewpoint_clearance_ /
                                     map.info.resolution)));
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            viewpoint_clearance_) {
          continue;
        }
        const int x = center.x + ox;
        const int y = center.y + oy;
        // The ROI limits autonomous goal centers, not the physical footprint.
        // Requiring every footprint cell to remain inside the semantic ROI
        // incorrectly rejects safe viewpoints next to the building boundary.
        if (!inside(map, x, y)) return false;
        const int value = map.data[indexOf(map, x, y)];
        if (value < 0 || value > viewpoint_maximum_cost_) return false;
      }
    }
    return true;
  }

  bool rayVisibleToTarget(const nav_msgs::OccupancyGrid& map, Cell from,
                          const Cell& to) const {
    int dx = std::abs(to.x - from.x);
    int sx = from.x < to.x ? 1 : -1;
    int dy = -std::abs(to.y - from.y);
    int sy = from.y < to.y ? 1 : -1;
    int error = dx + dy;
    while (true) {
      if (!inside(map, from.x, from.y) ||
          !inExplorationArea(map, from.x, from.y)) {
        return false;
      }
      const int value = map.data[indexOf(map, from.x, from.y)];
      // Unknown is the observation target, not a collision. Only a known
      // occupied cell blocks line of sight.
      if (value >= occupied_threshold_) return false;
      if (from.x == to.x && from.y == to.y) return true;
      const int doubled_error = 2 * error;
      if (doubled_error >= dy) {
        error += dy;
        from.x += sx;
      }
      if (doubled_error <= dx) {
        error += dx;
        from.y += sy;
      }
    }
  }

  bool locallyConnectedWithoutWall(const nav_msgs::OccupancyGrid& map,
                                   Cell from, const Cell& to) const {
    int dx = std::abs(to.x - from.x);
    int sx = from.x < to.x ? 1 : -1;
    int dy = -std::abs(to.y - from.y);
    int sy = from.y < to.y ? 1 : -1;
    int error = dx + dy;
    while (true) {
      if (!inside(map, from.x, from.y) ||
          !inExplorationArea(map, from.x, from.y)) {
        return false;
      }
      const int value = map.data[indexOf(map, from.x, from.y)];
      if (value < 0 || value > viewpoint_maximum_cost_) return false;
      if (from.x == to.x && from.y == to.y) return true;
      const int doubled_error = 2 * error;
      if (doubled_error >= dy) {
        error += dy;
        from.x += sx;
      }
      if (doubled_error <= dx) {
        error += dx;
        from.y += sy;
      }
    }
  }

  double localUnknownArea(const nav_msgs::OccupancyGrid& map,
                          const Cell& center) const {
    const int radius = std::max(
        1, static_cast<int>(std::ceil(information_gain_radius_ /
                                     map.info.resolution)));
    int count = 0;
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            information_gain_radius_) {
          continue;
        }
        if (isInteriorUnknown(map, center.x + ox, center.y + oy)) ++count;
      }
    }
    return static_cast<double>(count) * map.info.resolution *
           map.info.resolution;
  }

  std::vector<Cell> frontierUnknownTargets(
      const nav_msgs::OccupancyGrid& map,
      const FrontierCluster& cluster) const {
    std::vector<Cell> targets;
    std::unordered_set<std::size_t> used;
    constexpr int dx[4] = {1, -1, 0, 0};
    constexpr int dy[4] = {0, 0, 1, -1};
    for (const Cell& cell : cluster.cells) {
      for (int i = 0; i < 4; ++i) {
        const Cell target{cell.x + dx[i], cell.y + dy[i]};
        if (!isInteriorUnknown(map, target.x, target.y)) continue;
        if (used.insert(indexOf(map, target.x, target.y)).second)
          targets.push_back(target);
      }
    }
    return targets;
  }

  bool visibleFrontierTargets(const nav_msgs::OccupancyGrid& map,
                              const Cell& candidate,
                              const std::vector<Cell>& targets,
                              double* yaw) const {
    if (yaw == nullptr) return false;
    const geometry_msgs::Point origin = cellToWorld(map, candidate);
    double direction_x = 0.0;
    double direction_y = 0.0;
    int visible = 0;
    for (const Cell& target : targets) {
      if (!rayVisibleToTarget(map, candidate, target)) continue;
      const geometry_msgs::Point point = cellToWorld(map, target);
      const double dx = point.x - origin.x;
      const double dy = point.y - origin.y;
      const double distance = std::hypot(dx, dy);
      if (distance < 1e-6) continue;
      direction_x += dx / distance;
      direction_y += dy / distance;
      ++visible;
    }
    if (visible == 0 || std::hypot(direction_x, direction_y) < 1e-6)
      return false;
    *yaw = std::atan2(direction_y, direction_x);
    return true;
  }

  std::vector<CandidateSample> generateClusterSamples(
      const nav_msgs::OccupancyGrid& map, const FrontierCluster& cluster,
      CandidateFunnel* funnel) const {
    const std::vector<Cell> anchors = frontierAnchors(map, cluster);
    if (funnel != nullptr) funnel->anchors += anchors.size();
    const std::vector<Cell> targets = frontierUnknownTargets(map, cluster);
    std::vector<CandidateSample> output;
    std::unordered_set<std::size_t> used_cells;

    for (const Cell& anchor : anchors) {
      double normal_x = 0.0;
      double normal_y = 0.0;
      if (!localUnknownDirection(map, anchor, &normal_x, &normal_y)) continue;
      const double tangent_x = -normal_y;
      const double tangent_y = normal_x;
      const geometry_msgs::Point anchor_point = cellToWorld(map, anchor);
      int distance_index = 0;
      for (double standoff = viewpoint_min_distance_;
           standoff <= viewpoint_max_distance_ + 1e-6;
           standoff += viewpoint_distance_step_, ++distance_index) {
        int lateral_index = 0;
        for (double lateral = viewpoint_lateral_min_;
             lateral <= viewpoint_lateral_max_ + 1e-6;
             lateral += viewpoint_lateral_step_, ++lateral_index) {
          // Checkerboard decimation preserves the full radial/lateral extent
          // while reducing the dense grid by exactly one half for stride 2.
          if ((distance_index + lateral_index) %
                  viewpoint_sample_decimation_ !=
              0) {
            continue;
          }
          if (funnel != nullptr) ++funnel->raw;
          geometry_msgs::Point requested;
          requested.x = anchor_point.x - standoff * normal_x +
                        lateral * tangent_x;
          requested.y = anchor_point.y - standoff * normal_y +
                        lateral * tangent_y;
          requested.z = anchor_point.z;
          if (!pointInFloorInterior(requested)) {
            if (funnel != nullptr) ++funnel->reject_roi;
            continue;
          }
          Cell candidate_cell;
          if (!worldToCell(map, requested, &candidate_cell)) {
            if (funnel != nullptr) ++funnel->reject_map;
            continue;
          }
          if (!viewpointFootprintSafe(map, candidate_cell)) {
            if (funnel != nullptr) ++funnel->reject_unknown_or_cost;
            continue;
          }
          const std::size_t cell_index =
              indexOf(map, candidate_cell.x, candidate_cell.y);
          if (!used_cells.insert(cell_index).second) {
            if (funnel != nullptr) ++funnel->duplicate;
            continue;
          }

          double yaw = 0.0;
          if (!visibleFrontierTargets(map, candidate_cell, targets, &yaw)) {
            if (funnel != nullptr) ++funnel->reject_visibility;
            continue;
          }

          CandidateSample candidate;
          candidate.pose.position = cellToWorld(map, candidate_cell);
          tf2::Quaternion orientation;
          orientation.setRPY(0.0, 0.0, yaw);
          candidate.pose.orientation = tf2::toMsg(orientation);
          candidate.frontier_anchor = anchor_point;
          candidate.frontier_normal.x = normal_x;
          candidate.frontier_normal.y = normal_y;
          candidate.frontier_normal.z = 0.0;
          candidate.cell = candidate_cell;
          candidate.preliminary_gain = localUnknownArea(map, candidate_cell);
          candidate.standoff = standoff;
          candidate.lateral_offset = lateral;
          candidate.map_cost = map.data[cell_index];
          output.push_back(std::move(candidate));
          if (funnel != nullptr) ++funnel->geometric_valid;
        }
      }
    }
    return output;
  }

  std::vector<CandidatePointCluster> clusterCandidateSamples(
      const nav_msgs::OccupancyGrid& map,
      const std::vector<CandidateSample>& samples) const {
    std::vector<CandidatePointCluster> clusters;
    std::vector<std::uint8_t> visited(samples.size(), 0U);
    for (std::size_t seed = 0; seed < samples.size(); ++seed) {
      if (visited[seed]) continue;
      CandidatePointCluster cluster;
      std::queue<std::size_t> queue;
      queue.push(seed);
      visited[seed] = 1U;
      double yaw_x = 0.0;
      double yaw_y = 0.0;
      while (!queue.empty()) {
        const std::size_t index = queue.front();
        queue.pop();
        cluster.points.push_back(samples[index]);
        cluster.centroid.x += samples[index].pose.position.x;
        cluster.centroid.y += samples[index].pose.position.y;
        const double yaw = tf2::getYaw(samples[index].pose.orientation);
        yaw_x += std::cos(yaw);
        yaw_y += std::sin(yaw);
        for (std::size_t next = 0; next < samples.size(); ++next) {
          if (visited[next] ||
              pointDistance(samples[index].pose.position,
                            samples[next].pose.position) >
                  candidate_cluster_connect_distance_) {
            continue;
          }
          if (!locallyConnectedWithoutWall(map, samples[index].cell,
                                           samples[next].cell)) {
            continue;
          }
          visited[next] = 1U;
          queue.push(next);
        }
      }
      const double count = static_cast<double>(cluster.points.size());
      cluster.centroid.x /= count;
      cluster.centroid.y /= count;
      cluster.mean_yaw = std::atan2(yaw_y, yaw_x);
      clusters.push_back(std::move(cluster));
    }
    return clusters;
  }

  std::vector<std::uint64_t> associateFrontierIds(
      const nav_msgs::OccupancyGrid& map,
      const std::vector<FrontierCluster>& clusters) {
    const std::size_t floor = static_cast<std::size_t>(active_floor_);
    const std::vector<TrackedGeometry>& previous = tracked_frontiers_[floor];
    std::vector<std::uint8_t> used(previous.size(), 0U);
    std::vector<TrackedGeometry> current;
    std::vector<std::uint64_t> ids;
    current.reserve(clusters.size());
    ids.reserve(clusters.size());
    const ros::Time now = ros::Time::now();
    for (const FrontierCluster& cluster : clusters) {
      const geometry_msgs::Pose pose = frontierClusterPose(map, cluster);
      const double yaw = tf2::getYaw(pose.orientation);
      std::size_t match = previous.size();
      double best_distance = frontier_tracking_distance_;
      for (std::size_t i = 0; i < previous.size(); ++i) {
        if (used[i]) continue;
        const double distance = pointDistance(pose.position,
                                              previous[i].centroid);
        const double yaw_difference =
            std::abs(std::atan2(std::sin(yaw - previous[i].yaw),
                                std::cos(yaw - previous[i].yaw)));
        if (distance <= best_distance && yaw_difference <= 0.5 * M_PI) {
          match = i;
          best_distance = distance;
        }
      }
      TrackedGeometry tracked;
      tracked.id = match < previous.size() ? previous[match].id
                                           : ++next_frontier_id_;
      tracked.centroid = pose.position;
      tracked.yaw = yaw;
      tracked.stamp = now;
      if (match < previous.size()) used[match] = 1U;
      ids.push_back(tracked.id);
      current.push_back(tracked);
    }
    tracked_frontiers_[floor] = std::move(current);
    return ids;
  }

  void associateCandidateClusterIds(
      std::vector<CandidatePointCluster>* clusters) {
    if (clusters == nullptr) return;
    const std::size_t floor = static_cast<std::size_t>(active_floor_);
    const std::vector<TrackedGeometry>& previous =
        tracked_candidate_clusters_[floor];
    std::vector<std::uint8_t> used(previous.size(), 0U);
    std::vector<TrackedGeometry> current;
    current.reserve(clusters->size());
    const ros::Time now = ros::Time::now();
    for (CandidatePointCluster& cluster : *clusters) {
      std::size_t match = previous.size();
      double best_distance = candidate_cluster_tracking_distance_;
      for (std::size_t i = 0; i < previous.size(); ++i) {
        if (used[i]) continue;
        const bool same_parent = previous[i].parent_id == cluster.frontier_id;
        const double distance = pointDistance(cluster.centroid,
                                              previous[i].centroid);
        const double yaw_difference = std::abs(std::atan2(
            std::sin(cluster.mean_yaw - previous[i].yaw),
            std::cos(cluster.mean_yaw - previous[i].yaw)));
        const double allowed_distance =
            same_parent ? candidate_cluster_tracking_distance_
                        : 0.5 * candidate_cluster_tracking_distance_;
        if (distance <= std::min(best_distance, allowed_distance) &&
            yaw_difference <= M_PI / 3.0) {
          match = i;
          best_distance = distance;
        }
      }
      cluster.cluster_id =
          match < previous.size() ? previous[match].id
                                  : ++next_candidate_cluster_id_;
      if (match < previous.size()) used[match] = 1U;
      TrackedGeometry tracked;
      tracked.id = cluster.cluster_id;
      tracked.parent_id = cluster.frontier_id;
      tracked.centroid = cluster.centroid;
      tracked.yaw = cluster.mean_yaw;
      tracked.stamp = now;
      current.push_back(tracked);
    }
    tracked_candidate_clusters_[floor] = std::move(current);
  }

  CandidateGeneration generateViewpointCandidates(
      const nav_msgs::OccupancyGrid& map,
      const std::vector<FrontierCluster>& frontiers,
      const std::vector<std::uint8_t>& reachable_cells) {
    CandidateGeneration output;
    output.poses.header.frame_id = map.header.frame_id;
    output.poses.header.stamp = ros::Time::now();
    output.structured.header = output.poses.header;
    output.reachable_frontiers.assign(frontiers.size(), 0U);
    const std::vector<std::uint64_t> frontier_ids =
        associateFrontierIds(map, frontiers);

    std::vector<CandidatePointCluster> clusters;
    for (std::size_t i = 0; i < frontiers.size(); ++i) {
      const std::vector<CandidateSample> samples = generateClusterSamples(
          map, frontiers[i], &output.funnel);
      std::vector<CandidateSample> reachable_samples;
      reachable_samples.reserve(samples.size());
      for (const CandidateSample& sample : samples) {
        const std::size_t sample_index =
            indexOf(map, sample.cell.x, sample.cell.y);
        if (sample_index >= reachable_cells.size() ||
            !reachable_cells[sample_index]) {
          ++output.funnel.reject_unreachable;
          continue;
        }
        reachable_samples.push_back(sample);
        ++output.funnel.valid;
      }
      if (!reachable_samples.empty()) output.reachable_frontiers[i] = 1U;
      std::vector<CandidatePointCluster> generated =
          clusterCandidateSamples(map, reachable_samples);
      for (CandidatePointCluster& cluster : generated) {
        cluster.frontier_id = frontier_ids[i];
        clusters.push_back(std::move(cluster));
      }
    }
    associateCandidateClusterIds(&clusters);
    output.funnel.clusters = clusters.size();

    for (const CandidatePointCluster& cluster : clusters) {
      for (const CandidateSample& point : cluster.points) {
        output.poses.poses.push_back(point.pose);
        competition_exploration::ViewpointCandidate candidate;
        candidate.pose = point.pose;
        candidate.frontier_anchor = point.frontier_anchor;
        candidate.frontier_normal = point.frontier_normal;
        candidate.frontier_id = cluster.frontier_id;
        candidate.cluster_id = cluster.cluster_id;
        candidate.local_gain = point.preliminary_gain;
        candidate.map_cost = point.map_cost;
        // Raw candidates have not been annotated by the exploration-region
        // state machine yet. Zero is a valid topology sentinel, so use -1 to
        // make the unassigned state explicit.
        candidate.viewpoint_region_id = -1;
        candidate.target_region_id = -1;
        output.structured.candidates.push_back(std::move(candidate));
      }
    }
    return output;
  }

  std::vector<FrontierCluster> reachableFrontiers(
      const std::vector<FrontierCluster>& frontiers,
      const std::vector<std::uint8_t>& reachable) const {
    std::vector<FrontierCluster> output;
    output.reserve(frontiers.size());
    const std::size_t count = std::min(frontiers.size(), reachable.size());
    for (std::size_t index = 0; index < count; ++index) {
      if (reachable[index]) output.push_back(frontiers[index]);
    }
    return output;
  }

  void publishViewpointCandidates(const CandidateGeneration& candidates) {
    viewpoint_candidate_publisher_.publish(candidates.poses);
    structured_candidate_publisher_.publish(candidates.structured);
  }

  void publishEmptyFrontiers(const std::string& frame_id) {
    geometry_msgs::PoseArray empty;
    empty.header.frame_id = frame_id;
    // Epoch/floor callbacks may clear Frontiers without carrying a map header.
    // Keep the empty message in the current map frame so downstream NBV
    // consumers do not mistake a normal reset for a frame mismatch.
    if (empty.header.frame_id.empty() && active_floor_ >= 0 &&
        active_floor_ < static_cast<int>(maps_.size())) {
      const auto& map = maps_[static_cast<std::size_t>(active_floor_)];
      if (map != nullptr) empty.header.frame_id = map->header.frame_id;
    }
    if (empty.header.frame_id.empty()) empty.header.frame_id = "map";
    empty.header.stamp = ros::Time::now();
    raw_cluster_publisher_.publish(empty);
    cluster_publisher_.publish(empty);
    viewpoint_candidate_publisher_.publish(empty);
    competition_exploration::ViewpointCandidateArray structured_empty;
    structured_empty.header = empty.header;
    structured_candidate_publisher_.publish(structured_empty);

    visualization_msgs::MarkerArray markers;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear);
    marker_publisher_.publish(markers);
  }

  bool clearOfObstacles(const nav_msgs::OccupancyGrid& map,
                        const Cell& cell) const {
    const int radius = static_cast<int>(std::ceil(
        goal_clearance_ / map.info.resolution));
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            goal_clearance_) {
          continue;
        }
        const int x = cell.x + ox;
        const int y = cell.y + oy;
        if (!inside(map, x, y)) return false;
        const int value = map.data[indexOf(map, x, y)];
        if (value >= occupied_threshold_) return false;
      }
    }
    return true;
  }

  bool prepareCluster(const nav_msgs::OccupancyGrid& map,
                      const geometry_msgs::PoseStamped& robot,
                      FrontierCluster* cluster) const {
    if (cluster == nullptr || cluster->cells.empty()) return false;
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const Cell& cell : cluster->cells) {
      mean_x += cell.x;
      mean_y += cell.y;
    }
    mean_x /= cluster->cells.size();
    mean_y /= cluster->cells.size();

    bool found = false;
    bool room_cell_available = false;
    if (room_focused_exploration_) {
      for (const Cell& cell : cluster->cells) {
        if (cellInRoomArea(map, cell.x, cell.y) &&
            clearOfObstacles(map, cell)) {
          room_cell_available = true;
          break;
        }
      }
    }
    double best_centroid_distance = std::numeric_limits<double>::infinity();
    for (const Cell& cell : cluster->cells) {
      if (!clearOfObstacles(map, cell)) continue;
      if (room_cell_available && !cellInRoomArea(map, cell.x, cell.y))
        continue;
      const double distance = std::hypot(cell.x - mean_x, cell.y - mean_y);
      if (distance < best_centroid_distance) {
        best_centroid_distance = distance;
        cluster->goal_cell = cell;
        found = true;
      }
    }
    if (!found) return false;
    cluster->room_goal =
        room_focused_exploration_ &&
        cellInRoomArea(map, cluster->goal_cell.x, cluster->goal_cell.y);

    const geometry_msgs::Point goal_point = cellToWorld(map, cluster->goal_cell);
    cluster->straight_distance = std::hypot(
        goal_point.x - robot.pose.position.x,
        goal_point.y - robot.pose.position.y);
    if (cluster->straight_distance < minimum_goal_distance_) return false;

    int unknown_count = 0;
    const int gain_radius = static_cast<int>(std::ceil(
        information_gain_radius_ / map.info.resolution));
    for (int oy = -gain_radius; oy <= gain_radius; ++oy) {
      for (int ox = -gain_radius; ox <= gain_radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            information_gain_radius_) {
          continue;
        }
        if (isInteriorUnknown(map, cluster->goal_cell.x + ox,
                              cluster->goal_cell.y + oy)) {
          ++unknown_count;
        }
      }
    }
    cluster->gain_area = unknown_count * map.info.resolution *
                         map.info.resolution;

    double unknown_dx = 0.0;
    double unknown_dy = 0.0;
    constexpr int dx[4] = {1, -1, 0, 0};
    constexpr int dy[4] = {0, 0, 1, -1};
    for (const Cell& cell : cluster->cells) {
      for (int i = 0; i < 4; ++i) {
        if (isInteriorUnknown(map, cell.x + dx[i], cell.y + dy[i])) {
          unknown_dx += dx[i];
          unknown_dy += dy[i];
        }
      }
    }
    const double local_yaw =
        std::hypot(unknown_dx, unknown_dy) > 1e-6
            ? std::atan2(unknown_dy, unknown_dx)
            : 0.0;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, originYaw(map) + local_yaw);
    cluster->goal.header.frame_id = map.header.frame_id;
    cluster->goal.header.stamp = ros::Time::now();
    cluster->goal.pose.position = goal_point;
    cluster->goal.pose.orientation = tf2::toMsg(orientation);
    return true;
  }

  bool currentPose(const std::string& frame,
                   geometry_msgs::PoseStamped* pose) const {
    if (pose == nullptr || frame.empty()) return false;
    try {
      const geometry_msgs::TransformStamped transform =
          transform_buffer_.lookupTransform(frame, base_frame_, ros::Time(0),
                                            ros::Duration(0.1));
      pose->header = transform.header;
      pose->header.frame_id = frame;
      pose->pose.position.x = transform.transform.translation.x;
      pose->pose.position.y = transform.transform.translation.y;
      pose->pose.position.z = transform.transform.translation.z;
      pose->pose.orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0, "Frontier 无法查询 %s -> %s：%s",
                        frame.c_str(), base_frame_.c_str(), exception.what());
      return false;
    }
  }

  bool makePlan(const geometry_msgs::PoseStamped& start,
                FrontierCluster* cluster) {
    if (cluster == nullptr) return false;
    nav_msgs::GetPlan request;
    request.request.start = start;
    request.request.goal = cluster->goal;
    if (!plan_client_.call(request.request, request.response) ||
        request.response.plan.poses.empty())
      return false;
    double length = 0.0;
    for (std::size_t i = 1; i < request.response.plan.poses.size(); ++i) {
      const auto& previous = request.response.plan.poses[i - 1].pose.position;
      const auto& current = request.response.plan.poses[i].pose.position;
      length += std::hypot(current.x - previous.x, current.y - previous.y);
    }
    cluster->path_length = length;
    const double robot_yaw = tf2::getYaw(start.pose.orientation);
    const double target_yaw = std::atan2(
        cluster->goal.pose.position.y - start.pose.position.y,
        cluster->goal.pose.position.x - start.pose.position.x);
    cluster->heading_error =
        std::abs(std::atan2(std::sin(target_yaw - robot_yaw),
                           std::cos(target_yaw - robot_yaw)));
    const double reverse_penalty =
        cluster->heading_error >= reverse_heading_threshold_
            ? reverse_heading_penalty_
            : 0.0;
    cluster->selection_score =
        information_gain_weight_ * cluster->gain_area -
        path_distance_weight_ * length -
        heading_cost_weight_ * cluster->heading_error - reverse_penalty;
    cluster->score =
        cluster->selection_score +
        (cluster->room_goal ? room_goal_priority_bonus_ : 0.0);
    return true;
  }

  bool matchesActiveGoal(const FrontierCluster& cluster) const {
    if (!active_goal_) return false;
    return std::hypot(cluster.goal.pose.position.x -
                          active_goal_pose_.pose.position.x,
                      cluster.goal.pose.position.y -
                          active_goal_pose_.pose.position.y) <=
           frontier_match_distance_;
  }

  bool shouldSwitchGoal(const FrontierCluster& current,
                        const FrontierCluster& candidate) const {
    if (candidate.room_goal && !current.room_goal) return true;
    if (!candidate.room_goal && current.room_goal) return false;

    const double required_improvement = std::max(
        goal_switch_minimum_improvement_,
        goal_switch_relative_improvement_ *
            std::max(1.0, std::abs(current.selection_score)));
    return candidate.selection_score >
           current.selection_score + required_improvement;
  }

  bool blacklisted(const geometry_msgs::Point& point, const ros::Time& now) {
    auto& entries = blacklist_[static_cast<std::size_t>(active_floor_)];
    entries.erase(std::remove_if(entries.begin(), entries.end(),
                                 [&now](const BlacklistEntry& entry) {
                                   return !entry.expires.isZero() &&
                                          entry.expires <= now;
                                 }),
                  entries.end());
    for (const BlacklistEntry& entry : entries) {
      if (std::hypot(point.x - entry.point.x, point.y - entry.point.y) <=
          blacklist_radius_) {
        return true;
      }
    }
    return false;
  }

  void addBlacklist(const geometry_msgs::Point& point, const ros::Time& now) {
    BlacklistEntry entry;
    entry.point = point;
    entry.expires = now + ros::Duration(blacklist_duration_);
    blacklist_[static_cast<std::size_t>(active_floor_)].push_back(entry);
  }

  bool frontierNearGoal(const nav_msgs::OccupancyGrid& map,
                        const geometry_msgs::Point& point) const {
    Cell center;
    if (!worldToCell(map, point, &center)) return false;
    const int radius = static_cast<int>(std::ceil(
        frontier_valid_radius_ / map.info.resolution));
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            frontier_valid_radius_) {
          continue;
        }
        if (isFrontierCell(map, center.x + ox, center.y + oy)) return true;
      }
    }
    return false;
  }

  bool filteredFrontierNearGoal(
      const nav_msgs::OccupancyGrid& map,
      const std::vector<FrontierCluster>& clusters,
      const geometry_msgs::Point& point) const {
    for (const FrontierCluster& cluster : clusters) {
      const geometry_msgs::Pose pose = frontierClusterPose(map, cluster);
      if (std::hypot(pose.position.x - point.x,
                     pose.position.y - point.y) <= frontier_match_distance_)
        return true;
    }
    return false;
  }

  void publishMarkers(const nav_msgs::OccupancyGrid& map,
                      const std::vector<FrontierCluster>& clusters,
                      const geometry_msgs::PoseStamped* selected) {
    visualization_msgs::MarkerArray array;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    array.markers.push_back(clear);

    visualization_msgs::Marker points;
    points.header.frame_id = map.header.frame_id;
    points.header.stamp = ros::Time::now();
    points.ns = "frontier_cells";
    points.id = 0;
    points.type = visualization_msgs::Marker::POINTS;
    points.action = visualization_msgs::Marker::ADD;
    points.scale.x = std::max(0.04, map.info.resolution * 1.5);
    points.scale.y = points.scale.x;
    points.color.r = 0.1f;
    points.color.g = 1.0f;
    points.color.b = 0.2f;
    points.color.a = 0.9f;
    for (const FrontierCluster& cluster : clusters) {
      for (const Cell& cell : cluster.cells) {
        geometry_msgs::Point point = cellToWorld(map, cell);
        point.z += 0.08;
        points.points.push_back(point);
      }
    }
    array.markers.push_back(points);

    if (selected != nullptr) {
      visualization_msgs::Marker arrow;
      arrow.header = selected->header;
      arrow.ns = "selected_frontier";
      arrow.id = 1;
      arrow.type = visualization_msgs::Marker::ARROW;
      arrow.action = visualization_msgs::Marker::ADD;
      arrow.pose = selected->pose;
      arrow.pose.position.z += 0.12;
      arrow.scale.x = 0.55;
      arrow.scale.y = 0.12;
      arrow.scale.z = 0.12;
      arrow.color.r = 1.0f;
      arrow.color.g = 0.75f;
      arrow.color.b = 0.0f;
      arrow.color.a = 1.0f;
      array.markers.push_back(arrow);
    }
    marker_publisher_.publish(array);
  }

  void publishHoldGoal() {
    if (!publish_goals_) return;
    planner_reset_publisher_.publish(std_msgs::Empty());
    const auto& map = maps_[static_cast<std::size_t>(active_floor_)];
    if (map == nullptr) return;
    geometry_msgs::PoseStamped pose;
    if (!currentPose(map->header.frame_id, &pose)) return;
    pose.header.stamp = ros::Time::now();
    goal_publisher_.publish(pose);
  }

  void timerCallback(const ros::TimerEvent&) {
    if (!enabled_) {
      publishEmptyFrontiers("");
      return;
    }
    const auto& map_pointer = maps_[static_cast<std::size_t>(active_floor_)];
    if (map_pointer == nullptr || map_pointer->data.empty() ||
        map_pointer->header.frame_id.empty()) {
      publishEmptyFrontiers(map_pointer == nullptr
                                ? std::string()
                                : map_pointer->header.frame_id);
      publishStatus("等待当前楼层全局代价地图");
      return;
    }
    const nav_msgs::OccupancyGrid& map = *map_pointer;
    const ros::Time input_now = ros::Time::now();
    if (!map.header.stamp.isZero() &&
        (input_now - map.header.stamp).toSec() > map_maximum_age_) {
      publishEmptyFrontiers(map.header.frame_id);
      publishStatus("当前楼层全局代价地图已过期，已清空旧 Frontier");
      return;
    }
    geometry_msgs::PoseStamped robot;
    if (!currentPose(map.header.frame_id, &robot)) {
      publishEmptyFrontiers(map.header.frame_id);
      publishStatus("等待 map 到机器人 TF");
      return;
    }
    std::vector<FrontierCluster> clusters = extractFrontiers(map);
    if (room_sequence_enabled_ && active_room_id_ >= 0 &&
        roomIsComplete(map, clusters, active_room_id_)) {
      ROS_INFO("第 %d 个房间已完成，允许选择下一个房间。",
               active_room_id_ + 1);
      active_room_id_ = -1;
      active_goal_ = false;
    }
    clusters = filterClustersToRoom(map, clusters, active_room_id_);
    const std::size_t raw_frontier_count = clusters.size();
    publishFrontierClusters(map, clusters, raw_cluster_publisher_);
    bool reachability_seed_found = false;
    const std::vector<std::uint8_t> reachable_cells = traversableReachableMask(
        map, robot.pose.position, &reachability_seed_found);
    const CandidateGeneration viewpoint_candidates =
        generateViewpointCandidates(map, clusters, reachable_cells);
    clusters = reachableFrontiers(clusters,
                                  viewpoint_candidates.reachable_frontiers);
    publishFrontierClusters(map, clusters, cluster_publisher_);
    publishViewpointCandidates(viewpoint_candidates);
    if (!publish_goals_) {
      publishMarkers(map, clusters, nullptr);
      publishStatus("Frontier簇 Raw/Reachable=" +
                    std::to_string(raw_frontier_count) + "/" +
                    std::to_string(clusters.size()) +
                    "，安全观测点=" +
                    std::to_string(viewpoint_candidates.poses.poses.size()) +
                    "，候选点簇=" +
                    std::to_string(viewpoint_candidates.funnel.clusters) +
                    "，落脚/通路Cost<=" +
                    std::to_string(viewpoint_maximum_cost_) + "/" +
                    std::to_string(reachability_maximum_cost_) +
                    "；漏斗 A/Raw/ROI/Map/Cost/Vis/Unreach/Dup/Geo/Valid=" +
                    std::to_string(viewpoint_candidates.funnel.anchors) + "/" +
                    std::to_string(viewpoint_candidates.funnel.raw) + "/" +
                    std::to_string(viewpoint_candidates.funnel.reject_roi) +
                    "/" +
                    std::to_string(viewpoint_candidates.funnel.reject_map) +
                    "/" +
                    std::to_string(
                        viewpoint_candidates.funnel.reject_unknown_or_cost) +
                    "/" +
                    std::to_string(
                        viewpoint_candidates.funnel.reject_visibility) +
                    "/" +
                    std::to_string(
                        viewpoint_candidates.funnel.reject_unreachable) +
                    "/" +
                    std::to_string(viewpoint_candidates.funnel.duplicate) +
                    "/" +
                    std::to_string(
                        viewpoint_candidates.funnel.geometric_valid) +
                    "/" +
                    std::to_string(viewpoint_candidates.funnel.valid) +
                    (reachability_seed_found
                         ? ""
                         : "（机器人附近没有严格零代价连通域种子）") +
                    "（目标由NBV评价器统一发布）");
      return;
    }

    if (!plan_client_.exists()) {
      publishStatus("等待 Cost-aware A* 服务 " + plan_service_);
      return;
    }

    const ros::Time now = ros::Time::now();

    if (active_goal_) {
      const double distance = std::hypot(
          robot.pose.position.x - active_goal_pose_.pose.position.x,
          robot.pose.position.y - active_goal_pose_.pose.position.y);
      if (distance + progress_distance_ < best_goal_distance_) {
        best_goal_distance_ = distance;
        last_progress_time_ = now;
      }
      const double goal_age = (now - goal_publish_time_).toSec();
      const double no_progress_age = (now - last_progress_time_).toSec();
      if (distance <= goal_tolerance_) {
        addBlacklist(active_goal_pose_.pose.position, now);
        active_goal_ = false;
        publishStatus("已到达 Frontier，重新评估地图");
      } else if (goal_age >= goal_timeout_ ||
                 no_progress_age >= progress_timeout_) {
        addBlacklist(active_goal_pose_.pose.position, now);
        active_goal_ = false;
        publishStatus("Frontier 长时间无进展，加入临时黑名单");
      } else if (goal_age < minimum_goal_hold_time_) {
        publishMarkers(map, clusters, &active_goal_pose_);
        publishStatus("正在前往第 " + std::to_string(active_floor_ + 1) +
                      " 层 Frontier，剩余 " +
                      std::to_string(static_cast<int>(std::lround(distance * 100.0))) +
                      " cm");
        return;
      }
    }

    std::vector<FrontierCluster> candidates;
    candidates.reserve(clusters.size());
    for (FrontierCluster& cluster : clusters) {
      if (!prepareCluster(map, robot, &cluster)) continue;
      if (blacklisted(cluster.goal.pose.position, now)) continue;
      candidates.push_back(std::move(cluster));
    }
    std::sort(candidates.begin(), candidates.end(),
              [this, &robot](const FrontierCluster& left,
                     const FrontierCluster& right) {
                const auto preliminary_score = [this, &robot](
                                                   const FrontierCluster& value) {
                  const double robot_yaw = tf2::getYaw(robot.pose.orientation);
                  const double target_yaw = std::atan2(
                      value.goal.pose.position.y - robot.pose.position.y,
                      value.goal.pose.position.x - robot.pose.position.x);
                  const double heading_error = std::abs(std::atan2(
                      std::sin(target_yaw - robot_yaw),
                      std::cos(target_yaw - robot_yaw)));
                  return information_gain_weight_ * value.gain_area -
                         path_distance_weight_ * value.straight_distance -
                         heading_cost_weight_ * heading_error -
                         (heading_error >= reverse_heading_threshold_
                              ? reverse_heading_penalty_
                              : 0.0) +
                         (value.room_goal ? room_goal_priority_bonus_ : 0.0);
                };
                const double left_score = preliminary_score(left);
                const double right_score = preliminary_score(right);
                return left_score > right_score;
              });

    FrontierCluster* best = nullptr;
    FrontierCluster* current = nullptr;
    const std::size_t limit = std::min(
        candidates.size(), static_cast<std::size_t>(maximum_plan_candidates_));
    for (std::size_t index = 0; index < limit; ++index) {
      if (!makePlan(robot, &candidates[index])) continue;
      if (matchesActiveGoal(candidates[index]) &&
          (current == nullptr ||
           std::hypot(candidates[index].goal.pose.position.x -
                          active_goal_pose_.pose.position.x,
                      candidates[index].goal.pose.position.y -
                          active_goal_pose_.pose.position.y) <
               std::hypot(current->goal.pose.position.x -
                              active_goal_pose_.pose.position.x,
                          current->goal.pose.position.y -
                              active_goal_pose_.pose.position.y))) {
        current = &candidates[index];
      }
      if (best == nullptr || candidates[index].score > best->score)
        best = &candidates[index];
    }

    // The active Frontier may have moved outside the score preselection list.
    // Plan that matching cluster as well so a small centroid shift never makes
    // the explorer forget its current target.
    for (std::size_t index = limit; index < candidates.size(); ++index) {
      if (!matchesActiveGoal(candidates[index])) continue;
      if (!makePlan(robot, &candidates[index])) break;
      current = &candidates[index];
      if (best == nullptr || candidates[index].score > best->score)
        best = &candidates[index];
      break;
    }

    if (active_goal_) {
      if (current != nullptr &&
          (best == nullptr || best == current ||
           !shouldSwitchGoal(*current, *best))) {
        publishMarkers(map, clusters, &active_goal_pose_);
        publishStatus("保持当前 Frontier：新候选优势不足，避免目标乒乓切换");
        return;
      }
      if (current == nullptr && filteredFrontierNearGoal(
                                  map, clusters,
                                  active_goal_pose_.pose.position)) {
        publishMarkers(map, clusters, &active_goal_pose_);
        publishStatus("保持当前 Frontier：目标边界仍有效");
        return;
      }
      if (current != nullptr && best != nullptr && best != current) {
        ROS_INFO("Frontier 切换：current=%.2f new=%.2f heading=%.1f deg",
                 current->selection_score, best->selection_score,
                 best->heading_error * 180.0 / M_PI);
      } else {
        publishStatus("当前 Frontier 已被观测，选择下一个目标");
      }
      active_goal_ = false;
    }

    if (best == nullptr) {
      publishMarkers(map, clusters, nullptr);
      if (clusters.empty()) {
        ++no_frontier_cycles_;
        publishStatus("未发现 Frontier（确认 " +
                      std::to_string(no_frontier_cycles_) + "/" +
                      std::to_string(no_frontier_confirm_cycles_) + "）");
        if (no_frontier_cycles_ >= no_frontier_confirm_cycles_ &&
            !completion_hold_sent_) {
          publishHoldGoal();
          completion_hold_sent_ = true;
          publishStatus("当前楼层探索完成，机器人停止");
        }
      } else {
        no_frontier_cycles_ = 0;
        publishStatus("检测到 Frontier，但当前全局代价地图没有可达路径");
      }
      return;
    }

    no_frontier_cycles_ = 0;
    completion_hold_sent_ = false;
    active_goal_pose_ = best->goal;
    active_goal_pose_.header.stamp = now;
    if (room_sequence_enabled_ && publish_goals_) {
      const int selected_room = roomIdForPoint(best->goal.pose.position);
      if (selected_room >= 0) {
        active_room_id_ = selected_room;
        ROS_INFO("锁定第 %d 个房间，完成后才切换到其他房间。",
                 active_room_id_ + 1);
      }
    }
    active_goal_ = true;
    goal_publish_time_ = now;
    last_progress_time_ = now;
    best_goal_distance_ = best->path_length;
    goal_publisher_.publish(active_goal_pose_);
    publishMarkers(map, clusters, &active_goal_pose_);
    publishStatus(std::string(best->room_goal ? "发布房间探索目标：路径 "
                                             : "沿中央走廊寻找房间：路径 ") +
                  std::to_string(best->path_length) + " m，信息增益 " +
                  std::to_string(best->gain_area) + " m^2");
    ROS_INFO("Frontier 目标：floor=%d type=%s x=%.2f y=%.2f path=%.2f gain=%.2f heading=%.1fdeg score=%.2f",
             active_floor_ + 1,
             best->room_goal ? "room" : "corridor",
             active_goal_pose_.pose.position.x,
             active_goal_pose_.pose.position.y, best->path_length,
             best->gain_area, best->heading_error * 180.0 / M_PI,
             best->score);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  std::vector<ros::Subscriber> map_subscribers_;
  std::vector<ros::Subscriber> gateway_subscribers_;
  ros::Subscriber floor_subscriber_;
  ros::Publisher goal_publisher_;
  ros::Subscriber goal_subscriber_;
  ros::Publisher marker_publisher_;
  ros::Publisher raw_cluster_publisher_;
  ros::Publisher cluster_publisher_;
  ros::Publisher viewpoint_candidate_publisher_;
  ros::Publisher structured_candidate_publisher_;
  ros::Publisher planner_reset_publisher_;
  ros::Publisher status_publisher_;
  ros::ServiceClient plan_client_;
  ros::ServiceServer enable_service_;
  ros::Timer timer_;

  std::array<nav_msgs::OccupancyGrid::ConstPtr, 3> maps_;
  std::array<geometry_msgs::PoseArray::ConstPtr, 3> topology_gateways_;
  std::array<std::vector<BlacklistEntry>, 3> blacklist_;
  std::array<std::vector<TrackedGeometry>, 3> tracked_frontiers_;
  std::array<std::vector<TrackedGeometry>, 3> tracked_candidate_clusters_;
  std::uint64_t next_frontier_id_ = 0;
  std::uint64_t next_candidate_cluster_id_ = 0;
  geometry_msgs::PoseStamped active_goal_pose_;
  ros::Time goal_publish_time_;
  ros::Time last_progress_time_;
  double best_goal_distance_ = std::numeric_limits<double>::infinity();
  int active_floor_ = 0;
  int active_room_id_ = -1;
  int no_frontier_cycles_ = 0;
  bool enabled_ = true;
  bool publish_goals_ = false;
  bool active_goal_ = false;
  bool completion_hold_sent_ = false;

  double update_rate_ = 1.0;
  double map_maximum_age_ = 3.0;
  int free_threshold_ = 78;
  int occupied_threshold_ = 99;
  int minimum_frontier_cells_ = 20;
  int unknown_backed_frontier_cells_ = 10;
  int topology_frontier_cells_ = 5;
  double large_unknown_region_area_ = 1.0;
  double topology_gateway_radius_ = 0.80;
  bool geometric_narrow_passage_fallback_ = true;
  double geometric_narrow_passage_maximum_width_ = 1.60;
  double geometric_narrow_passage_search_distance_ = 2.0;
  bool frontier_value_filter_enabled_ = true;
  double minimum_goal_distance_ = 0.60;
  double goal_tolerance_ = 0.40;
  double goal_clearance_ = 0.30;
  double information_gain_radius_ = 1.20;
  double information_gain_weight_ = 1.0;
  double path_distance_weight_ = 0.35;
  double heading_cost_weight_ = 0.80;
  double reverse_heading_threshold_ = 2.35619449;
  double reverse_heading_penalty_ = 2.0;
  int maximum_plan_candidates_ = 12;
  double minimum_goal_hold_time_ = 4.0;
  double frontier_match_distance_ = 0.80;
  double goal_switch_relative_improvement_ = 0.30;
  double goal_switch_minimum_improvement_ = 0.50;
  double goal_timeout_ = 90.0;
  double progress_timeout_ = 20.0;
  double progress_distance_ = 0.15;
  double frontier_valid_radius_ = 0.45;
  double blacklist_radius_ = 0.60;
  double blacklist_duration_ = 60.0;
  int no_frontier_confirm_cycles_ = 5;
  double minimum_unknown_area_ = 0.08;
  bool room_sequence_enabled_ = false;
  int rooms_per_floor_ = 4;
  double room_completion_unknown_ratio_ = 0.10;
  int room_completion_max_frontier_clusters_ = 2;
  bool restrict_to_floor_interior_ = true;
  double interior_minimum_x_ = -10.0;
  double interior_maximum_x_ = 10.0;
  double interior_minimum_y_ = 0.0;
  double interior_maximum_y_ = 36.0;
  bool room_focused_exploration_ = false;
  double room_minimum_absolute_x_ = 1.10;
  double room_maximum_absolute_x_ = 9.50;
  double room_minimum_y_ = 7.85;
  double room_maximum_y_ = 35.91;
  double room_boundary_margin_ = 0.30;
  double corridor_route_minimum_x_ = -1.50;
  double corridor_route_maximum_x_ = 1.50;
  double corridor_route_minimum_y_ = 0.0;
  double corridor_route_maximum_y_ = 35.60;
  double room_goal_priority_bonus_ = 0.0;
  double viewpoint_anchor_spacing_ = 0.80;
  int viewpoint_maximum_anchors_ = 3;
  double viewpoint_normal_search_radius_ = 0.60;
  // The subscribed OccupancyGrid is already inflated for the A1 footprint.
  // A second clearance disk would double-inflate narrow but traversable areas.
  double viewpoint_clearance_ = 0.0;
  int viewpoint_maximum_cost_ = 0;
  int reachability_maximum_cost_ = 78;
  double reachability_seed_search_radius_ = 0.30;
  double viewpoint_min_distance_ = 0.45;
  double viewpoint_max_distance_ = 1.20;
  double viewpoint_distance_step_ = 0.15;
  double viewpoint_lateral_min_ = -0.45;
  double viewpoint_lateral_max_ = 0.45;
  double viewpoint_lateral_step_ = 0.15;
  int viewpoint_sample_decimation_ = 2;
  double candidate_cluster_connect_distance_ = 0.23;
  double candidate_cluster_tracking_distance_ = 0.60;
  double frontier_tracking_distance_ = 1.00;

  std::string base_frame_;
  std::string goal_topic_;
  std::string navigation_goal_topic_;
  std::string plan_service_;
  std::string active_floor_topic_;
  std::string status_topic_;
  std::string marker_topic_;
  std::string raw_frontier_cluster_topic_;
  std::string frontier_cluster_topic_;
  std::string viewpoint_candidate_topic_;
  std::string structured_candidate_topic_;
  std::string planner_reset_topic_;
  std::string floor_0_map_topic_;
  std::string floor_1_map_topic_;
  std::string floor_2_map_topic_;
  std::string floor_0_gateway_topic_;
  std::string floor_1_gateway_topic_;
  std::string floor_2_gateway_topic_;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "competition_frontier_explorer");
  competition_exploration::FrontierExplorer explorer;
  ros::spin();
  return 0;
}
