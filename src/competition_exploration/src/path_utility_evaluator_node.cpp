#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Vector3.h>
#include <competition_exploration/GoalProposal.h>
#include <competition_exploration/ExplorationRegionState.h>
#include <competition_exploration/RegionExplorationStats.h>
#include <competition_exploration/ViewpointCandidateArray.h>
#include <nav_msgs/GetPlan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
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
#include <deque>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace competition_exploration {
namespace {

struct Cell {
  int x = 0;
  int y = 0;
};

struct Evaluation {
  geometry_msgs::PoseStamped goal;
  geometry_msgs::Point frontier_anchor;
  geometry_msgs::Vector3 frontier_normal;
  nav_msgs::Path path;
  double goal_gain = 0.0;
  double raw_path_gain = 0.0;
  double path_gain = 0.0;
  double path_length = 0.0;
  double turning_cost = 0.0;
  double clearance_cost = 0.0;
  double repeat_cost = 0.0;
  double recent_reverse_overlap = 0.0;
  double initial_heading_change = 0.0;
  double base_utility = -std::numeric_limits<double>::infinity();
  double heading_continuity_bonus = 0.0;
  double reverse_direction_cost = 0.0;
  double utility = -std::numeric_limits<double>::infinity();
  std::uint64_t frontier_id = 0;
  std::uint64_t cluster_id = 0;
  int viewpoint_region_id = -1;
  int target_region_id = -1;
};

struct CachedEvaluation {
  Evaluation value;
  ros::Time stamp;
};

enum class HandoverClass { kSmooth, kNormal, kDisruptive };

enum class ExplorationMode {
  kLocalExplore,
  kGlobalRelocate,
  kRoomInternalRelocate
};

struct RecentTrace {
  std::deque<geometry_msgs::Point> points;
  double length = 0.0;
};

struct ExplorationHistory {
  unsigned int width = 0;
  unsigned int height = 0;
  double resolution = 0.0;
  geometry_msgs::Pose origin;
  std::string frame_id;
  std::vector<int8_t> data;
};

struct CompletedGoal {
  geometry_msgs::Point position;
  ros::Time stamp;
};

struct AbandonedGoal {
  geometry_msgs::Point position;
  std::uint64_t cluster_id = 0;
  ros::Time stamp;
};

double wrapAngle(const double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

double pointDistance(const geometry_msgs::Point& first,
                     const geometry_msgs::Point& second) {
  return std::hypot(first.x - second.x, first.y - second.y);
}

double pointSegmentDistance(const geometry_msgs::Point& point,
                            const geometry_msgs::Point& first,
                            const geometry_msgs::Point& second) {
  const double dx = second.x - first.x;
  const double dy = second.y - first.y;
  const double squared_length = dx * dx + dy * dy;
  if (squared_length < 1e-9) return pointDistance(point, first);
  const double projection = std::max(
      0.0, std::min(1.0, ((point.x - first.x) * dx +
                          (point.y - first.y) * dy) /
                             squared_length));
  geometry_msgs::Point closest;
  closest.x = first.x + projection * dx;
  closest.y = first.y + projection * dy;
  return pointDistance(point, closest);
}

std::string fixedNumber(const double value, const int precision = 2) {
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(precision) << value;
  return stream.str();
}

std::string candidateKey(const std::uint64_t cluster_id,
                         const geometry_msgs::Point& point) {
  const long long x = std::llround(point.x / 0.03);
  const long long y = std::llround(point.y / 0.03);
  return std::to_string(cluster_id) + ":" + std::to_string(x) + ":" +
         std::to_string(y);
}

}  // namespace

class PathUtilityEvaluator {
 public:
  PathUtilityEvaluator()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_) {
    loadParameters();

    const std::array<std::string, 3> map_topics{
        floor_0_map_topic_, floor_1_map_topic_, floor_2_map_topic_};
    const std::array<std::string, 3> costmap_topics{
        floor_0_costmap_topic_, floor_1_costmap_topic_,
        floor_2_costmap_topic_};
    for (std::size_t floor = 0; floor < map_topics.size(); ++floor) {
      map_subscribers_.push_back(node_handle_.subscribe<nav_msgs::OccupancyGrid>(
          map_topics[floor], 1,
          [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
            if (message != nullptr) maps_[floor] = message;
          }));
      costmap_subscribers_.push_back(
          node_handle_.subscribe<nav_msgs::OccupancyGrid>(
              costmap_topics[floor], 1,
              [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
                if (message != nullptr) costmaps_[floor] = message;
              }));
    }

    candidate_subscriber_ = node_handle_.subscribe(
        structured_candidate_topic_, 1,
        &PathUtilityEvaluator::candidateCallback, this);
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2, &PathUtilityEvaluator::floorCallback, this);
    region_state_subscriber_ = node_handle_.subscribe(
        region_state_topic_, 2,
        &PathUtilityEvaluator::regionStateCallback, this);
    // This publisher emits an internal, short-lived proposal. The goal
    // dispatcher is the only node that publishes /move_base_simple/goal.
    goal_publisher_ = node_handle_.advertise<competition_exploration::GoalProposal>(
        goal_topic_, 1, false);
    next_goal_publisher_ =
        node_handle_.advertise<competition_exploration::GoalProposal>(
            next_goal_topic_, 1, false);
    active_goal_complete_publisher_ = node_handle_.advertise<std_msgs::Empty>(
        active_goal_complete_topic_, 1, false);
    goal_cancel_publisher_ = node_handle_.advertise<std_msgs::Empty>(
        goal_cancel_topic_, 1, false);
    path_publisher_ = node_handle_.advertise<nav_msgs::Path>(
        best_path_topic_, 1, true);
    marker_publisher_ = node_handle_.advertise<visualization_msgs::MarkerArray>(
        marker_topic_, 1, true);
    status_publisher_ = node_handle_.advertise<std_msgs::String>(
        status_topic_, 1, true);
    exploration_mode_publisher_ = node_handle_.advertise<std_msgs::String>(
        exploration_mode_topic_, 1, true);
    history_publisher_ = node_handle_.advertise<nav_msgs::OccupancyGrid>(
        history_map_topic_, 1, true);
    region_stats_publisher_ =
        node_handle_.advertise<competition_exploration::RegionExplorationStats>(
            region_stats_topic_, 1, false);
    plan_client_ = node_handle_.serviceClient<nav_msgs::GetPlan>(plan_service_);

    timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / update_rate_),
        &PathUtilityEvaluator::timerCallback, this);

    ROS_INFO("路径收益评价节点已启动：candidate=%s publish_goals=%s。",
             structured_candidate_topic_.c_str(),
             publish_goals_ ? "true" : "false");
  }

 private:
  void loadParameters() {
    private_node_handle_.param("enabled", enabled_, true);
    private_node_handle_.param("publish_goals", publish_goals_, false);
    private_node_handle_.param("update_rate", update_rate_, 1.0);
    private_node_handle_.param("map_maximum_age", map_maximum_age_, 3.0);
    private_node_handle_.param("planner_evaluations_per_cycle",
                               planner_evaluations_per_cycle_, 12);
    private_node_handle_.param("evaluation_cache_maximum_age",
                               evaluation_cache_maximum_age_, 120.0);
    private_node_handle_.param("challenger_evaluation_maximum_age",
                               challenger_evaluation_maximum_age_, 1.0);
    private_node_handle_.param("challenger_refreshes_per_cycle",
                               challenger_refreshes_per_cycle_, 5);
    private_node_handle_.param("path_sample_spacing", path_sample_spacing_,
                               0.40);
    private_node_handle_.param("sensor_range", sensor_range_, 6.0);
    private_node_handle_.param("sensor_fov", sensor_fov_, 2.0 * M_PI);
    private_node_handle_.param("sensor_angular_step", sensor_angular_step_,
                               0.08726646);
    private_node_handle_.param("unknown_gain_max_depth",
                               unknown_gain_max_depth_, 1.20);
    private_node_handle_.param("unknown_gain_decay_sigma",
                               unknown_gain_decay_sigma_, 0.50);
    private_node_handle_.param("unknown_gain_seed_radius",
                               unknown_gain_seed_radius_, 0.12);
    private_node_handle_.param("preselection_gain_radius",
                               preselection_gain_radius_, 1.20);
    private_node_handle_.param("occupied_threshold", occupied_threshold_, 99);
    private_node_handle_.param("goal_gain_weight", goal_gain_weight_, 1.0);
    private_node_handle_.param("path_gain_weight", path_gain_weight_, 0.60);
    private_node_handle_.param("path_gain_decay_distance",
                               path_gain_decay_distance_, 3.0);
    private_node_handle_.param("path_gain_maximum_ratio",
                               path_gain_maximum_ratio_, 1.0);
    private_node_handle_.param("path_gain_minimum_cap",
                               path_gain_minimum_cap_, 1.0);
    private_node_handle_.param("path_gain_maximum_area",
                               path_gain_maximum_area_, 6.0);
    private_node_handle_.param("path_length_weight", path_length_weight_,
                               0.35);
    private_node_handle_.param("local_horizon_radius",
                               local_horizon_radius_, 5.0);
    private_node_handle_.param("local_horizon_exit_radius",
                               local_horizon_exit_radius_, 5.5);
    private_node_handle_.param("local_min_gain", local_min_gain_, 0.10);
    private_node_handle_.param("local_enter_confirm_cycles",
                               local_enter_confirm_cycles_, 2);
    private_node_handle_.param("local_exit_confirm_cycles",
                               local_exit_confirm_cycles_, 3);
    private_node_handle_.param("heading_continuity_weight",
                               heading_continuity_weight_, 0.30);
    private_node_handle_.param("reverse_direction_weight",
                               reverse_direction_weight_, 0.60);
    double reverse_angle_start_degrees = 90.0;
    private_node_handle_.param("reverse_angle_start_deg",
                               reverse_angle_start_degrees, 90.0);
    reverse_angle_start_ = reverse_angle_start_degrees * M_PI / 180.0;
    private_node_handle_.param("global_region_gain_weight",
                               global_region_gain_weight_, 1.0);
    private_node_handle_.param("global_region_distance_weight",
                               global_region_distance_weight_, 0.60);
    private_node_handle_.param("global_region_revisit_weight",
                               global_region_revisit_weight_, 0.40);
    private_node_handle_.param("global_region_switch_margin",
                               global_region_switch_margin_, 0.15);
    private_node_handle_.param("global_region_minimum_hold_time",
                               global_region_minimum_hold_time_, 5.0);
    private_node_handle_.param("turning_weight", turning_weight_, 0.50);
    private_node_handle_.param("clearance_weight", clearance_weight_, 0.30);
    private_node_handle_.param("clearance_cost_power",
                               clearance_cost_power_, 2.0);
    private_node_handle_.param("clearance_near_obstacle_multiplier",
                               clearance_near_obstacle_multiplier_, 3.0);
    private_node_handle_.param("repeat_penalty_weight",
                               repeat_penalty_weight_, 0.35);
    private_node_handle_.param("history_trace_radius", history_trace_radius_,
                               0.75);
    private_node_handle_.param("repeat_ignore_start_distance",
                               repeat_ignore_start_distance_, 1.0);
    private_node_handle_.param("repeat_sample_spacing",
                               repeat_sample_spacing_, 0.08);
    private_node_handle_.param("repeat_distance_sigma",
                               repeat_distance_sigma_, 0.30);
    private_node_handle_.param("repeat_distance_maximum",
                               repeat_distance_maximum_, 0.90);
    private_node_handle_.param("investment_cost_weight",
                               investment_cost_weight_, 0.10);
    private_node_handle_.param("investment_cost_maximum",
                               investment_cost_maximum_, 0.30);
    private_node_handle_.param("recent_trace_length",
                               recent_trace_length_, 12.0);
    private_node_handle_.param("recent_trace_minimum_spacing",
                               recent_trace_minimum_spacing_, 0.10);
    private_node_handle_.param("recent_trace_maximum_pose_jump",
                               recent_trace_maximum_pose_jump_, 1.0);
    private_node_handle_.param("recent_backtrack_match_radius",
                               recent_backtrack_match_radius_, 0.40);
    private_node_handle_.param("recent_backtrack_ignore_tail",
                               recent_backtrack_ignore_tail_, 0.75);
    double recent_backtrack_opposite_angle_degrees = 120.0;
    private_node_handle_.param("recent_backtrack_opposite_angle_degrees",
                               recent_backtrack_opposite_angle_degrees,
                               120.0);
    recent_backtrack_opposite_angle_ =
        recent_backtrack_opposite_angle_degrees * M_PI / 180.0;
    private_node_handle_.param("recent_backtrack_cost_weight",
                               recent_backtrack_cost_weight_, 0.30);
    private_node_handle_.param("recent_reverse_utility_weight",
                               recent_reverse_utility_weight_, 0.30);
    private_node_handle_.param("receding_horizon_preemption",
                               receding_horizon_preemption_, true);
    private_node_handle_.param("commit_path_distance",
                               commit_path_distance_, 1.20);
    private_node_handle_.param("commit_maximum_time",
                               commit_maximum_time_, 2.50);
    private_node_handle_.param("commitment_cost_maximum",
                               commitment_cost_maximum_, 0.40);
    private_node_handle_.param("commitment_override_advantage",
                               commitment_override_advantage_, 0.80);
    private_node_handle_.param("smooth_goal_change_cost_scale",
                               smooth_goal_change_cost_scale_, 0.20);
    private_node_handle_.param("normal_goal_change_cost_scale",
                               normal_goal_change_cost_scale_, 0.60);
    private_node_handle_.param("disruptive_goal_change_cost_scale",
                               disruptive_goal_change_cost_scale_, 1.00);
    double smooth_heading_degrees = 25.0;
    private_node_handle_.param("smooth_heading_degrees",
                               smooth_heading_degrees, 25.0);
    smooth_heading_ = smooth_heading_degrees * M_PI / 180.0;
    double disruptive_heading_degrees = 90.0;
    private_node_handle_.param("disruptive_heading_degrees",
                               disruptive_heading_degrees, 90.0);
    disruptive_heading_ = disruptive_heading_degrees * M_PI / 180.0;
    private_node_handle_.param("smooth_hold_time", smooth_hold_time_, 1.5);
    private_node_handle_.param("normal_hold_time", normal_hold_time_, 2.5);
    private_node_handle_.param("disruptive_hold_time",
                               disruptive_hold_time_, 4.0);
    private_node_handle_.param("smooth_switch_margin",
                               smooth_switch_margin_, 0.10);
    private_node_handle_.param("normal_switch_margin",
                               normal_switch_margin_, 0.30);
    private_node_handle_.param("disruptive_switch_margin",
                               disruptive_switch_margin_, 0.65);
    private_node_handle_.param("evidence_maximum", evidence_maximum_, 5);
    private_node_handle_.param("evidence_strong_bonus",
                               evidence_strong_bonus_, 0.20);
    private_node_handle_.param("evidence_deadband",
                               evidence_deadband_, 0.15);
    private_node_handle_.param("smooth_evidence_required",
                               smooth_evidence_required_, 2);
    private_node_handle_.param("normal_evidence_required",
                               normal_evidence_required_, 2);
    private_node_handle_.param("disruptive_evidence_required",
                               disruptive_evidence_required_, 3);
    private_node_handle_.param("minimum_challenger_observations",
                               minimum_challenger_observations_, 2);
    private_node_handle_.param("challenger_family_match_distance",
                               challenger_family_match_distance_, 1.50);
    private_node_handle_.param("same_goal_direct_radius",
                               same_goal_direct_radius_, 0.25);
    private_node_handle_.param("intra_cluster_switch_margin",
                               intra_cluster_switch_margin_, 0.15);
    private_node_handle_.param("qualified_switch_bonus",
                               qualified_switch_bonus_, 0.15);
    private_node_handle_.param("smooth_heading_switch_bonus",
                               smooth_heading_switch_bonus_, 0.20);
    private_node_handle_.param("normal_heading_switch_bonus",
                               normal_heading_switch_bonus_, 0.08);
    private_node_handle_.param("depleted_goal_bonus_maximum",
                               depleted_goal_bonus_maximum_, 0.25);
    private_node_handle_.param("goal_change_free_distance",
                               goal_change_free_distance_, 0.60);
    private_node_handle_.param("goal_change_cost_weight",
                               goal_change_cost_weight_, 0.10);
    private_node_handle_.param("goal_change_cost_maximum",
                               goal_change_cost_maximum_, 0.80);
    private_node_handle_.param("abandoned_goal_cooldown",
                               abandoned_goal_cooldown_, 10.0);
    private_node_handle_.param("abandoned_goal_match_radius",
                               abandoned_goal_match_radius_, 1.0);
    private_node_handle_.param("strong_switch_excess_advantage",
                               strong_switch_excess_advantage_, 1.20);
    private_node_handle_.param("strong_smooth_hold_time",
                               strong_smooth_hold_time_, 0.80);
    private_node_handle_.param("strong_normal_hold_time",
                               strong_normal_hold_time_, 1.00);
    private_node_handle_.param("strong_disruptive_hold_time",
                               strong_disruptive_hold_time_, 1.50);
    private_node_handle_.param("accepted_gain_minimum",
                               accepted_gain_minimum_, 0.50);
    private_node_handle_.param("depleted_goal_immediate_switch",
                               depleted_goal_immediate_switch_, true);
    private_node_handle_.param("depleted_goal_gain_threshold",
                               depleted_goal_gain_threshold_, 0.25);
    private_node_handle_.param("depleted_challenger_gain_minimum",
                               depleted_challenger_gain_minimum_, 0.10);
    private_node_handle_.param("gain_ema_alpha", gain_ema_alpha_, 0.35);
    private_node_handle_.param("fulfillment_margin_discount",
                               fulfillment_margin_discount_, 0.10);
    private_node_handle_.param("information_efficiency_tie_threshold",
                               information_efficiency_tie_threshold_, 0.10);
    private_node_handle_.param("goal_match_distance", goal_match_distance_,
                               0.40);
    private_node_handle_.param("goal_invalid_count",
                               active_goal_invalid_confirm_cycles_, 3);
    private_node_handle_.param("goal_reached_distance", goal_reached_distance_,
                               0.30);
    private_node_handle_.param("minimum_candidate_robot_distance",
                               minimum_candidate_robot_distance_, 0.45);
    private_node_handle_.param("minimum_total_information_gain",
                               minimum_total_information_gain_, 0.03);
    private_node_handle_.param("completed_goal_memory_radius",
                               completed_goal_memory_radius_, 0.80);
    private_node_handle_.param("completed_goal_memory_duration",
                               completed_goal_memory_duration_, 60.0);
    private_node_handle_.param("empty_candidate_confirm_cycles",
                               empty_candidate_confirm_cycles_, 2);
    private_node_handle_.param("candidate_maximum_age",
                               candidate_maximum_age_, 2.0);
    private_node_handle_.param("restrict_to_floor_interior",
                               restrict_to_floor_interior_, true);
    private_node_handle_.param("interior_minimum_x", interior_minimum_x_,
                               -9.50);
    private_node_handle_.param("interior_maximum_x", interior_maximum_x_,
                               9.50);
    private_node_handle_.param("interior_minimum_y", interior_minimum_y_,
                               0.0);
    private_node_handle_.param("interior_maximum_y", interior_maximum_y_,
                               35.91);
    private_node_handle_.param<std::string>(
        "plan_service", plan_service_,
        "/competition_navigation/cost_aware_plan");

    private_node_handle_.param<std::string>("base_frame", base_frame_, "base");
    private_node_handle_.param<std::string>(
        "candidate_topic", candidate_topic_,
        "/competition_exploration/viewpoint_candidates");
    private_node_handle_.param<std::string>(
        "structured_candidate_topic", structured_candidate_topic_,
        "/competition_exploration/clustered_viewpoint_candidates");
    private_node_handle_.param<std::string>(
        "goal_topic", goal_topic_,
        "/competition_exploration/nbv_goal_proposal");
    private_node_handle_.param<std::string>(
        "next_goal_topic", next_goal_topic_,
        "/competition_exploration/next_nbv_goal_proposal");
    private_node_handle_.param<std::string>(
        "active_goal_complete_topic", active_goal_complete_topic_,
        "/competition_exploration/active_frontier_observed");
    private_node_handle_.param<std::string>(
        "best_path_topic", best_path_topic_,
        "/competition_exploration/best_information_path");
    private_node_handle_.param<std::string>(
        "marker_topic", marker_topic_,
        "/competition_exploration/path_utility");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_,
        "/competition_exploration/path_utility_status");
    private_node_handle_.param<std::string>(
        "exploration_mode_topic", exploration_mode_topic_,
        "/competition_exploration/exploration_mode");
    private_node_handle_.param<std::string>(
        "history_map_topic", history_map_topic_,
        "/competition_exploration/exploration_history");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    private_node_handle_.param<std::string>(
        "region_state_topic", region_state_topic_,
        "/competition_exploration/region_state");
    private_node_handle_.param<std::string>(
        "region_stats_topic", region_stats_topic_,
        "/competition_exploration/region_exploration_stats");
    private_node_handle_.param<std::string>(
        "goal_cancel_topic", goal_cancel_topic_,
        "/competition_exploration/nbv_goal_cancel");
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
        "floor_0_costmap_topic", floor_0_costmap_topic_,
        "/global_costmap/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_1_costmap_topic", floor_1_costmap_topic_,
        "/global_costmap_floor_1/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_2_costmap_topic", floor_2_costmap_topic_,
        "/global_costmap_floor_2/costmap/costmap");

    update_rate_ = std::max(0.1, update_rate_);
    map_maximum_age_ = std::max(0.5, map_maximum_age_);
    planner_evaluations_per_cycle_ =
        std::max(1, planner_evaluations_per_cycle_);
    evaluation_cache_maximum_age_ =
        std::max(0.5, evaluation_cache_maximum_age_);
    challenger_evaluation_maximum_age_ =
        std::max(0.05, challenger_evaluation_maximum_age_);
    challenger_refreshes_per_cycle_ =
        std::max(1, challenger_refreshes_per_cycle_);
    path_sample_spacing_ = std::max(0.10, path_sample_spacing_);
    sensor_range_ = std::max(0.20, sensor_range_);
    sensor_fov_ = std::max(0.05, std::min(2.0 * M_PI, sensor_fov_));
    sensor_angular_step_ =
        std::max(0.01, std::min(sensor_fov_, sensor_angular_step_));
    unknown_gain_max_depth_ = std::max(0.10, unknown_gain_max_depth_);
    unknown_gain_decay_sigma_ = std::max(0.05, unknown_gain_decay_sigma_);
    unknown_gain_seed_radius_ = std::max(0.03, unknown_gain_seed_radius_);
    preselection_gain_radius_ = std::max(0.10, preselection_gain_radius_);
    occupied_threshold_ = std::max(1, std::min(100, occupied_threshold_));
    path_gain_decay_distance_ = std::max(0.10, path_gain_decay_distance_);
    path_gain_maximum_ratio_ = std::max(0.0, path_gain_maximum_ratio_);
    path_gain_minimum_cap_ = std::max(0.0, path_gain_minimum_cap_);
    path_gain_maximum_area_ =
        std::max(path_gain_minimum_cap_, path_gain_maximum_area_);
    local_horizon_radius_ = std::max(0.50, local_horizon_radius_);
    local_horizon_exit_radius_ =
        std::max(local_horizon_radius_, local_horizon_exit_radius_);
    local_min_gain_ = std::max(0.0, local_min_gain_);
    local_enter_confirm_cycles_ = std::max(1, local_enter_confirm_cycles_);
    local_exit_confirm_cycles_ = std::max(1, local_exit_confirm_cycles_);
    heading_continuity_weight_ = std::max(0.0, heading_continuity_weight_);
    reverse_direction_weight_ = std::max(0.0, reverse_direction_weight_);
    reverse_angle_start_ =
        std::max(0.0, std::min(M_PI, reverse_angle_start_));
    global_region_gain_weight_ = std::max(0.0, global_region_gain_weight_);
    global_region_distance_weight_ =
        std::max(0.0, global_region_distance_weight_);
    global_region_revisit_weight_ =
        std::max(0.0, global_region_revisit_weight_);
    global_region_switch_margin_ =
        std::max(0.0, global_region_switch_margin_);
    global_region_minimum_hold_time_ =
        std::max(0.0, global_region_minimum_hold_time_);
    clearance_cost_power_ = std::max(1.0, clearance_cost_power_);
    clearance_near_obstacle_multiplier_ =
        std::max(0.0, clearance_near_obstacle_multiplier_);
    repeat_penalty_weight_ = std::max(0.0, repeat_penalty_weight_);
    history_trace_radius_ = std::max(0.05, history_trace_radius_);
    repeat_ignore_start_distance_ =
        std::max(0.0, repeat_ignore_start_distance_);
    repeat_sample_spacing_ = std::max(0.03, repeat_sample_spacing_);
    repeat_distance_sigma_ = std::max(0.05, repeat_distance_sigma_);
    repeat_distance_maximum_ =
        std::max(repeat_distance_sigma_, repeat_distance_maximum_);
    investment_cost_weight_ = std::max(0.0, investment_cost_weight_);
    investment_cost_maximum_ = std::max(0.0, investment_cost_maximum_);
    recent_trace_length_ = std::max(1.0, recent_trace_length_);
    recent_trace_minimum_spacing_ =
        std::max(0.02, recent_trace_minimum_spacing_);
    recent_trace_maximum_pose_jump_ =
        std::max(recent_trace_minimum_spacing_,
                 recent_trace_maximum_pose_jump_);
    recent_backtrack_match_radius_ =
        std::max(0.05, recent_backtrack_match_radius_);
    recent_backtrack_ignore_tail_ =
        std::max(0.0, recent_backtrack_ignore_tail_);
    recent_backtrack_opposite_angle_ = std::max(
        0.5 * M_PI, std::min(M_PI, recent_backtrack_opposite_angle_));
    recent_backtrack_cost_weight_ =
        std::max(0.0, recent_backtrack_cost_weight_);
    recent_reverse_utility_weight_ =
        std::max(0.0, recent_reverse_utility_weight_);
    commit_path_distance_ = std::max(0.10, commit_path_distance_);
    commit_maximum_time_ = std::max(0.25, commit_maximum_time_);
    commitment_cost_maximum_ = std::max(0.0, commitment_cost_maximum_);
    commitment_override_advantage_ =
        std::max(0.0, commitment_override_advantage_);
    smooth_goal_change_cost_scale_ = std::max(
        0.0, std::min(1.0, smooth_goal_change_cost_scale_));
    normal_goal_change_cost_scale_ = std::max(
        smooth_goal_change_cost_scale_,
        std::min(1.0, normal_goal_change_cost_scale_));
    disruptive_goal_change_cost_scale_ = std::max(
        normal_goal_change_cost_scale_,
        std::min(1.0, disruptive_goal_change_cost_scale_));
    smooth_heading_ = std::max(0.0, std::min(M_PI, smooth_heading_));
    disruptive_heading_ =
        std::max(smooth_heading_, std::min(M_PI, disruptive_heading_));
    smooth_hold_time_ = std::max(0.0, smooth_hold_time_);
    normal_hold_time_ = std::max(smooth_hold_time_, normal_hold_time_);
    disruptive_hold_time_ =
        std::max(normal_hold_time_, disruptive_hold_time_);
    smooth_switch_margin_ = std::max(0.0, smooth_switch_margin_);
    normal_switch_margin_ =
        std::max(smooth_switch_margin_, normal_switch_margin_);
    disruptive_switch_margin_ =
        std::max(normal_switch_margin_, disruptive_switch_margin_);
    evidence_maximum_ = std::max(1, evidence_maximum_);
    evidence_strong_bonus_ = std::max(0.0, evidence_strong_bonus_);
    evidence_deadband_ = std::max(0.0, evidence_deadband_);
    smooth_evidence_required_ =
        std::max(1, std::min(evidence_maximum_, smooth_evidence_required_));
    normal_evidence_required_ = std::max(
        smooth_evidence_required_,
        std::min(evidence_maximum_, normal_evidence_required_));
    disruptive_evidence_required_ = std::max(
        normal_evidence_required_,
        std::min(evidence_maximum_, disruptive_evidence_required_));
    minimum_challenger_observations_ =
        std::max(2, minimum_challenger_observations_);
    challenger_family_match_distance_ =
        std::max(goal_match_distance_, challenger_family_match_distance_);
    same_goal_direct_radius_ = std::max(0.05, same_goal_direct_radius_);
    intra_cluster_switch_margin_ =
        std::max(0.0, intra_cluster_switch_margin_);
    qualified_switch_bonus_ = std::max(0.0, qualified_switch_bonus_);
    smooth_heading_switch_bonus_ =
        std::max(0.0, smooth_heading_switch_bonus_);
    normal_heading_switch_bonus_ =
        std::max(0.0, normal_heading_switch_bonus_);
    depleted_goal_bonus_maximum_ =
        std::max(0.0, depleted_goal_bonus_maximum_);
    goal_change_free_distance_ = std::max(0.0, goal_change_free_distance_);
    goal_change_cost_weight_ = std::max(0.0, goal_change_cost_weight_);
    goal_change_cost_maximum_ = std::max(0.0, goal_change_cost_maximum_);
    abandoned_goal_cooldown_ = std::max(0.0, abandoned_goal_cooldown_);
    abandoned_goal_match_radius_ =
        std::max(goal_match_distance_, abandoned_goal_match_radius_);
    strong_switch_excess_advantage_ =
        std::max(0.0, strong_switch_excess_advantage_);
    strong_smooth_hold_time_ =
        std::max(0.0, std::min(smooth_hold_time_, strong_smooth_hold_time_));
    strong_normal_hold_time_ = std::max(
        strong_smooth_hold_time_,
        std::min(normal_hold_time_, strong_normal_hold_time_));
    strong_disruptive_hold_time_ = std::max(
        strong_normal_hold_time_,
        std::min(disruptive_hold_time_, strong_disruptive_hold_time_));
    accepted_gain_minimum_ = std::max(0.05, accepted_gain_minimum_);
    depleted_goal_gain_threshold_ =
        std::max(0.0, depleted_goal_gain_threshold_);
    depleted_challenger_gain_minimum_ =
        std::max(0.0, depleted_challenger_gain_minimum_);
    gain_ema_alpha_ = std::max(0.01, std::min(1.0, gain_ema_alpha_));
    fulfillment_margin_discount_ =
        std::max(0.0, fulfillment_margin_discount_);
    information_efficiency_tie_threshold_ =
        std::max(0.0, information_efficiency_tie_threshold_);
    goal_match_distance_ =
        std::max(same_goal_direct_radius_, goal_match_distance_);
    active_goal_invalid_confirm_cycles_ =
        std::max(1, active_goal_invalid_confirm_cycles_);
    goal_reached_distance_ = std::max(0.05, goal_reached_distance_);
    minimum_candidate_robot_distance_ = std::max(
        goal_reached_distance_, minimum_candidate_robot_distance_);
    minimum_total_information_gain_ =
        std::max(0.0, minimum_total_information_gain_);
    completed_goal_memory_radius_ =
        std::max(goal_match_distance_, completed_goal_memory_radius_);
    completed_goal_memory_duration_ =
        std::max(1.0, completed_goal_memory_duration_);
    empty_candidate_confirm_cycles_ =
        std::max(1, empty_candidate_confirm_cycles_);
    candidate_maximum_age_ = std::max(0.25, candidate_maximum_age_);
    if (interior_minimum_x_ > interior_maximum_x_)
      std::swap(interior_minimum_x_, interior_maximum_x_);
    if (interior_minimum_y_ > interior_maximum_y_)
      std::swap(interior_minimum_y_, interior_maximum_y_);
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

  static bool worldToCell(const nav_msgs::OccupancyGrid& map,
                          const geometry_msgs::Point& point, Cell* cell) {
    if (cell == nullptr || map.info.resolution <= 0.0) return false;
    const double yaw = tf2::getYaw(map.info.origin.orientation);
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

  static geometry_msgs::Point cellToWorld(
      const nav_msgs::OccupancyGrid& map, const Cell& cell) {
    const double yaw = tf2::getYaw(map.info.origin.orientation);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double local_x =
        (static_cast<double>(cell.x) + 0.5) * map.info.resolution;
    const double local_y =
        (static_cast<double>(cell.y) + 0.5) * map.info.resolution;
    geometry_msgs::Point point;
    point.x = map.info.origin.position.x + c * local_x - s * local_y;
    point.y = map.info.origin.position.y + s * local_x + c * local_y;
    point.z = map.info.origin.position.z;
    return point;
  }

  bool pointInFloorInterior(const geometry_msgs::Point& point) const {
    if (!restrict_to_floor_interior_) return true;
    return point.x >= interior_minimum_x_ &&
           point.x <= interior_maximum_x_ &&
           point.y >= interior_minimum_y_ &&
           point.y <= interior_maximum_y_;
  }

  bool currentPose(const std::string& frame,
                   geometry_msgs::PoseStamped* pose) const {
    if (pose == nullptr || frame.empty()) return false;
    try {
      const auto transform = transform_buffer_.lookupTransform(
          frame, base_frame_, ros::Time(0), ros::Duration(0.10));
      pose->header = transform.header;
      pose->header.frame_id = frame;
      pose->pose.position.x = transform.transform.translation.x;
      pose->pose.position.y = transform.transform.translation.y;
      pose->pose.position.z = transform.transform.translation.z;
      pose->pose.orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0, "路径收益无法查询 %s -> %s：%s。",
                        frame.c_str(), base_frame_.c_str(), exception.what());
      return false;
    }
  }

  double localUnknownArea(const nav_msgs::OccupancyGrid& map,
                          const geometry_msgs::Point& point) const {
    Cell center;
    if (!worldToCell(map, point, &center)) return 0.0;
    const int radius = static_cast<int>(
        std::ceil(preselection_gain_radius_ / map.info.resolution));
    std::size_t count = 0;
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            preselection_gain_radius_) {
          continue;
        }
        const int x = center.x + ox;
        const int y = center.y + oy;
        if (inside(map, x, y) &&
            pointInFloorInterior(cellToWorld(map, Cell{x, y})) &&
            map.data[indexOf(map, x, y)] < 0) {
          ++count;
        }
      }
    }
    return count * map.info.resolution * map.info.resolution;
  }

  std::unordered_set<std::size_t> visibleUnknown(
      const nav_msgs::OccupancyGrid& map,
      const geometry_msgs::Pose& sensor_pose) const {
    std::unordered_set<std::size_t> visible;
    const double center_yaw = tf2::getYaw(sensor_pose.orientation);
    const double first_angle = center_yaw - 0.5 * sensor_fov_;
    const int ray_count = std::max(
        1, static_cast<int>(std::ceil(sensor_fov_ / sensor_angular_step_)));
    const double angle_step = sensor_fov_ / static_cast<double>(ray_count);
    const double range_step = std::max(0.5 * map.info.resolution, 0.025);

    for (int ray = 0; ray <= ray_count; ++ray) {
      const double angle = first_angle + ray * angle_step;
      const double c = std::cos(angle);
      const double s = std::sin(angle);
      Cell previous{-1, -1};
      for (double range = range_step; range <= sensor_range_;
           range += range_step) {
        geometry_msgs::Point point = sensor_pose.position;
        point.x += range * c;
        point.y += range * s;
        Cell cell;
        if (!worldToCell(map, point, &cell)) break;
        if (!pointInFloorInterior(point)) break;
        if (cell.x == previous.x && cell.y == previous.y) continue;
        previous = cell;
        const int value = map.data[indexOf(map, cell.x, cell.y)];
        if (value >= occupied_threshold_) break;
        if (value < 0) visible.insert(indexOf(map, cell.x, cell.y));
      }
    }
    return visible;
  }

  std::unordered_map<std::size_t, double> frontierUnknownWeights(
      const nav_msgs::OccupancyGrid& map,
      const geometry_msgs::Point& frontier_anchor,
      const geometry_msgs::Vector3& frontier_normal) const {
    std::unordered_map<std::size_t, double> depths;
    if (map.info.resolution <= 0.0) return depths;

    const double normal_norm =
        std::hypot(frontier_normal.x, frontier_normal.y);
    if (normal_norm < 1e-6) return depths;
    const double normal_x = frontier_normal.x / normal_norm;
    const double normal_y = frontier_normal.y / normal_norm;
    Cell anchor_cell;
    if (!worldToCell(map, frontier_anchor, &anchor_cell)) return depths;

    struct QueueEntry {
      Cell cell;
      double depth = 0.0;
    };
    std::deque<QueueEntry> queue;
    const int seed_radius = std::max(
        1, static_cast<int>(std::ceil(unknown_gain_seed_radius_ /
                                     map.info.resolution)));
    for (int oy = -seed_radius; oy <= seed_radius; ++oy) {
      for (int ox = -seed_radius; ox <= seed_radius; ++ox) {
        const Cell seed{anchor_cell.x + ox, anchor_cell.y + oy};
        if (!inside(map, seed.x, seed.y)) continue;
        const geometry_msgs::Point point = cellToWorld(map, seed);
        const double dx = point.x - frontier_anchor.x;
        const double dy = point.y - frontier_anchor.y;
        const double radial = std::hypot(dx, dy);
        if (radial > unknown_gain_seed_radius_ + map.info.resolution ||
            dx * normal_x + dy * normal_y < -map.info.resolution ||
            !pointInFloorInterior(point) ||
            map.data[indexOf(map, seed.x, seed.y)] >= 0) {
          continue;
        }
        const std::size_t index = indexOf(map, seed.x, seed.y);
        const double depth =
            std::max(static_cast<double>(map.info.resolution), radial);
        const auto inserted = depths.emplace(index, depth);
        if (inserted.second || depth + 1e-9 < inserted.first->second) {
          inserted.first->second = depth;
          queue.push_back({seed, depth});
        }
      }
    }

    static const std::array<Cell, 8> neighbors{{
        {-1, -1}, {0, -1}, {1, -1}, {-1, 0},
        {1, 0},   {-1, 1}, {0, 1},  {1, 1}}};
    while (!queue.empty()) {
      const QueueEntry current = queue.front();
      queue.pop_front();
      for (const Cell& offset : neighbors) {
        const Cell next{current.cell.x + offset.x,
                        current.cell.y + offset.y};
        if (!inside(map, next.x, next.y)) continue;
        const geometry_msgs::Point point = cellToWorld(map, next);
        const double dx = point.x - frontier_anchor.x;
        const double dy = point.y - frontier_anchor.y;
        if (dx * normal_x + dy * normal_y < -map.info.resolution ||
            !pointInFloorInterior(point) ||
            map.data[indexOf(map, next.x, next.y)] >= 0) {
          continue;
        }
        const double step = map.info.resolution *
            ((offset.x != 0 && offset.y != 0) ? std::sqrt(2.0) : 1.0);
        const double depth = current.depth + step;
        if (depth > unknown_gain_max_depth_ + 1e-9) continue;
        const std::size_t index = indexOf(map, next.x, next.y);
        const auto known = depths.find(index);
        if (known != depths.end() && known->second <= depth + 1e-9) continue;
        depths[index] = depth;
        queue.push_back({next, depth});
      }
    }

    std::unordered_map<std::size_t, double> weights;
    weights.reserve(depths.size());
    for (const auto& entry : depths) {
      weights.emplace(entry.first,
                      std::exp(-entry.second / unknown_gain_decay_sigma_));
    }
    return weights;
  }

  std::vector<geometry_msgs::Pose> samplePath(const nav_msgs::Path& path,
                                               double* length) const {
    std::vector<geometry_msgs::Pose> samples;
    if (length != nullptr) *length = 0.0;
    if (path.poses.empty()) return samples;
    samples.push_back(path.poses.front().pose);
    double distance_since_sample = 0.0;

    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const geometry_msgs::Point& first = path.poses[i - 1].pose.position;
      const geometry_msgs::Point& second = path.poses[i].pose.position;
      const double segment = pointDistance(first, second);
      if (length != nullptr) *length += segment;
      if (segment < 1e-6) continue;
      const double yaw = std::atan2(second.y - first.y, second.x - first.x);
      double position = path_sample_spacing_ - distance_since_sample;
      while (position <= segment + 1e-9) {
        geometry_msgs::Pose sample;
        const double ratio = position / segment;
        sample.position.x = first.x + ratio * (second.x - first.x);
        sample.position.y = first.y + ratio * (second.y - first.y);
        sample.position.z = first.z + ratio * (second.z - first.z);
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, yaw);
        sample.orientation = tf2::toMsg(orientation);
        samples.push_back(sample);
        position += path_sample_spacing_;
      }
      distance_since_sample =
          std::fmod(distance_since_sample + segment, path_sample_spacing_);
    }

    if (pointDistance(samples.back().position,
                      path.poses.back().pose.position) > 0.02) {
      samples.push_back(path.poses.back().pose);
    }
    return samples;
  }

  double turningCost(const std::vector<geometry_msgs::Pose>& samples,
                     const double robot_yaw) const {
    double total = 0.0;
    double previous_yaw = robot_yaw;
    for (std::size_t i = 1; i < samples.size(); ++i) {
      const double dx = samples[i].position.x - samples[i - 1].position.x;
      const double dy = samples[i].position.y - samples[i - 1].position.y;
      if (std::hypot(dx, dy) < 0.05) continue;
      const double yaw = std::atan2(dy, dx);
      total += std::abs(wrapAngle(yaw - previous_yaw));
      previous_yaw = yaw;
    }
    return total;
  }

  double initialHeadingChange(
      const std::vector<geometry_msgs::Pose>& samples,
      const double robot_yaw) const {
    for (std::size_t i = 1; i < samples.size(); ++i) {
      const double dx = samples[i].position.x - samples[i - 1].position.x;
      const double dy = samples[i].position.y - samples[i - 1].position.y;
      if (std::hypot(dx, dy) < 0.05) continue;
      return std::abs(wrapAngle(std::atan2(dy, dx) - robot_yaw));
    }
    return 0.0;
  }

  double clearanceCost(const nav_msgs::OccupancyGrid& costmap,
                       const std::vector<geometry_msgs::Pose>& samples) const {
    if (samples.size() < 2) return 0.0;
    double total = 0.0;
    for (std::size_t index = 1; index < samples.size(); ++index) {
      const double segment = pointDistance(samples[index - 1].position,
                                           samples[index].position);
      Cell cell;
      if (!worldToCell(costmap, samples[index].position, &cell)) {
        total += 4.0 * segment;
        continue;
      }
      const int value = costmap.data[indexOf(costmap, cell.x, cell.y)];
      if (value < 0) {
        total += 4.0 * segment;
        continue;
      }
      const double normalized =
          std::max(0.0, std::min(1.0, static_cast<double>(value) / 100.0));
      const double penalty =
          std::pow(normalized, clearance_cost_power_) *
          (1.0 + clearance_near_obstacle_multiplier_ * normalized);
      total += penalty * segment;
    }
    return total;
  }

  static bool sameHistoryGeometry(const nav_msgs::OccupancyGrid& map,
                                  const ExplorationHistory& history) {
    return history.width == map.info.width &&
           history.height == map.info.height &&
           std::abs(history.resolution - map.info.resolution) < 1e-9 &&
           std::abs(history.origin.position.x -
                    map.info.origin.position.x) < 1e-6 &&
           std::abs(history.origin.position.y -
                    map.info.origin.position.y) < 1e-6 &&
           history.frame_id == map.header.frame_id;
  }

  ExplorationHistory& ensureHistory(const nav_msgs::OccupancyGrid& map) {
    ExplorationHistory& history =
        exploration_history_[static_cast<std::size_t>(active_floor_)];
    if (sameHistoryGeometry(map, history)) return history;
    history.width = map.info.width;
    history.height = map.info.height;
    history.resolution = map.info.resolution;
    history.origin = map.info.origin;
    history.frame_id = map.header.frame_id;
    history.data.assign(map.data.size(), 0);
    ROS_INFO("探索历史地图已为第%d层初始化：%ux%u，分辨率 %.3fm。",
             active_floor_ + 1, history.width, history.height,
             history.resolution);
    return history;
  }

  void updateHistory(const nav_msgs::OccupancyGrid& map,
                     const geometry_msgs::Point& robot) {
    ExplorationHistory& history = ensureHistory(map);
    Cell center;
    if (!worldToCell(map, robot, &center)) return;
    const int radius = static_cast<int>(
        std::ceil(history_trace_radius_ / map.info.resolution));
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        if (std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                map.info.resolution >
            history_trace_radius_) {
          continue;
        }
        const int x = center.x + ox;
        const int y = center.y + oy;
        if (!inside(map, x, y)) continue;
        history.data[indexOf(map, x, y)] = 100;
      }
    }
  }

  void updateRecentTrace(const geometry_msgs::Point& robot) {
    RecentTrace& trace = recent_traces_[static_cast<std::size_t>(active_floor_)];
    if (trace.points.empty()) {
      trace.points.push_back(robot);
      return;
    }
    const double step = pointDistance(trace.points.back(), robot);
    if (step < recent_trace_minimum_spacing_) return;
    if (step > recent_trace_maximum_pose_jump_) {
      trace.points.clear();
      trace.length = 0.0;
      trace.points.push_back(robot);
      return;
    }
    trace.points.push_back(robot);
    trace.length += step;
    while (trace.points.size() > 2 && trace.length > recent_trace_length_) {
      trace.length -= pointDistance(trace.points[0], trace.points[1]);
      trace.points.pop_front();
    }
  }

  void updateGoalInvestment(const geometry_msgs::Point& robot) {
    if (!investment_pose_valid_) {
      investment_pose_ = robot;
      investment_pose_valid_ = true;
      return;
    }
    const double step = pointDistance(investment_pose_, robot);
    investment_pose_ = robot;
    if (!active_goal_) {
      active_goal_invested_distance_ = 0.0;
      return;
    }
    if (step <= recent_trace_maximum_pose_jump_)
      active_goal_invested_distance_ += step;
  }

  double recentReverseOverlap(
      const std::vector<geometry_msgs::Pose>& samples) const {
    const RecentTrace& trace =
        recent_traces_[static_cast<std::size_t>(active_floor_)];
    if (samples.size() < 2 || trace.points.size() < 2) return 0.0;

    std::vector<double> distance_to_tail(trace.points.size(), 0.0);
    for (std::size_t i = trace.points.size() - 1; i > 0; --i) {
      distance_to_tail[i - 1] =
          distance_to_tail[i] + pointDistance(trace.points[i - 1],
                                              trace.points[i]);
    }

    double overlap = 0.0;
    for (std::size_t i = 1; i < samples.size(); ++i) {
      const geometry_msgs::Point& path_start = samples[i - 1].position;
      const geometry_msgs::Point& path_end = samples[i].position;
      const double path_segment = pointDistance(path_start, path_end);
      if (path_segment < 0.02) continue;
      const double path_heading =
          std::atan2(path_end.y - path_start.y, path_end.x - path_start.x);
      geometry_msgs::Point midpoint;
      midpoint.x = 0.5 * (path_start.x + path_end.x);
      midpoint.y = 0.5 * (path_start.y + path_end.y);

      bool reverse_match = false;
      for (std::size_t j = 1; j < trace.points.size(); ++j) {
        if (distance_to_tail[j] < recent_backtrack_ignore_tail_) continue;
        const geometry_msgs::Point& trace_start = trace.points[j - 1];
        const geometry_msgs::Point& trace_end = trace.points[j];
        if (pointSegmentDistance(midpoint, trace_start, trace_end) >
            recent_backtrack_match_radius_) {
          continue;
        }
        const double trace_heading =
            std::atan2(trace_end.y - trace_start.y,
                       trace_end.x - trace_start.x);
        if (std::abs(wrapAngle(path_heading - trace_heading)) >=
            recent_backtrack_opposite_angle_) {
          reverse_match = true;
          break;
        }
      }
      if (reverse_match) overlap += path_segment;
    }
    return overlap;
  }

  double repeatCost(const nav_msgs::OccupancyGrid& map,
                    const std::vector<geometry_msgs::Pose>& samples,
                    const double path_length) const {
    const ExplorationHistory& history =
        exploration_history_[static_cast<std::size_t>(active_floor_)];
    if (!sameHistoryGeometry(map, history) || samples.size() < 2 ||
        path_length <= repeat_ignore_start_distance_) {
      return 0.0;
    }
    const int search_radius = static_cast<int>(std::ceil(
        repeat_distance_maximum_ / history.resolution));
    auto history_distance = [&](const geometry_msgs::Point& point) {
      Cell center;
      if (!worldToCell(map, point, &center))
        return std::numeric_limits<double>::infinity();
      double best = std::numeric_limits<double>::infinity();
      for (int oy = -search_radius; oy <= search_radius; ++oy) {
        for (int ox = -search_radius; ox <= search_radius; ++ox) {
          if (!inside(map, center.x + ox, center.y + oy) ||
              std::hypot(static_cast<double>(ox), static_cast<double>(oy)) *
                      history.resolution >
                  repeat_distance_maximum_ + history.resolution) {
            continue;
          }
          const std::size_t index = indexOf(map, center.x + ox, center.y + oy);
          if (history.data[index] <= 0) continue;
          best = std::min(
              best,
              pointDistance(point,
                            cellToWorld(map, Cell{center.x + ox,
                                                  center.y + oy})));
        }
      }
      return best;
    };

    double travelled = 0.0;
    double repeated_length = 0.0;
    for (std::size_t index = 1; index < samples.size(); ++index) {
      const geometry_msgs::Point& first = samples[index - 1].position;
      const geometry_msgs::Point& second = samples[index].position;
      const double segment = pointDistance(first, second);
      if (segment < 1e-6) continue;
      const int subdivisions = std::max(
          1, static_cast<int>(std::ceil(segment / repeat_sample_spacing_)));
      const double ds = segment / static_cast<double>(subdivisions);
      for (int sample = 0; sample < subdivisions; ++sample) {
        const double arc = travelled + (sample + 0.5) * ds;
        if (arc <= repeat_ignore_start_distance_) continue;
        const double ratio =
            (static_cast<double>(sample) + 0.5) / subdivisions;
        geometry_msgs::Point point;
        point.x = first.x + ratio * (second.x - first.x);
        point.y = first.y + ratio * (second.y - first.y);
        point.z = first.z + ratio * (second.z - first.z);
        const double distance = history_distance(point);
        if (!std::isfinite(distance) ||
            distance > repeat_distance_maximum_) {
          continue;
        }
        const double normalized = distance / repeat_distance_sigma_;
        repeated_length +=
            ds * std::exp(-0.5 * normalized * normalized);
      }
      travelled += segment;
    }
    return repeated_length;
  }

  void publishHistory(const nav_msgs::OccupancyGrid& map) {
    const ExplorationHistory& history =
        exploration_history_[static_cast<std::size_t>(active_floor_)];
    if (!sameHistoryGeometry(map, history)) return;
    nav_msgs::OccupancyGrid output;
    output.header = map.header;
    output.header.stamp = ros::Time::now();
    output.info = map.info;
    output.data = history.data;
    history_publisher_.publish(output);
  }

  bool evaluate(const nav_msgs::OccupancyGrid& map,
                const nav_msgs::OccupancyGrid& costmap,
                const geometry_msgs::PoseStamped& robot,
                const geometry_msgs::Pose& candidate,
                const geometry_msgs::Point& frontier_anchor,
                const geometry_msgs::Vector3& frontier_normal,
                Evaluation* output,
                const bool allow_low_information = false) {
    if (output == nullptr) return false;
    nav_msgs::GetPlan request;
    request.request.start = robot;
    request.request.goal.header = robot.header;
    request.request.goal.pose = candidate;
    request.request.tolerance = 0.30;
    if (!plan_client_.call(request.request, request.response) ||
        request.response.plan.poses.size() < 2) {
      return false;
    }
    output->goal = request.request.goal;
    output->path = request.response.plan;
    output->frontier_anchor = frontier_anchor;
    output->frontier_normal = frontier_normal;
    std::vector<geometry_msgs::Pose> samples =
        samplePath(output->path, &output->path_length);
    if (samples.size() < 2) return false;

    const auto current_visible = visibleUnknown(map, robot.pose);
    const auto raw_goal_visible = visibleUnknown(map, output->goal.pose);
    const auto frontier_weights = frontierUnknownWeights(
        map, frontier_anchor, frontier_normal);
    if (frontier_weights.empty() && !allow_low_information) return false;
    std::unordered_set<std::size_t> goal_visible;
    double weighted_goal_cells = 0.0;
    for (const std::size_t index : raw_goal_visible) {
      if (current_visible.count(index) > 0U) continue;
      double weight_value = 1.0;
      const auto weight = frontier_weights.find(index);
      if (weight == frontier_weights.end()) continue;
      weight_value = weight->second;
      goal_visible.insert(index);
      weighted_goal_cells += weight_value;
    }
    std::unordered_set<std::size_t> path_visible;
    double discounted_path_cells = 0.0;
    double travelled = 0.0;
    for (std::size_t i = 0; i + 1 < samples.size(); ++i) {
      if (i > 0) {
        travelled += pointDistance(samples[i - 1].position,
                                   samples[i].position);
      }
      const auto visible = visibleUnknown(map, samples[i]);
      const double discount =
          std::exp(-travelled / path_gain_decay_distance_);
      for (const std::size_t index : visible) {
        if (current_visible.count(index) > 0U ||
            goal_visible.count(index) > 0U ||
            !path_visible.insert(index).second) {
          continue;
        }
        discounted_path_cells += discount;
      }
    }

    const double cell_area = map.info.resolution * map.info.resolution;
    output->goal_gain = weighted_goal_cells * cell_area;
    output->raw_path_gain = discounted_path_cells * cell_area;
    const double path_gain_cap = std::min(
        path_gain_maximum_area_,
        std::max(path_gain_minimum_cap_,
                 path_gain_maximum_ratio_ * output->goal_gain));
    output->path_gain = std::min(output->raw_path_gain, path_gain_cap);
    if (output->goal_gain + output->path_gain <
            minimum_total_information_gain_ &&
        !allow_low_information) {
      return false;
    }
    const double robot_yaw = tf2::getYaw(robot.pose.orientation);
    output->turning_cost = turningCost(samples, robot_yaw);
    output->initial_heading_change =
        initialHeadingChange(samples, robot_yaw);
    output->clearance_cost = clearanceCost(costmap, samples);
    output->repeat_cost = repeatCost(map, samples, output->path_length);
    output->recent_reverse_overlap = recentReverseOverlap(samples);
    output->heading_continuity_bonus =
        heading_continuity_weight_ *
        0.5 * (1.0 + std::cos(output->initial_heading_change));
    const double reverse_denominator =
        std::max(1e-6, M_PI - reverse_angle_start_);
    output->reverse_direction_cost =
        reverse_direction_weight_ *
        std::max(0.0, output->initial_heading_change -
                          reverse_angle_start_) /
        reverse_denominator;
    output->base_utility =
        goal_gain_weight_ * output->goal_gain +
        path_gain_weight_ * output->path_gain -
        path_length_weight_ * output->path_length -
        turning_weight_ * output->turning_cost -
        clearance_weight_ * output->clearance_cost -
        repeat_penalty_weight_ * output->repeat_cost -
        recent_reverse_utility_weight_ * output->recent_reverse_overlap;
    // Local/Global hierarchy is applied after all feasible paths have been
    // evaluated. Global relocation keeps the original NBV utility; Local mode
    // adds only the TARE-style motion-continuity preference.
    output->utility = output->base_utility;
    return std::isfinite(output->utility);
  }

  bool matchesActive(const geometry_msgs::Pose& pose) const {
    return active_goal_ &&
           pointDistance(pose.position, active_goal_pose_.pose.position) <=
               goal_match_distance_;
  }

  bool matchesActiveExact(const geometry_msgs::Pose& pose) const {
    return active_goal_ &&
           pointDistance(pose.position, active_goal_pose_.pose.position) <=
               0.05;
  }

  void resetPendingGoalSwitch() {
    pending_goal_switch_ = false;
    pending_goal_switch_frontier_id_ = 0U;
    pending_goal_switch_cluster_id_ = 0U;
    pending_goal_evidence_ = 0;
    pending_goal_observations_ = 0;
  }

  void pruneCompletedGoals(const ros::Time& now) {
    auto& goals =
        completed_goals_[static_cast<std::size_t>(active_floor_)];
    goals.erase(std::remove_if(goals.begin(), goals.end(),
                               [this, &now](const CompletedGoal& goal) {
                                 return (now - goal.stamp).toSec() >
                                        completed_goal_memory_duration_;
                               }),
                goals.end());
  }

  bool completedGoalNearby(const geometry_msgs::Point& point) const {
    const auto& goals =
        completed_goals_[static_cast<std::size_t>(active_floor_)];
    return std::any_of(goals.begin(), goals.end(),
                       [this, &point](const CompletedGoal& goal) {
                         return pointDistance(point, goal.position) <=
                                completed_goal_memory_radius_;
                       });
  }

  void rememberCompletedGoal(const geometry_msgs::PoseStamped& goal,
                             const ros::Time& now) {
    auto& goals =
        completed_goals_[static_cast<std::size_t>(active_floor_)];
    for (CompletedGoal& remembered : goals) {
      if (pointDistance(remembered.position, goal.pose.position) <=
          completed_goal_memory_radius_) {
        remembered.position = goal.pose.position;
        remembered.stamp = now;
        return;
      }
    }
    goals.push_back({goal.pose.position, now});
  }

  void pruneAbandonedGoals(const ros::Time& now) {
    auto& goals =
        abandoned_goals_[static_cast<std::size_t>(active_floor_)];
    goals.erase(
        std::remove_if(goals.begin(), goals.end(),
                       [this, &now](const AbandonedGoal& goal) {
                         return (now - goal.stamp).toSec() >
                                abandoned_goal_cooldown_;
                       }),
        goals.end());
  }

  void rememberAbandonedGoal(const geometry_msgs::PoseStamped& goal,
                             const std::uint64_t cluster_id,
                             const ros::Time& now) {
    if (abandoned_goal_cooldown_ <= 0.0) return;
    auto& goals =
        abandoned_goals_[static_cast<std::size_t>(active_floor_)];
    for (AbandonedGoal& remembered : goals) {
      if ((cluster_id != 0U && remembered.cluster_id == cluster_id) ||
          pointDistance(remembered.position, goal.pose.position) <=
              abandoned_goal_match_radius_) {
        remembered.position = goal.pose.position;
        remembered.cluster_id = cluster_id;
        remembered.stamp = now;
        return;
      }
    }
    goals.push_back({goal.pose.position, cluster_id, now});
  }

  double abandonedGoalCooldownRemaining(const Evaluation& candidate,
                                        const ros::Time& now) const {
    const auto& goals =
        abandoned_goals_[static_cast<std::size_t>(active_floor_)];
    double remaining = 0.0;
    for (const AbandonedGoal& goal : goals) {
      const bool matches_cluster =
          candidate.cluster_id != 0U && goal.cluster_id == candidate.cluster_id;
      const bool matches_position =
          pointDistance(candidate.goal.pose.position, goal.position) <=
          abandoned_goal_match_radius_;
      if (!matches_cluster && !matches_position) continue;
      remaining = std::max(
          remaining,
          abandoned_goal_cooldown_ - (now - goal.stamp).toSec());
    }
    return std::max(0.0, remaining);
  }

  const Evaluation* bestSwitchCandidate(
      const std::vector<Evaluation>& values, const ros::Time& now) const {
    const Evaluation* best = nullptr;
    const Evaluation* current = nullptr;
    for (const Evaluation& value : values) {
      if (matchesActiveExact(value.goal.pose)) {
        current = &value;
        continue;
      }
      // Nearby samples are endpoint jitter of the active branch, not real
      // challengers.  Skipping them here prevents a near duplicate from being
      // ranked first and then hiding the next genuinely different branch.
      if (active_goal_ &&
          pointDistance(value.goal.pose.position,
                        active_goal_pose_.pose.position) <=
              same_goal_direct_radius_) {
        continue;
      }
      if (abandonedGoalCooldownRemaining(value, now) > 0.0) continue;
      if (best == nullptr ||
          value.utility >
              best->utility + information_efficiency_tie_threshold_ ||
          (std::abs(value.utility - best->utility) <=
               information_efficiency_tie_threshold_ &&
           informationEfficiency(value) > informationEfficiency(*best))) {
        best = &value;
      }
    }
    return best != nullptr ? best : current;
  }

  double informationEfficiency(const Evaluation& value) const {
    return (value.goal_gain + value.path_gain) /
           std::max(0.10, value.path_length);
  }

  const Evaluation* bestEvaluation(
      const std::vector<Evaluation>& values) const {
    if (values.empty()) return nullptr;
    const Evaluation* best = &values.front();
    for (const Evaluation& value : values) {
      if (value.utility >
          best->utility + information_efficiency_tie_threshold_) {
        best = &value;
        continue;
      }
      if (std::abs(value.utility - best->utility) <=
              information_efficiency_tie_threshold_ &&
          informationEfficiency(value) > informationEfficiency(*best)) {
        best = &value;
      }
    }
    return best;
  }

  static std::string explorationModeName(const ExplorationMode mode) {
    if (mode == ExplorationMode::kLocalExplore) return "LOCAL_EXPLORE";
    if (mode == ExplorationMode::kRoomInternalRelocate)
      return "ROOM_INTERNAL_RELOCATE";
    return "GLOBAL_RELOCATE";
  }

  void resetHierarchyState() {
    exploration_mode_ = ExplorationMode::kLocalExplore;
    hierarchy_initialized_ = false;
    local_enter_confirm_count_ = 0;
    local_exit_confirm_count_ = 0;
    local_valid_candidate_count_ = 0;
    local_effective_frontier_count_ = 0;
    local_remaining_gain_ = 0.0;
    global_target_region_id_ = -1;
    global_target_region_score_ =
        -std::numeric_limits<double>::infinity();
    global_target_region_stamp_ = ros::Time();
    hierarchy_mode_changed_ = true;
  }

  void setExplorationMode(const ExplorationMode next, const ros::Time& now,
                          const std::string& reason) {
    if (next == exploration_mode_) return;
    exploration_mode_ = next;
    hierarchy_mode_changed_ = true;
    local_enter_confirm_count_ = 0;
    local_exit_confirm_count_ = 0;
    if (next == ExplorationMode::kLocalExplore) {
      global_target_region_id_ = -1;
      global_target_region_score_ =
          -std::numeric_limits<double>::infinity();
      global_target_region_stamp_ = ros::Time();
    } else if (next == ExplorationMode::kRoomInternalRelocate) {
      global_target_region_id_ = locked_region_id_;
      global_target_region_score_ = 0.0;
      global_target_region_stamp_ = now;
    } else {
      global_target_region_id_ = -1;
      global_target_region_score_ =
          -std::numeric_limits<double>::infinity();
      global_target_region_stamp_ = ros::Time();
    }
    ROS_INFO("[EXPLORE_MODE] mode=%s reason=%s",
             explorationModeName(next).c_str(), reason.c_str());
  }

  void publishExplorationMode(const std::string& reason) {
    std_msgs::String message;
    message.data =
        "mode=" + explorationModeName(exploration_mode_) +
        " local_gain=" + fixedNumber(local_remaining_gain_) +
        " local_frontiers=" +
        std::to_string(local_effective_frontier_count_) +
        " local_candidates=" + std::to_string(local_valid_candidate_count_) +
        " target_region=" + std::to_string(global_target_region_id_) +
        " reason=" + reason;
    exploration_mode_publisher_.publish(message);
  }

  int evaluationRegion(const Evaluation& value) const {
    if (value.target_region_id > 0) return value.target_region_id;
    if (value.viewpoint_region_id > 0) return value.viewpoint_region_id;
    return 0;
  }

  int selectGlobalRegion(const std::vector<Evaluation>& values,
                         const ros::Time& now) {
    struct Aggregate {
      std::unordered_map<std::uint64_t, double> gain_by_frontier;
      double gain = 0.0;
      double distance = std::numeric_limits<double>::infinity();
      double revisit = std::numeric_limits<double>::infinity();
      double score = -std::numeric_limits<double>::infinity();
    };
    std::unordered_map<int, Aggregate> regions;
    for (const Evaluation& value : values) {
      const int region = evaluationRegion(value);
      Aggregate& aggregate = regions[region];
      const std::uint64_t frontier_key =
          value.frontier_id != 0U ? value.frontier_id : value.cluster_id;
      double& frontier_gain = aggregate.gain_by_frontier[frontier_key];
      frontier_gain = std::max(
          frontier_gain, std::max(0.0, value.goal_gain + value.path_gain));
      aggregate.distance = std::min(aggregate.distance, value.path_length);
      aggregate.revisit = std::min(
          aggregate.revisit,
          value.repeat_cost + value.recent_reverse_overlap);
    }
    double maximum_gain = 0.0;
    double maximum_distance = 0.0;
    double maximum_revisit = 0.0;
    for (auto& item : regions) {
      Aggregate& aggregate = item.second;
      for (const auto& frontier : aggregate.gain_by_frontier)
        aggregate.gain += frontier.second;
      if (!std::isfinite(aggregate.distance)) aggregate.distance = 0.0;
      if (!std::isfinite(aggregate.revisit)) aggregate.revisit = 0.0;
      maximum_gain = std::max(maximum_gain, aggregate.gain);
      maximum_distance = std::max(maximum_distance, aggregate.distance);
      maximum_revisit = std::max(maximum_revisit, aggregate.revisit);
    }
    int best_region = -1;
    double best_score = -std::numeric_limits<double>::infinity();
    for (auto& item : regions) {
      Aggregate& aggregate = item.second;
      const double normalized_gain =
          maximum_gain > 1e-6 ? aggregate.gain / maximum_gain : 0.0;
      const double normalized_distance = maximum_distance > 1e-6
                                             ? aggregate.distance /
                                                   maximum_distance
                                             : 0.0;
      const double normalized_revisit = maximum_revisit > 1e-6
                                            ? aggregate.revisit /
                                                  maximum_revisit
                                            : 0.0;
      aggregate.score =
          global_region_gain_weight_ * normalized_gain -
          global_region_distance_weight_ * normalized_distance -
          global_region_revisit_weight_ * normalized_revisit;
      if (best_region < 0 || aggregate.score > best_score) {
        best_region = item.first;
        best_score = aggregate.score;
      }
    }
    if (best_region < 0) return -1;

    const auto current = regions.find(global_target_region_id_);
    const bool current_available = current != regions.end();
    const bool hold_complete = global_target_region_stamp_.isZero() ||
        (now - global_target_region_stamp_).toSec() >=
            global_region_minimum_hold_time_;
    if (!current_available ||
        (best_region != global_target_region_id_ && hold_complete &&
         best_score > current->second.score + global_region_switch_margin_)) {
      const int previous_region = global_target_region_id_;
      global_target_region_id_ = best_region;
      global_target_region_score_ = best_score;
      global_target_region_stamp_ = now;
      if (previous_region > 0 && previous_region != best_region)
        hierarchy_mode_changed_ = true;
      ROS_INFO("[GLOBAL_RELOCATE] target_region=%d score=%.2f",
               global_target_region_id_, global_target_region_score_);
    } else if (current_available) {
      global_target_region_score_ = current->second.score;
    }
    return global_target_region_id_;
  }

  std::vector<Evaluation> hierarchicalCandidatePool(
      const std::vector<Evaluation>& values, const ros::Time& now) {
    hierarchy_mode_changed_ = false;
    const double local_limit =
        !hierarchy_initialized_
            ? local_horizon_radius_
            : exploration_mode_ == ExplorationMode::kLocalExplore
            ? local_horizon_exit_radius_
            : local_horizon_radius_;
    std::unordered_map<std::uint64_t, double> local_gain_by_frontier;
    std::vector<Evaluation> local_candidates;
    std::unordered_map<std::uint64_t, double>
        current_region_local_gain_by_frontier;
    std::vector<Evaluation> current_region_local_candidates;
    for (const Evaluation& value : values) {
      const double gain = std::max(0.0, value.goal_gain + value.path_gain);
      if (value.path_length > local_limit ||
          gain < minimum_total_information_gain_) {
        continue;
      }
      local_candidates.push_back(value);
      const std::uint64_t key =
          value.frontier_id != 0U ? value.frontier_id : value.cluster_id;
      double& frontier_gain = local_gain_by_frontier[key];
      frontier_gain = std::max(frontier_gain, gain);
      // A local horizon is geometric, while a doorway is a task boundary.
      // Before crossing from ROOT/COMMON into a ROOM, commit to useful work
      // that is still reachable inside the robot's current Region.  The
      // distance test above is the real Cost-aware A* path length, so this
      // preference cannot pull a point through a wall merely because it lies
      // inside an Euclidean 5 m circle.
      if (region_state_ ==
              competition_exploration::ExplorationRegionState::FREE_EXPLORE &&
          current_region_id_ > 0 &&
          value.viewpoint_region_id == current_region_id_ &&
          value.target_region_id == current_region_id_) {
        current_region_local_candidates.push_back(value);
        double& current_region_gain =
            current_region_local_gain_by_frontier[key];
        current_region_gain = std::max(current_region_gain, gain);
      }
    }
    double current_region_local_gain = 0.0;
    for (const auto& item : current_region_local_gain_by_frontier)
      current_region_local_gain += item.second;
    const bool current_region_local_task_valid =
        !current_region_local_candidates.empty() &&
        current_region_local_gain > local_min_gain_;
    if (current_region_local_task_valid) {
      local_candidates = current_region_local_candidates;
      local_gain_by_frontier = current_region_local_gain_by_frontier;
    }
    local_remaining_gain_ = 0.0;
    for (const auto& item : local_gain_by_frontier)
      local_remaining_gain_ += item.second;
    local_valid_candidate_count_ =
        static_cast<int>(local_candidates.size());
    local_effective_frontier_count_ =
        static_cast<int>(local_gain_by_frontier.size());
    const bool local_task_valid = !local_candidates.empty() &&
        local_effective_frontier_count_ > 0 &&
        local_remaining_gain_ > local_min_gain_;

    if (!hierarchy_initialized_) {
      hierarchy_initialized_ = true;
      if (!local_task_valid) {
        setExplorationMode(
            region_state_ ==
                    competition_exploration::ExplorationRegionState::ROOM_LOCKED
                ? ExplorationMode::kRoomInternalRelocate
                : ExplorationMode::kGlobalRelocate,
            now, "INITIAL_LOCAL_TASK_EMPTY");
      }
    } else if (exploration_mode_ == ExplorationMode::kLocalExplore) {
      local_enter_confirm_count_ = 0;
      if (local_task_valid) {
        local_exit_confirm_count_ = 0;
      } else if (local_candidates.empty()) {
        setExplorationMode(
            region_state_ ==
                    competition_exploration::ExplorationRegionState::ROOM_LOCKED
                ? ExplorationMode::kRoomInternalRelocate
                : ExplorationMode::kGlobalRelocate,
            now, "NO_LOCAL_REACHABLE_CANDIDATE");
      } else if (++local_exit_confirm_count_ >= local_exit_confirm_cycles_) {
        setExplorationMode(
            region_state_ ==
                    competition_exploration::ExplorationRegionState::ROOM_LOCKED
                ? ExplorationMode::kRoomInternalRelocate
                : ExplorationMode::kGlobalRelocate,
            now, "LOCAL_GAIN_EXHAUSTED");
      }
    } else if (local_task_valid) {
      local_exit_confirm_count_ = 0;
      if (++local_enter_confirm_count_ >= local_enter_confirm_cycles_) {
        setExplorationMode(ExplorationMode::kLocalExplore, now,
                           "LOCAL_TASK_CONFIRMED");
      }
    } else {
      local_enter_confirm_count_ = 0;
    }

    std::vector<Evaluation> pool;
    if (exploration_mode_ == ExplorationMode::kLocalExplore) {
      const double limit = local_horizon_exit_radius_;
      for (Evaluation value : values) {
        const double gain = std::max(0.0, value.goal_gain + value.path_gain);
        if (value.path_length > limit ||
            gain < minimum_total_information_gain_) {
          continue;
        }
        if (current_region_local_task_valid &&
            (value.viewpoint_region_id != current_region_id_ ||
             value.target_region_id != current_region_id_)) {
          continue;
        }
        value.utility = value.base_utility + value.heading_continuity_bonus -
                        value.reverse_direction_cost;
        pool.push_back(std::move(value));
      }
      publishExplorationMode(
          current_region_local_task_valid
              ? "LOCAL_CURRENT_REGION_COMMIT"
              : local_task_valid ? "LOCAL_TASK_VALID" : "LOCAL_EXIT_CONFIRM");
      return pool;
    }

    if (exploration_mode_ == ExplorationMode::kRoomInternalRelocate) {
      global_target_region_id_ = locked_region_id_;
      for (const Evaluation& value : values) {
        if (evaluationRegion(value) == locked_region_id_)
          pool.push_back(value);
      }
      publishExplorationMode("LOCAL_EXHAUSTED_ROOM_REMAINS");
      return pool;
    }

    const int target_region = selectGlobalRegion(values, now);
    for (const Evaluation& value : values) {
      if (evaluationRegion(value) == target_region) pool.push_back(value);
    }
    publishExplorationMode("LOCAL_EXHAUSTED");
    return pool;
  }

  static std::string topEvaluationSummary(
      const std::vector<Evaluation>& values, const std::size_t limit) {
    std::vector<const Evaluation*> ranked;
    ranked.reserve(values.size());
    for (const Evaluation& value : values) ranked.push_back(&value);
    std::sort(ranked.begin(), ranked.end(),
              [](const Evaluation* lhs, const Evaluation* rhs) {
                return lhs->utility > rhs->utility;
              });

    std::ostringstream summary;
    const std::size_t count = std::min(limit, ranked.size());
    for (std::size_t i = 0; i < count; ++i) {
      const Evaluation& value = *ranked[i];
      if (i > 0U) summary << " | ";
      summary << (i + 1U) << ":C" << value.cluster_id << "@("
              << fixedNumber(value.goal.pose.position.x) << ","
              << fixedNumber(value.goal.pose.position.y) << ")"
              << " U=" << fixedNumber(value.utility)
              << " G=" << fixedNumber(value.goal_gain)
              << " L=" << fixedNumber(value.path_length)
              << " O=" << fixedNumber(value.repeat_cost)
              << " R=" << fixedNumber(value.recent_reverse_overlap);
    }
    return summary.str();
  }

  HandoverClass classifyHandover(const Evaluation& candidate) const {
    if (candidate.initial_heading_change < smooth_heading_) {
      return HandoverClass::kSmooth;
    }
    if (candidate.initial_heading_change > disruptive_heading_) {
      return HandoverClass::kDisruptive;
    }
    return HandoverClass::kNormal;
  }

  static std::string handoverClassName(const HandoverClass type) {
    switch (type) {
      case HandoverClass::kSmooth:
        return "Smooth";
      case HandoverClass::kDisruptive:
        return "Disruptive";
      default:
        return "Normal";
    }
  }

  double handoverHoldTime(const HandoverClass type) const {
    if (type == HandoverClass::kSmooth) return smooth_hold_time_;
    if (type == HandoverClass::kDisruptive) return disruptive_hold_time_;
    return normal_hold_time_;
  }

  double strongHandoverHoldTime(const HandoverClass type) const {
    if (type == HandoverClass::kSmooth) return strong_smooth_hold_time_;
    if (type == HandoverClass::kDisruptive)
      return strong_disruptive_hold_time_;
    return strong_normal_hold_time_;
  }

  double handoverHeadingBonus(const HandoverClass type) const {
    if (type == HandoverClass::kSmooth) return smooth_heading_switch_bonus_;
    if (type == HandoverClass::kNormal) return normal_heading_switch_bonus_;
    return 0.0;
  }

  double handoverGoalChangeCostScale(const HandoverClass type) const {
    if (type == HandoverClass::kSmooth)
      return smooth_goal_change_cost_scale_;
    if (type == HandoverClass::kDisruptive)
      return disruptive_goal_change_cost_scale_;
    return normal_goal_change_cost_scale_;
  }

  double handoverMargin(const HandoverClass type,
                        const double fulfillment) const {
    if (type == HandoverClass::kSmooth)
      return std::max(0.0, smooth_switch_margin_ -
                               fulfillment_margin_discount_ * fulfillment);
    if (type == HandoverClass::kDisruptive)
      return disruptive_switch_margin_;
    return normal_switch_margin_;
  }

  int handoverEvidenceRequired(const HandoverClass type) const {
    if (type == HandoverClass::kSmooth) return smooth_evidence_required_;
    if (type == HandoverClass::kDisruptive)
      return disruptive_evidence_required_;
    return normal_evidence_required_;
  }

  bool matchesPendingGoalSwitch(const Evaluation& candidate) const {
    if (!pending_goal_switch_) return false;
    const double distance = pointDistance(candidate.goal.pose.position,
                                          pending_goal_switch_pose_.position);
    if (candidate.frontier_id != 0U &&
        candidate.frontier_id == pending_goal_switch_frontier_id_ &&
        distance <= challenger_family_match_distance_) {
      return true;
    }
    if (candidate.cluster_id != 0U &&
        candidate.cluster_id == pending_goal_switch_cluster_id_) {
      return true;
    }
    return distance <= goal_match_distance_;
  }

  const Evaluation* selectEvaluationLegacy(
      const std::vector<Evaluation>& values, const ros::Time& now) {
    const Evaluation* unconstrained_best = bestEvaluation(values);
    if (unconstrained_best == nullptr) return nullptr;
    if (!active_goal_) {
      resetPendingGoalSwitch();
      goal_switch_state_ = "首次目标";
      return unconstrained_best;
    }

    const Evaluation* current = nullptr;
    for (const Evaluation& value : values) {
      if (matchesActiveExact(value.goal.pose)) {
        current = &value;
        break;
      }
    }
    if (current == nullptr) {
      resetPendingGoalSwitch();
      goal_switch_state_ = hierarchy_mode_changed_
                               ? "Local/Global层级约束切换，立即选择"
                               : "当前目标失效，立即切换";
      // Safety invalidation bypasses the return cooldown: keeping an invalid
      // current route is worse than revisiting a recently abandoned target.
      return unconstrained_best;
    }

    const Evaluation* best = bestSwitchCandidate(values, now);
    if (best == nullptr || matchesActiveExact(best->goal.pose)) {
      resetPendingGoalSwitch();
      const double cooldown =
          abandonedGoalCooldownRemaining(*unconstrained_best, now);
      goal_switch_state_ = cooldown > 0.0
                               ? "挑战目标处于返回冷却，保持当前目标（剩余" +
                                     fixedNumber(cooldown, 1) + "s）"
                               : "当前目标仍为实时最优，保持";
      return current;
    }

    const double current_gain = current->goal_gain + current->path_gain;
    if (!active_goal_gain_ema_valid_) {
      active_goal_gain_ema_ = current_gain;
      active_goal_gain_ema_valid_ = true;
    } else {
      active_goal_gain_ema_ =
          gain_ema_alpha_ * current_gain +
          (1.0 - gain_ema_alpha_) * active_goal_gain_ema_;
    }
    double fulfillment = 0.0;
    if (active_goal_gain_ >= accepted_gain_minimum_) {
      fulfillment = std::max(
          0.0, std::min(1.0, 1.0 - active_goal_gain_ema_ /
                                     std::max(1e-6, active_goal_gain_)));
    }

    const double direct_goal_distance = pointDistance(
        best->goal.pose.position, active_goal_pose_.pose.position);
    if (direct_goal_distance <= same_goal_direct_radius_) {
      resetPendingGoalSwitch();
      goal_switch_state_ = "同一目标，保持（d=" +
                           fixedNumber(direct_goal_distance) + "m）";
      return current;
    }
    const HandoverClass handover = classifyHandover(*best);
    const double utility_improvement = best->utility - current->utility;
    const bool same_candidate_cluster =
        active_cluster_id_ != 0U && best->cluster_id == active_cluster_id_;
    // A cluster is an anti-jitter grouping, not a permanent veto.  Suppress
    // only small sample motion; a materially better Normal or Disruptive
    // point continues through the same evidence/cost policy as any challenger.
    if (same_candidate_cluster &&
        utility_improvement <= intra_cluster_switch_margin_) {
      resetPendingGoalSwitch();
      goal_switch_state_ =
          "同候选簇微调保持：效用提升=" +
          fixedNumber(utility_improvement) + "<=" +
          fixedNumber(intra_cluster_switch_margin_) + "（cluster=" +
          std::to_string(active_cluster_id_) + "）";
      return current;
    }

    const double backtrack_cost =
        recent_backtrack_cost_weight_ * best->recent_reverse_overlap;
    const double investment_cost = std::min(
        investment_cost_maximum_,
        investment_cost_weight_ * active_goal_invested_distance_);
    const double goal_change_distance = direct_goal_distance;
    const double goal_change_cost = std::min(
        goal_change_cost_maximum_,
        goal_change_cost_weight_ *
            std::max(0.0,
                     goal_change_distance - goal_change_free_distance_));
    // Every Evaluation has already passed footprint safety, information gain
    // and Cost-aware A* reachability. Reward a challenger whose initial path
    // tangent agrees with the robot's current body yaw, and explicitly reward
    // leaving a goal whose accepted information has already been fulfilled.
    const double heading_bonus = handoverHeadingBonus(handover);
    const double depleted_bonus =
        depleted_goal_bonus_maximum_ * fulfillment;
    const double advantage =
        utility_improvement + qualified_switch_bonus_ + heading_bonus +
        depleted_bonus - goal_change_cost - backtrack_cost - investment_cost;
    const double margin = handoverMargin(handover, fulfillment);
    const double elapsed = (now - active_goal_stamp_).toSec();
    const double nominal_hold_time = handoverHoldTime(handover);
    const int evidence_required = handoverEvidenceRequired(handover);

    if (matchesPendingGoalSwitch(*best)) {
      ++pending_goal_observations_;
    } else {
      pending_goal_switch_ = true;
      pending_goal_switch_pose_ = best->goal.pose;
      pending_goal_switch_frontier_id_ = best->frontier_id;
      pending_goal_switch_cluster_id_ = best->cluster_id;
      pending_goal_evidence_ = 0;
      pending_goal_observations_ = 1;
    }
    if (advantage > margin + evidence_strong_bonus_) {
      pending_goal_evidence_ += 2;
    } else if (advantage > margin) {
      ++pending_goal_evidence_;
    } else if (advantage <= margin - evidence_deadband_) {
      --pending_goal_evidence_;
    }
    pending_goal_evidence_ = std::max(
        0, std::min(evidence_maximum_, pending_goal_evidence_));

    const bool strong_switch =
        pending_goal_observations_ >= minimum_challenger_observations_ &&
        pending_goal_evidence_ >= evidence_required &&
        advantage > margin + strong_switch_excess_advantage_;
    const double hold_time = strong_switch
                                 ? strongHandoverHoldTime(handover)
                                 : nominal_hold_time;

    const std::string breakdown =
        handoverClassName(handover) + "，A=" + fixedNumber(advantage) +
        "/M=" + fixedNumber(margin) + "，E=" +
        std::to_string(pending_goal_evidence_) + "/" +
        std::to_string(evidence_required) + "，obs=" +
        std::to_string(pending_goal_observations_) +
        "，当前朝向到候选路径=" +
        fixedNumber(best->initial_heading_change * 180.0 / M_PI, 0) +
        "deg，奖励[合格/朝向/衰减]=" +
        fixedNumber(qualified_switch_bonus_) + "/" +
        fixedNumber(heading_bonus) + "/" + fixedNumber(depleted_bonus) +
        "，代价[跳变/回头/投入]=" +
        fixedNumber(goal_change_cost) + "/" + fixedNumber(backtrack_cost) +
        "/" + fixedNumber(investment_cost) + "，目标变化=" +
        fixedNumber(goal_change_distance) + "m，完成度=" +
        fixedNumber(fulfillment) + "，强优势=" +
        (strong_switch ? "是" : "否");
    if (elapsed < hold_time) {
      goal_switch_state_ =
          "动态保持 " + fixedNumber(elapsed, 1) + "/" +
          fixedNumber(hold_time, 1) + "s；" + breakdown;
      return current;
    }
    if (pending_goal_observations_ >= minimum_challenger_observations_ &&
        pending_goal_evidence_ >= evidence_required &&
        advantage > margin - evidence_deadband_) {
      const int evidence = pending_goal_evidence_;
      resetPendingGoalSwitch();
      goal_switch_state_ = "当前朝向约束切换（证据=" +
                           std::to_string(evidence) + "）；" + breakdown;
      return best;
    }
    goal_switch_state_ = advantage > margin - evidence_deadband_
                             ? "积累切换证据；" + breakdown
                             : "优势不足，保持；" + breakdown;
    return current;
  }

  const Evaluation* selectEvaluationRecedingHorizon(
      const std::vector<Evaluation>& values, const ros::Time& now) {
    last_commit_progress_ = 1.0;
    last_commitment_cost_ = 0.0;
    last_switch_advantage_ = 0.0;
    last_switch_margin_ = 0.0;

    const Evaluation* unconstrained_best = bestEvaluation(values);
    if (unconstrained_best == nullptr) return nullptr;
    if (!active_goal_) {
      resetPendingGoalSwitch();
      goal_switch_state_ = "滚动时域首次目标";
      return unconstrained_best;
    }

    // The active endpoint is persistent, but its remaining branch is always
    // replanned from the current robot pose by ensureActiveGoalEvaluation().
    // Therefore current->utility and challenger->utility are directly
    // comparable future utilities, not stale acceptance-time scores.
    const Evaluation* current = nullptr;
    for (const Evaluation& value : values) {
      if (matchesActiveExact(value.goal.pose)) {
        current = &value;
        break;
      }
    }
    if (current == nullptr) {
      resetPendingGoalSwitch();
      goal_switch_state_ = hierarchy_mode_changed_
                               ? "滚动时域层级切换：旧分支不再允许"
                               : "滚动时域旧分支失效：立即重选";
      return unconstrained_best;
    }

    const Evaluation* best = bestSwitchCandidate(values, now);
    if (best == nullptr || matchesActiveExact(best->goal.pose)) {
      resetPendingGoalSwitch();
      const double cooldown =
          abandonedGoalCooldownRemaining(*unconstrained_best, now);
      goal_switch_state_ = cooldown > 0.0
                               ? "滚动时域挑战分支处于返回冷却（" +
                                     fixedNumber(cooldown, 1) + "s）"
                               : "滚动时域当前剩余分支最优";
      return current;
    }

    const double current_gain = current->goal_gain + current->path_gain;
    if (!active_goal_gain_ema_valid_) {
      active_goal_gain_ema_ = current_gain;
      active_goal_gain_ema_valid_ = true;
    } else {
      active_goal_gain_ema_ =
          gain_ema_alpha_ * current_gain +
          (1.0 - gain_ema_alpha_) * active_goal_gain_ema_;
    }
    // Absolute low gain must also release a weak goal accepted with less than
    // accepted_gain_minimum_.  This prevents a low-value endpoint from being
    // protected merely because its original gain was small.
    const double fulfillment_reference =
        std::max(accepted_gain_minimum_, active_goal_gain_);
    const double fulfillment = std::max(
        0.0, std::min(1.0, 1.0 - active_goal_gain_ema_ /
                                   std::max(1e-6, fulfillment_reference)));

    const double challenger_gain = best->goal_gain + best->path_gain;
    if (depleted_goal_immediate_switch_ &&
        active_goal_gain_ema_ <= depleted_goal_gain_threshold_ &&
        challenger_gain >= depleted_challenger_gain_minimum_) {
      resetPendingGoalSwitch();
      last_commit_progress_ = 1.0;
      last_commitment_cost_ = 0.0;
      last_switch_advantage_ = best->utility - current->utility;
      last_switch_margin_ = 0.0;
      goal_switch_state_ =
          "当前目标收益耗尽，立即释放：Gcur=" +
          fixedNumber(active_goal_gain_ema_) + "<=" +
          fixedNumber(depleted_goal_gain_threshold_) +
          "，Gnew=" + fixedNumber(challenger_gain);
      return best;
    }

    const double direct_goal_distance = pointDistance(
        best->goal.pose.position, active_goal_pose_.pose.position);
    if (direct_goal_distance <= same_goal_direct_radius_) {
      resetPendingGoalSwitch();
      goal_switch_state_ = "同一滚动分支，保持导航端点（d=" +
                           fixedNumber(direct_goal_distance) + "m）";
      return current;
    }

    const HandoverClass handover = classifyHandover(*best);
    const double utility_improvement = best->utility - current->utility;
    const bool same_candidate_cluster =
        active_cluster_id_ != 0U && best->cluster_id == active_cluster_id_;
    if (same_candidate_cluster &&
        utility_improvement <= intra_cluster_switch_margin_) {
      resetPendingGoalSwitch();
      goal_switch_state_ =
          "同候选簇分支抖动，保持：dU=" +
          fixedNumber(utility_improvement) + "<=" +
          fixedNumber(intra_cluster_switch_margin_);
      return current;
    }

    const double backtrack_cost =
        recent_backtrack_cost_weight_ * best->recent_reverse_overlap;
    const double raw_goal_change_cost = std::min(
        goal_change_cost_maximum_,
        goal_change_cost_weight_ *
            std::max(0.0,
                     direct_goal_distance - goal_change_free_distance_));
    // Endpoint separation is not the same as a disruptive path change.  A
    // receding-horizon target can move far forward along the same tangent and
    // should pay only a small fraction of the Euclidean endpoint cost.  Large
    // heading changes retain most or all of the protection against jumping.
    const double goal_change_cost_scale =
        handoverGoalChangeCostScale(handover);
    const double goal_change_cost =
        raw_goal_change_cost * goal_change_cost_scale;
    const double heading_bonus = handoverHeadingBonus(handover);
    const double depleted_bonus =
        depleted_goal_bonus_maximum_ * fulfillment;
    const double margin = handoverMargin(handover, fulfillment);

    // Receding-horizon commitment is a decaying prefix cost.  Unlike the old
    // investment penalty, it becomes smaller after the robot executes the
    // committed prefix, so a long-running goal cannot become permanently
    // sticky.  Time releases the prefix as a fallback when the robot is
    // stationary or a local planner is slow to start.
    const double elapsed = std::max(0.0, (now - active_goal_stamp_).toSec());
    const double distance_progress = std::min(
        1.0, active_goal_invested_distance_ / commit_path_distance_);
    const double time_progress =
        std::min(1.0, elapsed / commit_maximum_time_);
    const double commit_progress =
        std::max(distance_progress, time_progress);
    const double advantage_before_commit =
        utility_improvement + qualified_switch_bonus_ + heading_bonus +
        depleted_bonus - goal_change_cost - backtrack_cost;
    const bool commitment_override =
        advantage_before_commit >
        margin + commitment_override_advantage_;
    const double commitment_cost =
        commitment_override
            ? 0.0
            : commitment_cost_maximum_ * (1.0 - commit_progress);
    const double advantage = advantage_before_commit - commitment_cost;

    last_commit_progress_ = commit_progress;
    last_commitment_cost_ = commitment_cost;
    last_switch_advantage_ = advantage;
    last_switch_margin_ = margin;

    if (matchesPendingGoalSwitch(*best)) {
      ++pending_goal_observations_;
    } else {
      pending_goal_switch_ = true;
      pending_goal_switch_pose_ = best->goal.pose;
      pending_goal_switch_frontier_id_ = best->frontier_id;
      pending_goal_switch_cluster_id_ = best->cluster_id;
      pending_goal_evidence_ = 0;
      pending_goal_observations_ = 1;
    }

    // Evidence means consecutive fresh branch comparisons.  No independent
    // multi-second hold remains: at 2 Hz Smooth/Normal switches need two
    // observations, while a reversal still needs the configured extra proof.
    if (advantage > margin) {
      ++pending_goal_evidence_;
    } else if (advantage < margin - evidence_deadband_) {
      pending_goal_evidence_ = 0;
    } else {
      pending_goal_evidence_ = std::max(0, pending_goal_evidence_ - 1);
    }
    pending_goal_evidence_ =
        std::min(evidence_maximum_, pending_goal_evidence_);
    const int evidence_required = handoverEvidenceRequired(handover);

    const std::string breakdown =
        "RH-" + handoverClassName(handover) +
        " A=" + fixedNumber(advantage) +
        "/M=" + fixedNumber(margin) +
        " E=" + std::to_string(pending_goal_evidence_) + "/" +
        std::to_string(evidence_required) +
        " obs=" + std::to_string(pending_goal_observations_) +
        " commit=" + fixedNumber(commit_progress) +
        "(" + fixedNumber(active_goal_invested_distance_) + "m/" +
        fixedNumber(elapsed, 1) + "s)" +
        " cost[commit/change/back]=" + fixedNumber(commitment_cost) + "/" +
        fixedNumber(goal_change_cost) + "(raw=" +
        fixedNumber(raw_goal_change_cost) + "x" +
        fixedNumber(goal_change_cost_scale) + ")/" +
        fixedNumber(backtrack_cost) +
        " bonus[qualified/heading/depleted]=" +
        fixedNumber(qualified_switch_bonus_) + "/" +
        fixedNumber(heading_bonus) + "/" + fixedNumber(depleted_bonus) +
        " override=" + (commitment_override ? "yes" : "no");

    if (pending_goal_observations_ >= minimum_challenger_observations_ &&
        pending_goal_evidence_ >= evidence_required && advantage > margin) {
      const int evidence = pending_goal_evidence_;
      resetPendingGoalSwitch();
      goal_switch_state_ = "滚动时域分支交接（证据=" +
                           std::to_string(evidence) + "）；" + breakdown;
      return best;
    }
    goal_switch_state_ = advantage > margin
                             ? "滚动时域等待连续确认；" + breakdown
                             : "滚动时域净优势不足；" + breakdown;
    return current;
  }

  const Evaluation* selectEvaluation(const std::vector<Evaluation>& values,
                                     const ros::Time& now) {
    if (receding_horizon_preemption_)
      return selectEvaluationRecedingHorizon(values, now);
    return selectEvaluationLegacy(values, now);
  }

  void publishVisualization(const std::vector<Evaluation>& all_values,
                            const std::vector<Evaluation>& eligible_values,
                            const Evaluation& selected,
                            const geometry_msgs::PoseStamped& robot) {
    visualization_msgs::MarkerArray output;
    visualization_msgs::Marker clear;
    clear.pose.orientation.w = 1.0;
    clear.action = visualization_msgs::Marker::DELETEALL;
    output.markers.push_back(clear);

    visualization_msgs::Marker horizon;
    horizon.header = selected.path.header;
    horizon.header.stamp = ros::Time::now();
    horizon.ns = "local_planning_horizon";
    horizon.id = 10;
    horizon.type = visualization_msgs::Marker::LINE_STRIP;
    horizon.action = visualization_msgs::Marker::ADD;
    horizon.pose.orientation.w = 1.0;
    horizon.scale.x = 0.05;
    horizon.color.r = 0.1f;
    horizon.color.g = 0.85f;
    horizon.color.b = 1.0f;
    horizon.color.a = 0.75f;
    const double horizon_radius =
        exploration_mode_ == ExplorationMode::kLocalExplore
            ? local_horizon_exit_radius_
            : local_horizon_radius_;
    for (int degree = 0; degree <= 360; degree += 5) {
      const double angle = degree * M_PI / 180.0;
      geometry_msgs::Point point;
      point.x = robot.pose.position.x + horizon_radius * std::cos(angle);
      point.y = robot.pose.position.y + horizon_radius * std::sin(angle);
      point.z = robot.pose.position.z + 0.05;
      horizon.points.push_back(point);
    }
    output.markers.push_back(std::move(horizon));

    visualization_msgs::Marker local_points;
    local_points.header = selected.path.header;
    local_points.header.stamp = ros::Time::now();
    local_points.ns = "local_nbv_candidates";
    local_points.id = 11;
    local_points.type = visualization_msgs::Marker::SPHERE_LIST;
    local_points.action = visualization_msgs::Marker::ADD;
    local_points.pose.orientation.w = 1.0;
    local_points.scale.x = 0.11;
    local_points.scale.y = 0.11;
    local_points.scale.z = 0.11;
    local_points.color.r = 0.0f;
    local_points.color.g = 0.9f;
    local_points.color.b = 1.0f;
    local_points.color.a = 0.9f;

    visualization_msgs::Marker global_points = local_points;
    global_points.ns = "global_nbv_candidates";
    global_points.id = 12;
    global_points.color.r = 0.75f;
    global_points.color.g = 0.25f;
    global_points.color.b = 1.0f;
    const double visualization_local_limit =
        exploration_mode_ == ExplorationMode::kLocalExplore
            ? local_horizon_exit_radius_
            : local_horizon_radius_;
    for (const Evaluation& value : all_values) {
      if (value.path_length <= visualization_local_limit)
        local_points.points.push_back(value.goal.pose.position);
      else
        global_points.points.push_back(value.goal.pose.position);
    }
    output.markers.push_back(std::move(local_points));
    output.markers.push_back(std::move(global_points));

    visualization_msgs::Marker candidates;
    candidates.header = selected.path.header;
    candidates.header.stamp = ros::Time::now();
    candidates.ns = "evaluated_nbv";
    candidates.id = 0;
    candidates.type = visualization_msgs::Marker::SPHERE_LIST;
    candidates.action = visualization_msgs::Marker::ADD;
    candidates.pose.orientation.w = 1.0;
    candidates.scale.x = 0.13;
    candidates.scale.y = 0.13;
    candidates.scale.z = 0.13;
    candidates.color.r = 1.0f;
    candidates.color.g = 0.55f;
    candidates.color.b = 0.05f;
    candidates.color.a = 0.9f;
    for (const Evaluation& value : eligible_values)
      candidates.points.push_back(value.goal.pose.position);
    output.markers.push_back(std::move(candidates));

    visualization_msgs::Marker selected_marker;
    selected_marker.header = selected.path.header;
    selected_marker.header.stamp = ros::Time::now();
    selected_marker.ns = "selected_nbv";
    selected_marker.id = 3;
    selected_marker.type = visualization_msgs::Marker::SPHERE;
    selected_marker.action = visualization_msgs::Marker::ADD;
    selected_marker.pose = selected.goal.pose;
    selected_marker.pose.position.z += 0.15;
    selected_marker.scale.x = 0.30;
    selected_marker.scale.y = 0.30;
    selected_marker.scale.z = 0.30;
    selected_marker.color.r = 1.0f;
    selected_marker.color.g = 0.9f;
    selected_marker.color.b = 0.0f;
    selected_marker.color.a = 1.0f;
    output.markers.push_back(std::move(selected_marker));

    const Evaluation* raw_best = bestEvaluation(eligible_values);
    if (raw_best != nullptr &&
        pointDistance(raw_best->goal.pose.position,
                      selected.goal.pose.position) > 0.05) {
      visualization_msgs::Marker raw_marker;
      raw_marker.header = selected.path.header;
      raw_marker.header.stamp = ros::Time::now();
      raw_marker.ns = "raw_best_nbv";
      raw_marker.id = 4;
      raw_marker.type = visualization_msgs::Marker::SPHERE;
      raw_marker.action = visualization_msgs::Marker::ADD;
      raw_marker.pose = raw_best->goal.pose;
      raw_marker.pose.position.z += 0.12;
      raw_marker.scale.x = 0.22;
      raw_marker.scale.y = 0.22;
      raw_marker.scale.z = 0.22;
      raw_marker.color.r = 0.0f;
      raw_marker.color.g = 0.85f;
      raw_marker.color.b = 1.0f;
      raw_marker.color.a = 1.0f;
      output.markers.push_back(std::move(raw_marker));

      visualization_msgs::Marker raw_text;
      raw_text.header = selected.path.header;
      raw_text.header.stamp = ros::Time::now();
      raw_text.ns = "raw_best_nbv_score";
      raw_text.id = 5;
      raw_text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      raw_text.action = visualization_msgs::Marker::ADD;
      raw_text.pose = raw_best->goal.pose;
      raw_text.pose.position.z += 0.30;
      raw_text.scale.z = 0.16;
      raw_text.color.r = 0.0f;
      raw_text.color.g = 0.85f;
      raw_text.color.b = 1.0f;
      raw_text.color.a = 1.0f;
      raw_text.text = "RAW U=" + fixedNumber(raw_best->utility) +
                      " G=" + fixedNumber(raw_best->goal_gain) +
                      " L=" + fixedNumber(raw_best->path_length);
      output.markers.push_back(std::move(raw_text));
    }

    visualization_msgs::Marker path;
    path.header = selected.path.header;
    path.header.stamp = ros::Time::now();
    path.ns = "best_information_path";
    path.id = 1;
    path.type = visualization_msgs::Marker::LINE_STRIP;
    path.action = visualization_msgs::Marker::ADD;
    path.pose.orientation.w = 1.0;
    path.scale.x = 0.07;
    path.color.r = 0.1f;
    path.color.g = 1.0f;
    path.color.b = 0.2f;
    path.color.a = 1.0f;
    for (const auto& pose : selected.path.poses)
      path.points.push_back(pose.pose.position);
    output.markers.push_back(std::move(path));

    visualization_msgs::Marker text;
    text.header = selected.path.header;
    text.header.stamp = ros::Time::now();
    text.ns = "best_information_path_score";
    text.id = 2;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::Marker::ADD;
    text.pose = selected.goal.pose;
    const double quaternion_norm =
        std::sqrt(text.pose.orientation.x * text.pose.orientation.x +
                  text.pose.orientation.y * text.pose.orientation.y +
                  text.pose.orientation.z * text.pose.orientation.z +
                  text.pose.orientation.w * text.pose.orientation.w);
    if (quaternion_norm < 1e-6) {
      text.pose.orientation.x = 0.0;
      text.pose.orientation.y = 0.0;
      text.pose.orientation.z = 0.0;
      text.pose.orientation.w = 1.0;
    }
    text.pose.position.z += 0.35;
    text.scale.z = 0.22;
    text.color.r = 0.1f;
    text.color.g = 1.0f;
    text.color.b = 0.2f;
    text.color.a = 1.0f;
    text.text = explorationModeName(exploration_mode_) +
                " R" + std::to_string(global_target_region_id_) +
                "\nNBV U=" + std::to_string(selected.utility).substr(0, 5) +
                "\nG=" +
                std::to_string(selected.goal_gain).substr(0, 4) + " P=" +
                std::to_string(selected.path_gain).substr(0, 4) + " L=" +
                std::to_string(selected.path_length).substr(0, 4) + " C=" +
                std::to_string(selected.clearance_cost).substr(0, 4) +
                " H=" + std::to_string(selected.repeat_cost).substr(0, 4) +
                "\nBack=" +
                std::to_string(selected.recent_reverse_overlap).substr(0, 4) +
                "m Turn0=" +
                std::to_string(selected.initial_heading_change * 180.0 /
                               M_PI).substr(0, 4) +
                "deg H+=" +
                std::to_string(selected.heading_continuity_bonus).substr(0, 4) +
                " Rev-=" +
                std::to_string(selected.reverse_direction_cost).substr(0, 4);
    if (receding_horizon_preemption_) {
      text.text += "\nRH commit=" + fixedNumber(last_commit_progress_) +
                   " C=" + fixedNumber(last_commitment_cost_) +
                   " A/M=" + fixedNumber(last_switch_advantage_) + "/" +
                   fixedNumber(last_switch_margin_);
    }
    output.markers.push_back(std::move(text));
    marker_publisher_.publish(output);
    path_publisher_.publish(selected.path);
  }

  void publishStatus(const std::string& text) {
    std_msgs::String message;
    message.data = text;
    status_publisher_.publish(message);
  }

  void cancelNbvProposal() {
    goal_cancel_publisher_.publish(std_msgs::Empty());
  }

  void publishActiveProposal(const ros::Time& now) {
    if (!publish_goals_ || !active_goal_) return;
    active_goal_pose_.header.stamp = now;
    competition_exploration::GoalProposal proposal;
    proposal.header.stamp = now;
    proposal.header.frame_id = active_goal_pose_.header.frame_id;
    proposal.task_epoch = constraint_epoch_;
    proposal.floor_id = active_floor_;
    proposal.region_id = active_target_region_id_;
    proposal.goal_id = active_goal_id_;
    proposal.source = "NBV";
    proposal.goal = active_goal_pose_;
    goal_publisher_.publish(proposal);
  }

  void publishNextProposal(const std::vector<Evaluation>& evaluations,
                           const ros::Time& now) {
    if (!publish_goals_ || !active_goal_) return;
    const Evaluation* successor = nullptr;
    for (const Evaluation& value : evaluations) {
      if (matchesActive(value.goal.pose)) continue;
      if (abandonedGoalCooldownRemaining(value, now) > 0.0) continue;
      if (successor == nullptr || value.utility > successor->utility)
        successor = &value;
    }
    if (successor == nullptr) return;
    if (!next_goal_candidate_valid_ ||
        pointDistance(next_goal_candidate_pose_.pose.position,
                      successor->goal.pose.position) > 0.05) {
      next_goal_candidate_pose_ = successor->goal;
      next_goal_candidate_id_ = ++next_goal_id_;
      next_goal_candidate_valid_ = true;
    }
    competition_exploration::GoalProposal proposal;
    proposal.header.stamp = now;
    proposal.header.frame_id = successor->goal.header.frame_id;
    proposal.task_epoch = constraint_epoch_;
    proposal.floor_id = active_floor_;
    proposal.region_id = successor->target_region_id;
    proposal.goal_id = next_goal_candidate_id_;
    proposal.source = "NBV_NEXT";
    proposal.goal = successor->goal;
    proposal.goal.header.stamp = now;
    next_goal_publisher_.publish(proposal);
  }

  void clearStaleOutputs(const std::string& frame_id) {
    visualization_msgs::MarkerArray markers;
    visualization_msgs::Marker clear;
    clear.pose.orientation.w = 1.0;
    clear.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear);
    marker_publisher_.publish(markers);

    nav_msgs::Path empty_path;
    empty_path.header.stamp = ros::Time::now();
    empty_path.header.frame_id = frame_id;
    path_publisher_.publish(empty_path);

    if (!outputs_cleared_) cancelNbvProposal();
    active_goal_ = false;
    active_goal_gain_ema_valid_ = false;
    active_goal_invested_distance_ = 0.0;
    next_goal_candidate_valid_ = false;
    active_goal_invalid_cycles_ = 0;
    resetHierarchyState();
    resetPendingGoalSwitch();
    outputs_cleared_ = true;
  }

  void handleNoCandidate(const std::string& frame_id,
                         const std::string& reason) {
    ++empty_candidate_cycles_;
    if (empty_candidate_cycles_ >= empty_candidate_confirm_cycles_) {
      clearStaleOutputs(frame_id);
      publishStatus(reason +
                    "；已清除候选预览，已接受全局路径和SCAN轨迹保持不变");
    } else {
      publishStatus(reason + "（确认 " +
                    std::to_string(empty_candidate_cycles_) + "/" +
                    std::to_string(empty_candidate_confirm_cycles_) + "）");
    }
  }

  void candidateCallback(
      const competition_exploration::ViewpointCandidateArray::ConstPtr& message) {
    if (message != nullptr) candidates_ = message;
  }

  void regionStateCallback(
      const competition_exploration::ExplorationRegionState::ConstPtr& message) {
    if (message == nullptr) return;
    const bool epoch_changed =
        region_state_received_ && constraint_epoch_ != message->constraint_epoch;
    const bool active_incompatible =
        active_goal_ &&
        (message->state ==
             competition_exploration::ExplorationRegionState::TOPOLOGY_HOLD ||
         (message->state ==
              competition_exploration::ExplorationRegionState::ROOM_LOCKED &&
          (active_viewpoint_region_id_ != message->locked_region_id ||
           active_target_region_id_ != message->locked_region_id)));
    region_state_ = message->state;
    constraint_epoch_ = message->constraint_epoch;
    locked_region_id_ = message->locked_region_id;
    current_region_id_ = message->current_region_id;
    region_state_floor_ = message->floor_id;
    region_state_received_ = true;
    if (!epoch_changed && !active_incompatible) return;

    // Region transitions are hard exploration constraints. Do not let an
    // active goal or cached path from the previous epoch survive into a room
    // lock (or out of a completed room).
    candidates_.reset();
    evaluation_cache_.clear();
    abandoned_goals_[static_cast<std::size_t>(active_floor_)].clear();
    evaluation_cursor_ = 0U;
    active_goal_ = false;
    active_goal_gain_ema_valid_ = false;
    active_goal_invested_distance_ = 0.0;
    investment_pose_valid_ = false;
    next_goal_candidate_valid_ = false;
    active_goal_invalid_cycles_ = 0;
    resetHierarchyState();
    resetPendingGoalSwitch();
    cancelNbvProposal();
    publishStatus("区域探索约束已切换：epoch=" +
                  std::to_string(constraint_epoch_));
  }

  bool candidateAllowedByRegion(
      const competition_exploration::ViewpointCandidate& candidate) const {
    if (!region_state_received_) return true;
    if (region_state_floor_ != active_floor_) return false;
    if (region_state_ ==
        competition_exploration::ExplorationRegionState::TOPOLOGY_HOLD) {
      return false;
    }
    if (region_state_ ==
        competition_exploration::ExplorationRegionState::ROOM_LOCKED) {
      return candidate.viewpoint_region_id == locked_region_id_ &&
             candidate.target_region_id == locked_region_id_;
    }
    return true;
  }

  void publishRegionStats(const ros::Time& now,
                          const std::size_t evaluated,
                          const std::size_t feasible) {
    competition_exploration::RegionExplorationStats message;
    message.header.stamp = now;
    if (candidates_ != nullptr)
      message.header.frame_id = candidates_->header.frame_id;
    message.constraint_epoch = constraint_epoch_;
    message.floor_id = active_floor_;
    message.region_id =
        region_state_ ==
                competition_exploration::ExplorationRegionState::ROOM_LOCKED
            ? locked_region_id_
            : -1;
    message.evaluated_candidate_count =
        static_cast<std::uint32_t>(evaluated);
    message.feasible_candidate_count =
        static_cast<std::uint32_t>(feasible);
    region_stats_publisher_.publish(message);
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr) return;
    const int next_floor = std::max(0, std::min(2, message->data));
    if (next_floor == active_floor_) return;
    active_floor_ = next_floor;
    candidates_.reset();
    evaluation_cache_.clear();
    abandoned_goals_[static_cast<std::size_t>(active_floor_)].clear();
    evaluation_cursor_ = 0U;
    active_goal_ = false;
    active_goal_gain_ema_valid_ = false;
    active_goal_invested_distance_ = 0.0;
    investment_pose_valid_ = false;
    next_goal_candidate_valid_ = false;
    active_goal_invalid_cycles_ = 0;
    resetHierarchyState();
    resetPendingGoalSwitch();
    empty_candidate_cycles_ = 0;
    outputs_cleared_ = false;
    cancelNbvProposal();
    nav_msgs::Path empty;
    empty.header.stamp = ros::Time::now();
    path_publisher_.publish(empty);
  }

  bool ensureActiveGoalEvaluation(
      const nav_msgs::OccupancyGrid& map,
      const nav_msgs::OccupancyGrid& costmap,
      const geometry_msgs::PoseStamped& robot,
      std::vector<Evaluation>* evaluations) {
    if (!active_goal_ || evaluations == nullptr) return false;
    // The selected target is persistent state, not a disposable sample from
    // the latest NBV candidate set. Always re-evaluate its exact pose; the
    // broad goal_match_distance is only used to identify the same cluster.
    Evaluation active;
    // Information naturally decreases while the robot successfully observes
    // the active direction. Keep that real (possibly low) utility in the
    // preemption comparison. Only a failed safe global plan invalidates the
    // active goal immediately.
    if (!evaluate(map, costmap, robot, active_goal_pose_.pose,
                  active_frontier_anchor_, active_frontier_normal_, &active,
                  true))
      return false;
    active.frontier_id = active_frontier_id_;
    active.cluster_id = active_cluster_id_;
    active.viewpoint_region_id = active_viewpoint_region_id_;
    active.target_region_id = active_target_region_id_;
    const auto existing = std::find_if(
        evaluations->begin(), evaluations->end(),
        [this](const Evaluation& value) {
          return matchesActiveExact(value.goal.pose);
        });
    if (existing == evaluations->end())
      evaluations->push_back(std::move(active));
    else
      *existing = std::move(active);
    return true;
  }

  void timerCallback(const ros::TimerEvent&) {
    if (!enabled_) return;
    const std::size_t floor = static_cast<std::size_t>(active_floor_);
    if (maps_[floor] == nullptr || costmaps_[floor] == nullptr) {
      cancelNbvProposal();
      publishStatus("等待当前楼层地图和代价地图");
      return;
    }
    const nav_msgs::OccupancyGrid& map = *maps_[floor];
    const nav_msgs::OccupancyGrid& costmap = *costmaps_[floor];
    if (map.data.empty() || costmap.data.empty() ||
        map.header.frame_id.empty() ||
        costmap.header.frame_id != map.header.frame_id) {
      cancelNbvProposal();
      publishStatus("路径收益输入地图为空或 frame 不一致");
      return;
    }
    if (!plan_client_.exists()) {
      cancelNbvProposal();
      ROS_WARN_THROTTLE(2.0, "等待 Cost-aware A* 服务：%s",
                        plan_service_.c_str());
      return;
    }
    geometry_msgs::PoseStamped robot;
    if (!currentPose(map.header.frame_id, &robot)) {
      cancelNbvProposal();
      publishStatus("等待当前地图到机器人 TF；已撤销 NBV 提案");
      return;
    }
    updateHistory(map, robot.pose.position);
    updateRecentTrace(robot.pose.position);
    updateGoalInvestment(robot.pose.position);
    publishHistory(map);
    const ros::Time now = ros::Time::now();
    if (region_state_received_ &&
        (region_state_floor_ != active_floor_ ||
         region_state_ ==
             competition_exploration::ExplorationRegionState::TOPOLOGY_HOLD)) {
      publishRegionStats(now, 0U, 0U);
      clearStaleOutputs(map.header.frame_id);
      publishStatus("区域探索状态暂停NBV目标生成");
      return;
    }
    if ((!map.header.stamp.isZero() &&
         (now - map.header.stamp).toSec() > map_maximum_age_) ||
        (!costmap.header.stamp.isZero() &&
         (now - costmap.header.stamp).toSec() > map_maximum_age_)) {
      clearStaleOutputs(map.header.frame_id);
      publishStatus("路径收益输入地图已过期，已撤销 NBV 提案");
      return;
    }
    pruneCompletedGoals(now);
    pruneAbandonedGoals(now);
    bool reached_active_goal = false;
    if (active_goal_ &&
        pointDistance(robot.pose.position, active_goal_pose_.pose.position) <=
            goal_reached_distance_) {
      rememberCompletedGoal(active_goal_pose_, now);
      active_goal_complete_publisher_.publish(std_msgs::Empty());
      active_goal_ = false;
      active_goal_gain_ema_valid_ = false;
      active_goal_invested_distance_ = 0.0;
      active_goal_invalid_cycles_ = 0;
      resetPendingGoalSwitch();
      reached_active_goal = true;
    }
    if (candidates_ == nullptr || candidates_->candidates.empty()) {
      if (active_goal_) {
        std::vector<Evaluation> active_evaluations;
        const bool active_valid = ensureActiveGoalEvaluation(
            map, costmap, robot, &active_evaluations);
        if (active_valid) {
          if (active_evaluations.empty()) {
            active_goal_ = false;
            active_goal_gain_ema_valid_ = false;
            active_goal_invested_distance_ = 0.0;
            active_goal_invalid_cycles_ = 0;
            resetPendingGoalSwitch();
          } else {
            active_goal_invalid_cycles_ = 0;
            empty_candidate_cycles_ = 0;
            outputs_cleared_ = false;
            publishVisualization(active_evaluations, active_evaluations,
                                 active_evaluations.front(), robot);
            publishActiveProposal(now);
            publishStatus(
                "NBV候选短时为空，已独立验证并保持当前目标");
            return;
          }
        }
        if (active_goal_) {
          ++active_goal_invalid_cycles_;
          if (active_goal_invalid_cycles_ <
              active_goal_invalid_confirm_cycles_) {
            publishStatus("当前目标暂时无法重评，继续保持（确认 " +
                          std::to_string(active_goal_invalid_cycles_) + "/" +
                          std::to_string(active_goal_invalid_confirm_cycles_) +
                          "）");
            return;
          }
          active_goal_complete_publisher_.publish(std_msgs::Empty());
          active_goal_ = false;
          active_goal_gain_ema_valid_ = false;
          active_goal_invested_distance_ = 0.0;
          active_goal_invalid_cycles_ = 0;
          resetPendingGoalSwitch();
        }
      }
      publishRegionStats(now, 0U, 0U);
      handleNoCandidate(map.header.frame_id, "当前没有有效 NBV 候选点");
      return;
    }
    if (region_state_received_ &&
        (candidates_->constraint_epoch != constraint_epoch_ ||
         candidates_->floor_id != active_floor_)) {
      publishRegionStats(now, 0U, 0U);
      handleNoCandidate(map.header.frame_id,
                        "等待当前 Region/Epoch 的候选点");
      return;
    }
    if (!candidates_->header.stamp.isZero() &&
        (now - candidates_->header.stamp).toSec() > candidate_maximum_age_) {
      publishRegionStats(now, 0U, 0U);
      handleNoCandidate(map.header.frame_id, "NBV 候选已过期");
      return;
    }
    if (candidates_->header.frame_id != map.header.frame_id) {
      publishRegionStats(now, 0U, 0U);
      handleNoCandidate(map.header.frame_id,
                        "NBV 候选点与地图 frame 不一致");
      return;
    }

    struct Preliminary {
      geometry_msgs::Pose pose;
      geometry_msgs::Point frontier_anchor;
      geometry_msgs::Vector3 frontier_normal;
      std::uint64_t frontier_id = 0;
      std::uint64_t cluster_id = 0;
      int viewpoint_region_id = -1;
      int target_region_id = -1;
      std::string key;
      double score = 0.0;
    };
    std::vector<Preliminary> ranked;
    ranked.reserve(candidates_->candidates.size());
    const double robot_yaw = tf2::getYaw(robot.pose.orientation);
    for (const auto& candidate : candidates_->candidates) {
      if (!candidateAllowedByRegion(candidate)) continue;
      const geometry_msgs::Pose& pose = candidate.pose;
      const double distance = pointDistance(robot.pose.position, pose.position);
      if (distance < minimum_candidate_robot_distance_ ||
          completedGoalNearby(pose.position)) {
        continue;
      }
      const double yaw = std::atan2(pose.position.y - robot.pose.position.y,
                                    pose.position.x - robot.pose.position.x);
      const double heading = std::abs(wrapAngle(yaw - robot_yaw));
      double score = goal_gain_weight_ * localUnknownArea(map, pose.position) -
                     path_length_weight_ * distance -
                     turning_weight_ * heading;
      const std::string key = candidateKey(candidate.cluster_id,
                                            pose.position);
      ranked.push_back({pose, candidate.frontier_anchor,
                        candidate.frontier_normal, candidate.frontier_id,
                        candidate.cluster_id, candidate.viewpoint_region_id,
                        candidate.target_region_id, key, score});
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const Preliminary& left, const Preliminary& right) {
                return left.score > right.score;
              });

    std::unordered_set<std::string> current_keys;
    for (const Preliminary& candidate : ranked)
      current_keys.insert(candidate.key);
    for (auto iterator = evaluation_cache_.begin();
         iterator != evaluation_cache_.end();) {
      if (current_keys.count(iterator->first) == 0U ||
          (now - iterator->second.stamp).toSec() >
              evaluation_cache_maximum_age_) {
        iterator = evaluation_cache_.erase(iterator);
      } else {
        ++iterator;
      }
    }

    // There is no permanent Top-K candidate cap. Split the fixed synchronous
    // planner budget between unseen samples and stale high-value challenger
    // refreshes. This keeps callback latency bounded while the dense set still
    // rotates to full coverage.
    std::size_t uncached_count = 0U;
    std::size_t stale_cache_count = 0U;
    for (const Preliminary& candidate : ranked) {
      const auto cached = evaluation_cache_.find(candidate.key);
      if (cached == evaluation_cache_.end()) {
        ++uncached_count;
      } else if (!matchesActiveExact(candidate.pose) &&
                 (now - cached->second.stamp).toSec() >
                     challenger_evaluation_maximum_age_) {
        ++stale_cache_count;
      }
    }
    const std::size_t total_planner_budget =
        static_cast<std::size_t>(planner_evaluations_per_cycle_);
    std::size_t refresh_budget = std::min(
        {static_cast<std::size_t>(challenger_refreshes_per_cycle_),
         stale_cache_count, total_planner_budget});
    std::size_t new_evaluation_budget =
        std::min(uncached_count, total_planner_budget - refresh_budget);
    if (uncached_count > 0U && new_evaluation_budget == 0U) {
      new_evaluation_budget = 1U;
      if (refresh_budget > 0U) --refresh_budget;
    }
    std::size_t planned_this_cycle = 0U;
    if (!ranked.empty()) {
      evaluation_cursor_ %= ranked.size();
      std::size_t inspected = 0U;
      while (inspected < ranked.size() &&
             planned_this_cycle < new_evaluation_budget) {
        const std::size_t index = (evaluation_cursor_ + inspected) % ranked.size();
        const Preliminary& candidate = ranked[index];
        const auto cached = evaluation_cache_.find(candidate.key);
        if (cached == evaluation_cache_.end()) {
          Evaluation value;
          if (evaluate(map, costmap, robot, candidate.pose,
                       candidate.frontier_anchor, candidate.frontier_normal,
                       &value)) {
            value.frontier_id = candidate.frontier_id;
            value.cluster_id = candidate.cluster_id;
            value.viewpoint_region_id = candidate.viewpoint_region_id;
            value.target_region_id = candidate.target_region_id;
            evaluation_cache_[candidate.key] = {std::move(value), now};
          }
          ++planned_this_cycle;
        }
        ++inspected;
      }
      evaluation_cursor_ =
          (evaluation_cursor_ + std::max<std::size_t>(1U, inspected)) %
          ranked.size();
    }

    // The long-lived cache is only a preselector. A cached utility contains
    // path length, turn, repeat and reverse-overlap measured from an old robot
    // pose; comparing it directly with the live active goal creates A<->B
    // ping-pong. Iteratively refresh the strongest stale challengers and write
    // the result back to the cache. Failed refreshes are removed immediately.
    std::size_t refreshed_challengers = 0U;
    std::unordered_set<std::string> refresh_attempts;
    while (refreshed_challengers < refresh_budget) {
      const Preliminary* stale_best = nullptr;
      double stale_best_priority = -std::numeric_limits<double>::infinity();
      for (const Preliminary& candidate : ranked) {
        const auto cached = evaluation_cache_.find(candidate.key);
        if (cached == evaluation_cache_.end() ||
            refresh_attempts.count(candidate.key) > 0U ||
            matchesActiveExact(candidate.pose) ||
            (now - cached->second.stamp).toSec() <=
                challenger_evaluation_maximum_age_) {
          continue;
        }
        const double refresh_priority =
            std::max(cached->second.value.utility, candidate.score);
        if (stale_best == nullptr ||
            refresh_priority > stale_best_priority) {
          stale_best = &candidate;
          stale_best_priority = refresh_priority;
        }
      }
      if (stale_best == nullptr) break;
      refresh_attempts.insert(stale_best->key);
      Evaluation refreshed;
      if (evaluate(map, costmap, robot, stale_best->pose,
                   stale_best->frontier_anchor,
                   stale_best->frontier_normal, &refreshed)) {
        refreshed.frontier_id = stale_best->frontier_id;
        refreshed.cluster_id = stale_best->cluster_id;
        refreshed.viewpoint_region_id = stale_best->viewpoint_region_id;
        refreshed.target_region_id = stale_best->target_region_id;
        evaluation_cache_[stale_best->key] = {std::move(refreshed), now};
      } else {
        evaluation_cache_.erase(stale_best->key);
      }
      ++refreshed_challengers;
    }

    // Only evaluations calculated from the current robot/history window may
    // enter goal preemption. Older cache entries remain useful for deciding
    // which challenger to refresh next, but can never accumulate evidence or
    // replace the active goal directly.
    std::vector<Evaluation> evaluations;
    evaluations.reserve(evaluation_cache_.size() + 1U);
    for (const Preliminary& candidate : ranked) {
      const auto cached = evaluation_cache_.find(candidate.key);
      if (cached != evaluation_cache_.end() &&
          (now - cached->second.stamp).toSec() <=
              challenger_evaluation_maximum_age_) {
        evaluations.push_back(cached->second.value);
      }
    }

    if (active_goal_) {
      if (ensureActiveGoalEvaluation(map, costmap, robot, &evaluations)) {
        active_goal_invalid_cycles_ = 0;
      } else {
        ++active_goal_invalid_cycles_;
        if (active_goal_invalid_cycles_ <
            active_goal_invalid_confirm_cycles_) {
          publishStatus("当前目标短时不在有效候选中，继续保持（确认 " +
                        std::to_string(active_goal_invalid_cycles_) + "/" +
                        std::to_string(active_goal_invalid_confirm_cycles_) +
                        "）");
          return;
        }
        active_goal_complete_publisher_.publish(std_msgs::Empty());
        active_goal_ = false;
        active_goal_gain_ema_valid_ = false;
        active_goal_invested_distance_ = 0.0;
        active_goal_invalid_cycles_ = 0;
        resetPendingGoalSwitch();
      }
    }

    const Evaluation* raw_best_now = bestEvaluation(evaluations);
    publishRegionStats(now, ranked.size(), evaluations.size());
    std::vector<Evaluation> candidate_pool =
        hierarchicalCandidatePool(evaluations, now);
    const Evaluation* selected = selectEvaluation(candidate_pool, now);
    if (selected == nullptr) {
      handleNoCandidate(
          map.header.frame_id,
          "层次探索候选池暂时为空（模式=" +
              explorationModeName(exploration_mode_) + "，已评价 " +
              std::to_string(evaluation_cache_.size()) + "/" +
              std::to_string(ranked.size()) + "，继续轮转）");
      return;
    }

    empty_candidate_cycles_ = 0;
    outputs_cleared_ = false;

    // selectEvaluation() applies the current-yaw switching policy. Only its
    // exact active-goal re-evaluation means "keep" here; nearby but distinct
    // viewpoints may still be approved after the normal evidence checks.
    const bool changed =
        !active_goal_ || !matchesActiveExact(selected->goal.pose);
    if (changed) {
      if (active_goal_) {
        rememberAbandonedGoal(active_goal_pose_, active_cluster_id_, now);
      }
      active_goal_ = true;
      active_goal_pose_ = selected->goal;
      active_goal_id_ = ++next_goal_id_;
      active_frontier_id_ = selected->frontier_id;
      active_cluster_id_ = selected->cluster_id;
      active_viewpoint_region_id_ = selected->viewpoint_region_id;
      active_target_region_id_ = selected->target_region_id;
      active_frontier_anchor_ = selected->frontier_anchor;
      active_frontier_normal_ = selected->frontier_normal;
      active_goal_stamp_ = now;
      active_goal_gain_ = selected->goal_gain + selected->path_gain;
      active_goal_gain_ema_ = active_goal_gain_;
      active_goal_gain_ema_valid_ = true;
      active_goal_utility_ = selected->utility;
      active_goal_invested_distance_ = 0.0;
      investment_pose_ = robot.pose.position;
      investment_pose_valid_ = true;
      active_goal_invalid_cycles_ = 0;
      resetPendingGoalSwitch();
    }
    // Refresh the proposal heartbeat without causing a final navigation
    // replan. The dispatcher suppresses identical goals and expires this
    // source if the evaluator stops or its input becomes stale.
    publishActiveProposal(now);
    publishNextProposal(candidate_pool, now);
    publishVisualization(evaluations, candidate_pool, *selected, robot);
    publishStatus("探索模式=" + explorationModeName(exploration_mode_) +
                  "，Local[候选/前沿/收益]=" +
                  std::to_string(local_valid_candidate_count_) + "/" +
                  std::to_string(local_effective_frontier_count_) + "/" +
                  fixedNumber(local_remaining_gain_) +
                  "，GlobalRegion=" +
                  std::to_string(global_target_region_id_) +
                  "，最佳路径收益=" + std::to_string(selected->utility) +
                  "，切换状态=" + goal_switch_state_ +
                  "，接受/实时效用=" +
                  fixedNumber(active_goal_utility_) + "/" +
                  fixedNumber(selected->utility) +
                  "，已投入=" +
                  fixedNumber(active_goal_invested_distance_) + "m" +
                  "，终点增益=" + std::to_string(selected->goal_gain) +
                  "m^2，沿途增益=" + std::to_string(selected->path_gain) +
                  "/" + std::to_string(selected->raw_path_gain) +
                  "m^2，重复路径=" +
                  std::to_string(selected->repeat_cost) +
                  "m，近期反向重走=" +
                  std::to_string(selected->recent_reverse_overlap) + "m" +
                  "，方向折返效用代价=" +
                  fixedNumber(recent_reverse_utility_weight_ *
                              selected->recent_reverse_overlap) +
                  "，方向连续奖励/反向目标代价=" +
                  fixedNumber(selected->heading_continuity_bonus) + "/" +
                  fixedNumber(selected->reverse_direction_cost) +
                  "，候选簇=" + std::to_string(selected->cluster_id) +
                  (raw_best_now != nullptr
                       ? "，RawBest=" +
                             std::to_string(raw_best_now->cluster_id) +
                             "@" + fixedNumber(raw_best_now->utility)
                       : "") +
                  "，路径缓存=" +
                  std::to_string(evaluation_cache_.size()) + "/" +
                  std::to_string(ranked.size()) + "，实时可比=" +
                  std::to_string(evaluations.size()) + "，层次池=" +
                  std::to_string(candidate_pool.size()) + "，复评=" +
                  std::to_string(refreshed_challengers) +
                  (reached_active_goal
                       ? "；当前目标已到达，已释放旧目标并连续选择下一目标"
                       : ""));
    ROS_INFO_THROTTLE(
        2.0,
        "路径收益：密集候选=%zu 本轮规划=%zu 复评=%zu 缓存=%zu 实时可比=%zu cluster=%llu U=%.2f goal_gain=%.2f path_gain=%.2f(raw=%.2f) length=%.2f turn=%.2f clearance=%.2f repeat=%.2f reverse_overlap=%.2f invested=%.2f。",
        ranked.size(), planned_this_cycle, refreshed_challengers,
        evaluation_cache_.size(), evaluations.size(),
        static_cast<unsigned long long>(selected->cluster_id),
        selected->utility, selected->goal_gain, selected->path_gain,
        selected->raw_path_gain, selected->path_length,
        selected->turning_cost, selected->clearance_cost,
        selected->repeat_cost, selected->recent_reverse_overlap,
        active_goal_invested_distance_);
    const std::string top_summary = topEvaluationSummary(candidate_pool, 5U);
    ROS_INFO_THROTTLE(
        2.0,
        "[EXPLORE_MODE] mode=%s local_gain=%.2f local_frontiers=%d local_candidates=%d global_region=%d pool=%zu；NBV候选Top5：%s",
        explorationModeName(exploration_mode_).c_str(),
        local_remaining_gain_, local_effective_frontier_count_,
        local_valid_candidate_count_, global_target_region_id_,
        candidate_pool.size(), top_summary.c_str());
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  std::vector<ros::Subscriber> map_subscribers_;
  std::vector<ros::Subscriber> costmap_subscribers_;
  ros::Subscriber candidate_subscriber_;
  ros::Subscriber floor_subscriber_;
  ros::Subscriber region_state_subscriber_;
  ros::Publisher goal_publisher_;
  ros::Publisher next_goal_publisher_;
  ros::Publisher active_goal_complete_publisher_;
  ros::Publisher goal_cancel_publisher_;
  ros::Publisher path_publisher_;
  ros::Publisher marker_publisher_;
  ros::Publisher status_publisher_;
  ros::Publisher exploration_mode_publisher_;
  ros::Publisher history_publisher_;
  ros::Publisher region_stats_publisher_;
  ros::ServiceClient plan_client_;
  ros::Timer timer_;

  std::array<nav_msgs::OccupancyGrid::ConstPtr, 3> maps_;
  std::array<nav_msgs::OccupancyGrid::ConstPtr, 3> costmaps_;
  std::array<ExplorationHistory, 3> exploration_history_;
  std::array<RecentTrace, 3> recent_traces_;
  std::array<std::vector<CompletedGoal>, 3> completed_goals_;
  std::array<std::vector<AbandonedGoal>, 3> abandoned_goals_;
  competition_exploration::ViewpointCandidateArray::ConstPtr candidates_;
  std::unordered_map<std::string, CachedEvaluation> evaluation_cache_;
  std::size_t evaluation_cursor_ = 0U;
  int active_floor_ = 0;
  bool active_goal_ = false;
  bool outputs_cleared_ = false;
  int empty_candidate_cycles_ = 0;
  int active_goal_invalid_cycles_ = 0;
  geometry_msgs::PoseStamped active_goal_pose_;
  geometry_msgs::Point active_frontier_anchor_;
  geometry_msgs::Vector3 active_frontier_normal_;
  std::uint64_t active_goal_id_ = 0;
  std::uint64_t active_frontier_id_ = 0;
  std::uint64_t active_cluster_id_ = 0;
  int active_viewpoint_region_id_ = -1;
  int active_target_region_id_ = -1;
  std::uint64_t next_goal_id_ = 0;
  std::uint64_t next_goal_candidate_id_ = 0;
  geometry_msgs::PoseStamped next_goal_candidate_pose_;
  bool next_goal_candidate_valid_ = false;
  ros::Time active_goal_stamp_;
  double active_goal_gain_ = 0.0;
  double active_goal_gain_ema_ = 0.0;
  bool active_goal_gain_ema_valid_ = false;
  double active_goal_utility_ = -std::numeric_limits<double>::infinity();
  double active_goal_invested_distance_ = 0.0;
  geometry_msgs::Point investment_pose_;
  bool investment_pose_valid_ = false;
  bool pending_goal_switch_ = false;
  geometry_msgs::Pose pending_goal_switch_pose_;
  std::uint64_t pending_goal_switch_cluster_id_ = 0;
  std::uint64_t pending_goal_switch_frontier_id_ = 0;
  int pending_goal_evidence_ = 0;
  int pending_goal_observations_ = 0;
  std::string goal_switch_state_ = "等待候选";
  double last_commit_progress_ = 1.0;
  double last_commitment_cost_ = 0.0;
  double last_switch_advantage_ = 0.0;
  double last_switch_margin_ = 0.0;
  bool region_state_received_ = false;
  std::uint8_t region_state_ =
      competition_exploration::ExplorationRegionState::FREE_EXPLORE;
  std::uint64_t constraint_epoch_ = 0;
  int region_state_floor_ = 0;
  int locked_region_id_ = -1;
  int current_region_id_ = -1;
  ExplorationMode exploration_mode_ = ExplorationMode::kLocalExplore;
  bool hierarchy_initialized_ = false;
  int local_enter_confirm_count_ = 0;
  int local_exit_confirm_count_ = 0;
  int local_valid_candidate_count_ = 0;
  int local_effective_frontier_count_ = 0;
  double local_remaining_gain_ = 0.0;
  int global_target_region_id_ = -1;
  double global_target_region_score_ =
      -std::numeric_limits<double>::infinity();
  ros::Time global_target_region_stamp_;
  bool hierarchy_mode_changed_ = false;

  bool enabled_ = true;
  bool publish_goals_ = false;
  double update_rate_ = 1.0;
  double map_maximum_age_ = 3.0;
  int planner_evaluations_per_cycle_ = 12;
  double evaluation_cache_maximum_age_ = 120.0;
  double challenger_evaluation_maximum_age_ = 1.0;
  int challenger_refreshes_per_cycle_ = 5;
  double path_sample_spacing_ = 0.40;
  double sensor_range_ = 6.0;
  double sensor_fov_ = 2.0 * M_PI;
  double sensor_angular_step_ = 0.08726646;
  double unknown_gain_max_depth_ = 1.20;
  double unknown_gain_decay_sigma_ = 0.50;
  double unknown_gain_seed_radius_ = 0.12;
  double preselection_gain_radius_ = 1.20;
  int occupied_threshold_ = 99;
  double goal_gain_weight_ = 1.0;
  double path_gain_weight_ = 0.15;
  double path_gain_decay_distance_ = 3.0;
  double path_gain_maximum_ratio_ = 1.0;
  double path_gain_minimum_cap_ = 1.0;
  double path_gain_maximum_area_ = 6.0;
  double path_length_weight_ = 0.45;
  double local_horizon_radius_ = 5.0;
  double local_horizon_exit_radius_ = 5.5;
  double local_min_gain_ = 0.10;
  int local_enter_confirm_cycles_ = 2;
  int local_exit_confirm_cycles_ = 3;
  double heading_continuity_weight_ = 0.30;
  double reverse_direction_weight_ = 0.60;
  double reverse_angle_start_ = 0.5 * M_PI;
  double global_region_gain_weight_ = 1.0;
  double global_region_distance_weight_ = 0.60;
  double global_region_revisit_weight_ = 0.40;
  double global_region_switch_margin_ = 0.15;
  double global_region_minimum_hold_time_ = 5.0;
  double turning_weight_ = 0.50;
  double clearance_weight_ = 0.35;
  double clearance_cost_power_ = 2.0;
  double clearance_near_obstacle_multiplier_ = 3.0;
  double repeat_penalty_weight_ = 0.35;
  double history_trace_radius_ = 0.75;
  double repeat_ignore_start_distance_ = 1.0;
  double repeat_sample_spacing_ = 0.08;
  double repeat_distance_sigma_ = 0.30;
  double repeat_distance_maximum_ = 0.90;
  double investment_cost_weight_ = 0.10;
  double investment_cost_maximum_ = 0.30;
  double recent_trace_length_ = 12.0;
  double recent_trace_minimum_spacing_ = 0.10;
  double recent_trace_maximum_pose_jump_ = 1.0;
  double recent_backtrack_match_radius_ = 0.40;
  double recent_backtrack_ignore_tail_ = 0.75;
  double recent_backtrack_opposite_angle_ = 2.0 * M_PI / 3.0;
  double recent_backtrack_cost_weight_ = 0.30;
  double recent_reverse_utility_weight_ = 0.30;
  bool receding_horizon_preemption_ = true;
  double commit_path_distance_ = 1.20;
  double commit_maximum_time_ = 2.50;
  double commitment_cost_maximum_ = 0.40;
  double commitment_override_advantage_ = 0.80;
  double smooth_goal_change_cost_scale_ = 0.20;
  double normal_goal_change_cost_scale_ = 0.60;
  double disruptive_goal_change_cost_scale_ = 1.00;
  double smooth_heading_ = 25.0 * M_PI / 180.0;
  double disruptive_heading_ = 0.5 * M_PI;
  double smooth_hold_time_ = 1.5;
  double normal_hold_time_ = 2.5;
  double disruptive_hold_time_ = 4.0;
  double smooth_switch_margin_ = 0.10;
  double normal_switch_margin_ = 0.30;
  double disruptive_switch_margin_ = 0.65;
  int evidence_maximum_ = 5;
  double evidence_strong_bonus_ = 0.20;
  double evidence_deadband_ = 0.15;
  int smooth_evidence_required_ = 2;
  int normal_evidence_required_ = 2;
  int disruptive_evidence_required_ = 3;
  int minimum_challenger_observations_ = 2;
  double challenger_family_match_distance_ = 1.50;
  double same_goal_direct_radius_ = 0.25;
  double intra_cluster_switch_margin_ = 0.15;
  double qualified_switch_bonus_ = 0.15;
  double smooth_heading_switch_bonus_ = 0.20;
  double normal_heading_switch_bonus_ = 0.08;
  double depleted_goal_bonus_maximum_ = 0.25;
  double goal_change_free_distance_ = 0.60;
  double goal_change_cost_weight_ = 0.10;
  double goal_change_cost_maximum_ = 0.80;
  double abandoned_goal_cooldown_ = 10.0;
  double abandoned_goal_match_radius_ = 1.0;
  double strong_switch_excess_advantage_ = 1.20;
  double strong_smooth_hold_time_ = 0.80;
  double strong_normal_hold_time_ = 1.00;
  double strong_disruptive_hold_time_ = 1.50;
  double accepted_gain_minimum_ = 0.50;
  bool depleted_goal_immediate_switch_ = true;
  double depleted_goal_gain_threshold_ = 0.25;
  double depleted_challenger_gain_minimum_ = 0.10;
  double gain_ema_alpha_ = 0.35;
  double fulfillment_margin_discount_ = 0.10;
  double information_efficiency_tie_threshold_ = 0.10;
  double goal_match_distance_ = 0.40;
  int active_goal_invalid_confirm_cycles_ = 3;
  double goal_reached_distance_ = 0.30;
  double minimum_candidate_robot_distance_ = 0.45;
  double minimum_total_information_gain_ = 0.03;
  double completed_goal_memory_radius_ = 0.80;
  double completed_goal_memory_duration_ = 60.0;
  int empty_candidate_confirm_cycles_ = 2;
  double candidate_maximum_age_ = 2.0;
  bool restrict_to_floor_interior_ = true;
  double interior_minimum_x_ = -9.50;
  double interior_maximum_x_ = 9.50;
  double interior_minimum_y_ = 0.0;
  double interior_maximum_y_ = 35.91;

  std::string base_frame_;
  std::string plan_service_;
  std::string candidate_topic_;
  std::string structured_candidate_topic_;
  std::string goal_topic_;
  std::string next_goal_topic_;
  std::string active_goal_complete_topic_;
  std::string best_path_topic_;
  std::string marker_topic_;
  std::string status_topic_;
  std::string exploration_mode_topic_;
  std::string history_map_topic_;
  std::string active_floor_topic_;
  std::string region_state_topic_;
  std::string region_stats_topic_;
  std::string goal_cancel_topic_;
  std::string floor_0_map_topic_;
  std::string floor_1_map_topic_;
  std::string floor_2_map_topic_;
  std::string floor_0_costmap_topic_;
  std::string floor_1_costmap_topic_;
  std::string floor_2_costmap_topic_;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "competition_path_utility_evaluator");
  competition_exploration::PathUtilityEvaluator evaluator;
  ros::spin();
  return 0;
}
