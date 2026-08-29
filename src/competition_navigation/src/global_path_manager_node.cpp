#include <costmap_2d/cost_values.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace competition_navigation {

class GlobalPathManagerNode {
 public:
  GlobalPathManagerNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>("global_frame", global_frame_,
                                            "map");
    private_node_handle_.param<std::string>(
        "base_frame", base_frame_, "base");
    private_node_handle_.param<std::string>(
        "input_path_topic", input_path_topic_,
        "/competition_navigation/astar_path");
    private_node_handle_.param<std::string>(
        "output_path_topic", output_path_topic_,
        "/competition_navigation/global_plan");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_,
        "/competition_navigation/global_path_status");
    private_node_handle_.param<std::string>(
        "heading_alignment_topic", heading_alignment_topic_,
        "/competition_navigation/require_heading_alignment");
    private_node_handle_.param<std::string>(
        "reissue_request_topic", reissue_request_topic_,
        "/competition_exploration/reissue_goal");
    private_node_handle_.param<std::string>(
        "cancel_topic", cancel_topic_,
        "/competition_navigation/cancel_goal");
    private_node_handle_.param<std::string>(
        "floor_0_map_topic", floor_map_topics_[0],
        "/global_costmap/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_1_map_topic", floor_map_topics_[1],
        "/global_costmap_floor_1/costmap/costmap");
    private_node_handle_.param<std::string>(
        "floor_2_map_topic", floor_map_topics_[2],
        "/global_costmap_floor_2/costmap/costmap");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    private_node_handle_.param<std::string>(
        "mode_topic", mode_topic_, "/competition_navigation/astar_mode");
    private_node_handle_.param("safe_cost_max", safe_cost_max_, 0);
    private_node_handle_.param("soft_cost_max", soft_cost_max_, 252);
    private_node_handle_.param("startup_free_radius", startup_free_radius_,
                               1.0);
    private_node_handle_.param("anchor_distance", anchor_distance_, 0.80);
    private_node_handle_.param("splice_search_distance", splice_search_distance_,
                               2.50);
    private_node_handle_.param("max_splice_heading_difference_degrees",
                               max_splice_heading_difference_degrees_, 25.0);
    private_node_handle_.param("minimum_overlap_ratio", minimum_overlap_ratio_,
                               0.50);
    private_node_handle_.param("soft_splice_cost_limit",
                               soft_splice_cost_limit_, 2.0);
    private_node_handle_.param("preprocess_spacing", preprocess_spacing_,
                               0.10);
    private_node_handle_.param("local_prune_max_length", local_prune_max_length_,
                               0.30);
    private_node_handle_.param("smoothing_corridor_radius",
                               smoothing_corridor_radius_, 0.50);
    private_node_handle_.param("reorient_heading_threshold_degrees",
                               reorient_heading_threshold_degrees_, 85.0);
    private_node_handle_.param("reorient_lookahead_distance",
                               reorient_lookahead_distance_, 0.80);
    private_node_handle_.param("reorient_goal_change_distance",
                               reorient_goal_change_distance_, 1.00);
    private_node_handle_.param("heading_alignment_release_threshold_degrees",
                               heading_alignment_release_threshold_degrees_,
                               30.0);
    private_node_handle_.param("active_completion_distance",
                               active_completion_distance_, 0.45);
    private_node_handle_.param("path_compare_horizon", path_compare_horizon_,
                               3.0);
    private_node_handle_.param("mean_path_deviation_threshold",
                               mean_path_deviation_threshold_, 0.12);
    private_node_handle_.param("max_path_deviation_threshold",
                               max_path_deviation_threshold_, 0.25);
    private_node_handle_.param("heading_change_threshold_degrees",
                               heading_change_threshold_degrees_, 12.0);
    private_node_handle_.param("normal_min_update_interval",
                               normal_min_update_interval_, 1.0);
    private_node_handle_.param("goal_position_change_threshold",
                               goal_position_change_threshold_, 0.40);
    private_node_handle_.param("goal_heading_change_threshold_degrees",
                               goal_heading_change_threshold_degrees_, 20.0);
    private_node_handle_.param("shifted_goal_distance_threshold",
                               shifted_goal_distance_threshold_, 1.0);
    private_node_handle_.param("same_goal_switch_penalty",
                               same_goal_switch_penalty_, 0.25);
    private_node_handle_.param("shifted_goal_switch_penalty",
                               shifted_goal_switch_penalty_, 0.15);
    private_node_handle_.param("new_goal_switch_penalty",
                               new_goal_switch_penalty_, 0.10);
    private_node_handle_.param("min_relative_benefit", min_relative_benefit_,
                               0.10);
    private_node_handle_.param("quality_smoothness_weight",
                               quality_smoothness_weight_, 0.20);
    private_node_handle_.param("candidate_confirmations",
                               candidate_confirmations_, 2);
    private_node_handle_.param("emergency_off_path_distance",
                               emergency_off_path_distance_, 0.60);
    anchor_distance_ = std::max(0.0, anchor_distance_);
    splice_search_distance_ = std::max(0.05, splice_search_distance_);
    max_splice_heading_difference_ =
        max_splice_heading_difference_degrees_ * M_PI / 180.0;
    minimum_overlap_ratio_ =
        std::max(0.0, std::min(1.0, minimum_overlap_ratio_));
    preprocess_spacing_ = std::max(0.03, preprocess_spacing_);
    local_prune_max_length_ = std::max(preprocess_spacing_, local_prune_max_length_);
    smoothing_corridor_radius_ =
        std::max(0.05, smoothing_corridor_radius_);
    reorient_heading_threshold_ =
        std::max(0.52, std::min(M_PI, reorient_heading_threshold_degrees_ *
                                             M_PI / 180.0));
    reorient_lookahead_distance_ =
        std::max(0.20, reorient_lookahead_distance_);
    reorient_goal_change_distance_ =
        std::max(0.20, reorient_goal_change_distance_);
    heading_alignment_release_threshold_ = std::max(
        0.20, std::min(reorient_heading_threshold_,
                       heading_alignment_release_threshold_degrees_ * M_PI /
                           180.0));
    active_completion_distance_ = std::max(0.10, active_completion_distance_);
    path_compare_horizon_ = std::max(0.50, path_compare_horizon_);
    mean_path_deviation_threshold_ =
        std::max(0.02, mean_path_deviation_threshold_);
    max_path_deviation_threshold_ =
        std::max(mean_path_deviation_threshold_, max_path_deviation_threshold_);
    heading_change_threshold_ = std::max(
        0.05, heading_change_threshold_degrees_ * M_PI / 180.0);
    normal_min_update_interval_ = std::max(0.0, normal_min_update_interval_);
    goal_position_change_threshold_ =
        std::max(0.05, goal_position_change_threshold_);
    goal_heading_change_threshold_ = std::max(
        0.05, goal_heading_change_threshold_degrees_ * M_PI / 180.0);
    shifted_goal_distance_threshold_ = std::max(
        goal_position_change_threshold_, shifted_goal_distance_threshold_);
    same_goal_switch_penalty_ = std::max(0.0, same_goal_switch_penalty_);
    shifted_goal_switch_penalty_ = std::max(0.0, shifted_goal_switch_penalty_);
    new_goal_switch_penalty_ = std::max(0.0, new_goal_switch_penalty_);
    min_relative_benefit_ = std::max(0.0, min_relative_benefit_);
    quality_smoothness_weight_ = std::max(0.0, quality_smoothness_weight_);
    candidate_confirmations_ = std::max(1, candidate_confirmations_);
    emergency_off_path_distance_ = std::max(0.10, emergency_off_path_distance_);

    for (std::size_t floor = 0U; floor < floor_map_topics_.size(); ++floor) {
      map_subscribers_.push_back(node_handle_.subscribe<nav_msgs::OccupancyGrid>(
          floor_map_topics_[floor], 1,
          [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
            mapCallback(message, floor);
          }));
    }
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 1, &GlobalPathManagerNode::floorCallback, this);
    mode_subscriber_ = node_handle_.subscribe(
        mode_topic_, 1, &GlobalPathManagerNode::modeCallback, this);
    path_subscriber_ = node_handle_.subscribe(
        input_path_topic_, 1, &GlobalPathManagerNode::pathCallback, this);
    reissue_subscriber_ = node_handle_.subscribe(
        reissue_request_topic_, 2,
        &GlobalPathManagerNode::reissueCallback, this);
    cancel_subscriber_ = node_handle_.subscribe(
        cancel_topic_, 2, &GlobalPathManagerNode::cancelCallback, this);
    path_publisher_ = node_handle_.advertise<nav_msgs::Path>(
        output_path_topic_, 1, true);
    status_publisher_ = node_handle_.advertise<std_msgs::String>(
        status_topic_, 1, true);
    heading_alignment_publisher_ = node_handle_.advertise<std_msgs::Bool>(
        heading_alignment_topic_, 1, true);
    publishHeadingAlignment(false);
    ROS_INFO("全局路径管理器已启动：anchor=%.2fm input=%s output=%s，路径滞回 horizon=%.2fm mean=%.2fm max=%.2fm min_interval=%.2fs confirmations=%d。",
             anchor_distance_, input_path_topic_.c_str(),
             output_path_topic_.c_str(), path_compare_horizon_,
             mean_path_deviation_threshold_, max_path_deviation_threshold_,
             normal_min_update_interval_, candidate_confirmations_);
  }

 private:
  struct GridMap {
    unsigned int width = 0U;
    unsigned int height = 0U;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::vector<unsigned char> cost;
    bool valid() const {
      return width > 0U && height > 0U && resolution > 0.0 &&
             cost.size() == static_cast<std::size_t>(width) * height;
    }
    bool inBounds(const int x, const int y) const {
      return x >= 0 && y >= 0 && x < static_cast<int>(width) &&
             y < static_cast<int>(height);
    }
    std::size_t index(const int x, const int y) const {
      return static_cast<std::size_t>(y) * width +
             static_cast<std::size_t>(x);
    }
  };

  static unsigned char occupancyToCost(const int8_t occupancy) {
    if (occupancy < 0) return costmap_2d::NO_INFORMATION;
    if (occupancy >= 100) return costmap_2d::LETHAL_OBSTACLE;
    if (occupancy == 99) return costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    if (occupancy == 0) return costmap_2d::FREE_SPACE;
    const int scaled = 1 + static_cast<int>(std::lround(
        static_cast<double>(occupancy - 1) * 251.0 / 97.0));
    return static_cast<unsigned char>(std::min(
        static_cast<int>(costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1),
        scaled));
  }

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message,
                   const std::size_t floor) {
    if (message == nullptr || floor >= floor_maps_.size() ||
        message->info.width == 0U || message->info.height == 0U ||
        message->info.resolution <= 0.0 ||
        message->data.size() != static_cast<std::size_t>(message->info.width) *
                                      message->info.height) return;
    GridMap& target = floor_maps_[floor];
    target.width = message->info.width;
    target.height = message->info.height;
    target.resolution = message->info.resolution;
    target.origin_x = message->info.origin.position.x;
    target.origin_y = message->info.origin.position.y;
    target.cost.resize(message->data.size());
    for (std::size_t index = 0U; index < message->data.size(); ++index)
      target.cost[index] = occupancyToCost(message->data[index]);
    if (static_cast<int>(floor) == active_floor_) map_ = target;
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr) return;
    active_floor_ = std::max(0, std::min(2, message->data));
    if (floor_maps_[static_cast<std::size_t>(active_floor_)].valid())
      map_ = floor_maps_[static_cast<std::size_t>(active_floor_)];
  }

  void modeCallback(const std_msgs::UInt8::ConstPtr& message) {
    if (message != nullptr) mode_ = message->data;
  }

  bool segmentSafeForMode(const geometry_msgs::PoseStamped& first,
                          const geometry_msgs::PoseStamped& second,
                          const unsigned char validation_mode) const {
    if (!map_.valid()) return false;
    const double dx = second.pose.position.x - first.pose.position.x;
    const double dy = second.pose.position.y - first.pose.position.y;
    const double length = std::hypot(dx, dy);
    const int samples = std::max(
        1, static_cast<int>(std::ceil(length / (0.5 * map_.resolution))));
    const unsigned char max_cost = validation_mode == 1U
                                       ? static_cast<unsigned char>(safe_cost_max_)
                                       : static_cast<unsigned char>(soft_cost_max_);
    for (int sample = 0; sample <= samples; ++sample) {
      const double ratio = static_cast<double>(sample) / samples;
      const double x = first.pose.position.x + ratio * dx;
      const double y = first.pose.position.y + ratio * dy;
      const int mx = static_cast<int>(std::floor(
          (x - map_.origin_x) / map_.resolution));
      const int my = static_cast<int>(std::floor(
          (y - map_.origin_y) / map_.resolution));
      if (!map_.inBounds(mx, my)) return false;
      const unsigned char cost = map_.cost[map_.index(mx, my)];
      if (cost == costmap_2d::NO_INFORMATION &&
          std::hypot(x - startup_x_, y - startup_y_) <=
              startup_free_radius_)
        continue;
      if (cost > max_cost ||
          cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return false;
    }
    return true;
  }

  bool segmentSafe(const geometry_msgs::PoseStamped& first,
                   const geometry_msgs::PoseStamped& second) const {
    return segmentSafeForMode(first, second, mode_);
  }

  double segmentCostForMode(const geometry_msgs::PoseStamped& first,
                            const geometry_msgs::PoseStamped& second,
                            const unsigned char evaluation_mode) const {
    if (!map_.valid()) return std::numeric_limits<double>::infinity();
    const double dx = second.pose.position.x - first.pose.position.x;
    const double dy = second.pose.position.y - first.pose.position.y;
    const double length = std::hypot(dx, dy);
    const int samples = std::max(
        1, static_cast<int>(std::ceil(length / (0.5 * map_.resolution))));
    const unsigned char max_cost =
        evaluation_mode == 1U ? static_cast<unsigned char>(safe_cost_max_)
                              : static_cast<unsigned char>(soft_cost_max_);
    const double denominator =
        std::max(1.0, static_cast<double>(max_cost));
    double result = 0.0;
    for (int sample = 1; sample <= samples; ++sample) {
      const double ratio = static_cast<double>(sample) / samples;
      const double x = first.pose.position.x + ratio * dx;
      const double y = first.pose.position.y + ratio * dy;
      const int mx = static_cast<int>(std::floor((x - map_.origin_x) /
                                                 map_.resolution));
      const int my = static_cast<int>(std::floor((y - map_.origin_y) /
                                                 map_.resolution));
      if (!map_.inBounds(mx, my))
        return std::numeric_limits<double>::infinity();
      const unsigned char cost = map_.cost[map_.index(mx, my)];
      if (cost == costmap_2d::NO_INFORMATION &&
          std::hypot(x - startup_x_, y - startup_y_) <=
              startup_free_radius_)
        continue;
      if (cost > max_cost ||
          cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        return std::numeric_limits<double>::infinity();
      const double normalized =
          std::min(1.0, static_cast<double>(cost) / denominator);
      const double soft_penalty = evaluation_mode == 1U
                                      ? 0.0
                                      : 8.0 * normalized * normalized;
      result += length / samples * (1.0 + soft_penalty);
    }
    return result;
  }

  double segmentCost(const geometry_msgs::PoseStamped& first,
                     const geometry_msgs::PoseStamped& second) const {
    return segmentCostForMode(first, second, mode_);
  }

  static void updateOrientations(nav_msgs::Path* path) {
    if (path == nullptr || path->poses.size() < 2U) return;
    for (std::size_t index = 0U; index + 1U < path->poses.size(); ++index) {
      const double yaw = std::atan2(
          path->poses[index + 1U].pose.position.y -
              path->poses[index].pose.position.y,
          path->poses[index + 1U].pose.position.x -
              path->poses[index].pose.position.x);
      path->poses[index].pose.orientation.x = 0.0;
      path->poses[index].pose.orientation.y = 0.0;
      path->poses[index].pose.orientation.z = std::sin(0.5 * yaw);
      path->poses[index].pose.orientation.w = std::cos(0.5 * yaw);
    }
    path->poses.back().pose.orientation =
        path->poses[path->poses.size() - 2U].pose.orientation;
  }

  nav_msgs::Path removeDuplicatePoints(const nav_msgs::Path& input) const {
    nav_msgs::Path result = input;
    result.poses.clear();
    const double minimum = std::max(0.005, 0.25 * map_.resolution);
    for (const auto& pose : input.poses) {
      if (result.poses.empty() || distance(result.poses.back(), pose) >= minimum)
        result.poses.push_back(pose);
    }
    if (result.poses.size() >= 2U &&
        distance(result.poses.front(), result.poses.back()) < minimum)
      result.poses.back() = input.poses.back();
    return result;
  }

  nav_msgs::Path localPrune(const nav_msgs::Path& input) const {
    nav_msgs::Path result = input;
    if (result.poses.size() < 3U) return result;
    bool changed = true;
    while (changed && result.poses.size() >= 3U) {
      changed = false;
      for (std::size_t index = 1U; index + 1U < result.poses.size(); ++index) {
        const auto& previous = result.poses[index - 1U];
        const auto& current = result.poses[index];
        const auto& next = result.poses[index + 1U];
        if (distance(previous, next) > local_prune_max_length_) continue;
        const double old_cost = segmentCost(previous, current) +
                                segmentCost(current, next);
        const double new_cost = segmentCost(previous, next);
        if (!std::isfinite(new_cost) ||
            new_cost > old_cost + 1e-4 * std::max(1.0, old_cost))
          continue;
        result.poses.erase(result.poses.begin() + index);
        changed = true;
        break;
      }
    }
    updateOrientations(&result);
    return result;
  }

  nav_msgs::Path resamplePath(const nav_msgs::Path& input) const {
    if (input.poses.size() < 2U) return input;
    std::vector<double> cumulative(input.poses.size(), 0.0);
    for (std::size_t index = 1U; index < input.poses.size(); ++index)
      cumulative[index] = cumulative[index - 1U] +
                          distance(input.poses[index - 1U], input.poses[index]);
    const double total = cumulative.back();
    if (total <= preprocess_spacing_) return input;

    struct Sample {
      double arc = 0.0;
      geometry_msgs::PoseStamped pose;
    };
    std::vector<Sample> samples;
    samples.push_back({0.0, input.poses.front()});
    for (double arc = preprocess_spacing_; arc < total;
         arc += preprocess_spacing_) {
      std::size_t segment = 1U;
      while (segment < cumulative.size() && cumulative[segment] < arc)
        ++segment;
      if (segment >= cumulative.size()) break;
      const double segment_length =
          cumulative[segment] - cumulative[segment - 1U];
      if (segment_length <= 1e-9) continue;
      const double ratio =
          (arc - cumulative[segment - 1U]) / segment_length;
      geometry_msgs::PoseStamped pose = input.poses[segment - 1U];
      pose.pose.position.x +=
          ratio * (input.poses[segment].pose.position.x -
                  input.poses[segment - 1U].pose.position.x);
      pose.pose.position.y +=
          ratio * (input.poses[segment].pose.position.y -
                  input.poses[segment - 1U].pose.position.y);
      pose.pose.position.z +=
          ratio * (input.poses[segment].pose.position.z -
                  input.poses[segment - 1U].pose.position.z);
      samples.push_back({arc, pose});
    }
    for (std::size_t index = 1U; index + 1U < input.poses.size(); ++index) {
      const double incoming = heading(input.poses[index - 1U],
                                      input.poses[index]);
      const double outgoing = heading(input.poses[index],
                                      input.poses[index + 1U]);
      if (angleDifference(incoming, outgoing) < 15.0 * M_PI / 180.0) continue;
      samples.push_back({cumulative[index], input.poses[index]});
    }
    samples.push_back({total, input.poses.back()});
    std::sort(samples.begin(), samples.end(),
              [](const Sample& first, const Sample& second) {
                return first.arc < second.arc;
              });

    nav_msgs::Path result = input;
    result.poses.clear();
    for (const auto& sample : samples) {
      if (result.poses.empty() ||
          distance(result.poses.back(), sample.pose) >=
              std::max(0.005, 0.25 * map_.resolution))
        result.poses.push_back(sample.pose);
    }
    if (result.poses.size() >= 2U)
      result.poses.back() = input.poses.back();
    updateOrientations(&result);
    return result;
  }

  nav_msgs::Path preprocessPath(const nav_msgs::Path& input) const {
    nav_msgs::Path result = removeDuplicatePoints(input);
    result = localPrune(result);
    updateOrientations(&result);
    if (!pathSafe(result)) return result;
    nav_msgs::Path resampled = resamplePath(result);
    if (pathSafe(resampled)) return resampled;
    return result;
  }

  bool pathSafe(const nav_msgs::Path& path) const {
    if (path.poses.size() < 2U) return false;
    for (std::size_t index = 1U; index < path.poses.size(); ++index)
      if (!segmentSafe(path.poses[index - 1U], path.poses[index])) return false;
    return true;
  }

  bool pathSafeForMode(const nav_msgs::Path& path,
                       const unsigned char validation_mode) const {
    if (path.poses.size() < 2U) return false;
    for (std::size_t index = 1U; index < path.poses.size(); ++index)
      if (!segmentSafeForMode(path.poses[index - 1U], path.poses[index],
                              validation_mode))
        return false;
    return true;
  }

  unsigned char inferPathMode(const nav_msgs::Path& path) const {
    if (!map_.valid()) return mode_;
    for (const auto& pose : path.poses) {
      const int mx = static_cast<int>(std::floor(
          (pose.pose.position.x - map_.origin_x) / map_.resolution));
      const int my = static_cast<int>(std::floor(
          (pose.pose.position.y - map_.origin_y) / map_.resolution));
      if (!map_.inBounds(mx, my)) continue;
      const unsigned char cost = map_.cost[map_.index(mx, my)];
      if (cost > static_cast<unsigned char>(safe_cost_max_) &&
          cost < costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        return 2U;
    }
    return 1U;
  }

  bool smoothLevel(const nav_msgs::Path& base, const std::size_t suffix_start,
                   const double radius, const int passes,
                   nav_msgs::Path* result) const {
    if (result == nullptr || base.poses.size() < 2U ||
        suffix_start >= base.poses.size())
      return false;
    nav_msgs::Path candidate = base;
    const std::size_t first_movable = std::min(
        base.poses.size() - 1U, std::max(suffix_start + 1U, suffix_start));
    for (int pass = 0; pass < passes; ++pass) {
      nav_msgs::Path next = candidate;
      for (std::size_t index = first_movable;
           index + 1U < candidate.poses.size(); ++index) {
        if (index <= suffix_start || index + 1U == candidate.poses.size() - 1U)
          continue;
        geometry_msgs::PoseStamped smoothed = candidate.poses[index];
        smoothed.pose.position.x =
            0.25 * candidate.poses[index - 1U].pose.position.x +
            0.50 * candidate.poses[index].pose.position.x +
            0.25 * candidate.poses[index + 1U].pose.position.x;
        smoothed.pose.position.y =
            0.25 * candidate.poses[index - 1U].pose.position.y +
            0.50 * candidate.poses[index].pose.position.y +
            0.25 * candidate.poses[index + 1U].pose.position.y;
        if (distance(smoothed, base.poses[index]) > radius) continue;
        if (!segmentSafe(candidate.poses[index - 1U], smoothed) ||
            !segmentSafe(smoothed, candidate.poses[index + 1U]))
          continue;
        const double old_cost =
            segmentCost(candidate.poses[index - 1U], candidate.poses[index]) +
            segmentCost(candidate.poses[index], candidate.poses[index + 1U]);
        const double new_cost =
            segmentCost(candidate.poses[index - 1U], smoothed) +
            segmentCost(smoothed, candidate.poses[index + 1U]);
        if (!std::isfinite(new_cost) || new_cost > old_cost + 1e-4)
          continue;
        next.poses[index] = smoothed;
      }
      if (!pathSafe(next)) return false;
      candidate = next;
    }
    updateOrientations(&candidate);
    *result = candidate;
    return true;
  }

  bool smoothWithFallback(const nav_msgs::Path& base,
                          const std::size_t suffix_start,
                          nav_msgs::Path* result, int* level) const {
    if (result == nullptr || !pathSafe(base)) return false;
    const std::array<double, 3> radii = {
        smoothing_corridor_radius_, 0.5 * smoothing_corridor_radius_,
        0.25 * smoothing_corridor_radius_};
    const std::array<int, 3> passes = {3, 2, 1};
    for (std::size_t index = 0U; index < radii.size(); ++index) {
      nav_msgs::Path candidate;
      if (smoothLevel(base, suffix_start, radii[index], passes[index],
                      &candidate)) {
        *result = candidate;
        if (level != nullptr) *level = static_cast<int>(3U - index);
        return true;
      }
    }
    *result = base;
    if (level != nullptr) *level = 0;
    return true;
  }

  static double distance(const geometry_msgs::PoseStamped& first,
                         const geometry_msgs::PoseStamped& second) {
    return std::hypot(second.pose.position.x - first.pose.position.x,
                      second.pose.position.y - first.pose.position.y);
  }

  static double heading(const geometry_msgs::PoseStamped& first,
                        const geometry_msgs::PoseStamped& second) {
    return std::atan2(second.pose.position.y - first.pose.position.y,
                      second.pose.position.x - first.pose.position.x);
  }

  static double angleDifference(const double first, const double second) {
    return std::abs(std::atan2(std::sin(first - second),
                               std::cos(first - second)));
  }

  struct PathSimilarity {
    bool valid = false;
    double mean_lateral_deviation = 0.0;
    double max_lateral_deviation = 0.0;
    double max_heading_change = 0.0;
  };

  struct PathQuality {
    bool valid = false;
    double length = 0.0;
    double integrated_cost = 0.0;
    double smoothness = 0.0;
  };

  enum class GoalClass { SAME, SHIFTED, NEW };

  bool samplePathAtArc(const nav_msgs::Path& path, const std::size_t start,
                       const double arc, geometry_msgs::PoseStamped* sample,
                       double* path_heading) const {
    if (sample == nullptr || path_heading == nullptr ||
        start + 1U >= path.poses.size())
      return false;
    double traveled = 0.0;
    for (std::size_t index = start + 1U; index < path.poses.size(); ++index) {
      const double segment = distance(path.poses[index - 1U], path.poses[index]);
      if (segment <= 1e-6) continue;
      if (traveled + segment >= arc) {
        const double ratio = std::max(
            0.0, std::min(1.0, (arc - traveled) / segment));
        *sample = path.poses[index - 1U];
        sample->pose.position.x +=
            ratio * (path.poses[index].pose.position.x -
                    path.poses[index - 1U].pose.position.x);
        sample->pose.position.y +=
            ratio * (path.poses[index].pose.position.y -
                    path.poses[index - 1U].pose.position.y);
        sample->pose.position.z +=
            ratio * (path.poses[index].pose.position.z -
                    path.poses[index - 1U].pose.position.z);
        *path_heading = heading(path.poses[index - 1U], path.poses[index]);
        return true;
      }
      traveled += segment;
    }
    *sample = path.poses.back();
    *path_heading = heading(path.poses[path.poses.size() - 2U],
                            path.poses.back());
    return true;
  }

  PathSimilarity compareForwardPaths(const nav_msgs::Path& active,
                                      const nav_msgs::Path& candidate) const {
    PathSimilarity result;
    if (active.poses.size() < 2U || candidate.poses.size() < 2U) return result;
    geometry_msgs::PoseStamped current;
    if (!currentPose(&current)) return result;
    const std::size_t active_start = nearestIndex(current, active);
    const std::size_t candidate_start = nearestIndex(current, candidate);
    if (active_start + 1U >= active.poses.size() ||
        candidate_start + 1U >= candidate.poses.size())
      return result;
    double active_length = 0.0;
    double candidate_length = 0.0;
    for (std::size_t index = active_start + 1U; index < active.poses.size();
         ++index)
      active_length += distance(active.poses[index - 1U], active.poses[index]);
    for (std::size_t index = candidate_start + 1U;
         index < candidate.poses.size(); ++index)
      candidate_length +=
          distance(candidate.poses[index - 1U], candidate.poses[index]);
    const double horizon = std::min(
        path_compare_horizon_, std::min(active_length, candidate_length));
    if (horizon <= 1e-4) return result;
    const double sample_spacing = std::max(0.05, preprocess_spacing_);
    double sum_lateral = 0.0;
    std::size_t samples = 0U;
    for (double arc = 0.0; arc <= horizon + 1e-6; arc += sample_spacing) {
      geometry_msgs::PoseStamped active_sample;
      geometry_msgs::PoseStamped candidate_sample;
      double active_heading = 0.0;
      double candidate_heading = 0.0;
      if (!samplePathAtArc(active, active_start, arc, &active_sample,
                           &active_heading) ||
          !samplePathAtArc(candidate, candidate_start, arc, &candidate_sample,
                           &candidate_heading))
        continue;
      const double dx = candidate_sample.pose.position.x -
                        active_sample.pose.position.x;
      const double dy = candidate_sample.pose.position.y -
                        active_sample.pose.position.y;
      const double lateral = std::abs(-std::sin(active_heading) * dx +
                                      std::cos(active_heading) * dy);
      sum_lateral += lateral;
      result.max_lateral_deviation =
          std::max(result.max_lateral_deviation, lateral);
      result.max_heading_change = std::max(
          result.max_heading_change,
          angleDifference(active_heading, candidate_heading));
      ++samples;
    }
    if (samples == 0U) return result;
    result.mean_lateral_deviation = sum_lateral / samples;
    result.valid = true;
    return result;
  }

  PathQuality evaluatePathQuality(const nav_msgs::Path& path,
                                  const unsigned char evaluation_mode) const {
    PathQuality result;
    if (path.poses.size() < 2U) return result;
    geometry_msgs::PoseStamped current;
    if (!currentPose(&current)) return result;
    const std::size_t start = nearestIndex(current, path);
    if (start + 1U >= path.poses.size()) {
      result.valid = true;
      return result;
    }
    double previous_heading = 0.0;
    bool have_previous_heading = false;
    for (std::size_t index = start + 1U; index < path.poses.size(); ++index) {
      const double segment_length = distance(path.poses[index - 1U], path.poses[index]);
      if (segment_length <= 1e-6) continue;
      const double segment_cost = segmentCostForMode(
          path.poses[index - 1U], path.poses[index], evaluation_mode);
      if (!std::isfinite(segment_cost)) return result;
      const double segment_heading =
          heading(path.poses[index - 1U], path.poses[index]);
      result.length += segment_length;
      result.integrated_cost += segment_cost;
      if (have_previous_heading)
        result.smoothness +=
            angleDifference(previous_heading, segment_heading);
      previous_heading = segment_heading;
      have_previous_heading = true;
    }
    result.valid = true;
    return result;
  }

  double qualityScore(const PathQuality& quality) const {
    if (!quality.valid) return std::numeric_limits<double>::infinity();
    const double cost_penalty = std::max(0.0, quality.integrated_cost - quality.length);
    return quality.length + cost_penalty +
           quality_smoothness_weight_ * quality.smoothness;
  }

  GoalClass classifyGoal(const nav_msgs::Path& active,
                         const nav_msgs::Path& candidate) const {
    if (active.poses.empty() || candidate.poses.empty()) return GoalClass::NEW;
    const double position_change = distance(active.poses.back(), candidate.poses.back());
    const double heading_change = angleDifference(
        tf2::getYaw(active.poses.back().pose.orientation),
        tf2::getYaw(candidate.poses.back().pose.orientation));
    if (position_change <= goal_position_change_threshold_ &&
        heading_change <= goal_heading_change_threshold_)
      return GoalClass::SAME;
    if (position_change <= shifted_goal_distance_threshold_)
      return GoalClass::SHIFTED;
    return GoalClass::NEW;
  }

  bool forwardPathSafe(const nav_msgs::Path& path,
                       const unsigned char validation_mode) const {
    if (path.poses.size() < 2U) return false;
    geometry_msgs::PoseStamped current;
    if (!currentPose(&current)) return false;
    const std::size_t start = nearestIndex(current, path);
    if (start + 1U >= path.poses.size()) return true;
    for (std::size_t index = start + 1U; index < path.poses.size(); ++index)
      if (!segmentSafeForMode(path.poses[index - 1U], path.poses[index],
                              validation_mode))
        return false;
    return true;
  }

  bool robotFarFromPath(const nav_msgs::Path& path) const {
    if (path.poses.empty()) return true;
    geometry_msgs::PoseStamped current;
    if (!currentPose(&current)) return false;
    return distance(current, path.poses[nearestIndex(current, path)]) >
           emergency_off_path_distance_;
  }

  bool pathHeadingAtLookahead(const nav_msgs::Path& path,
                              const double lookahead,
                              double* result) const {
    if (result == nullptr || path.poses.size() < 2U) return false;
    double traveled = 0.0;
    for (std::size_t index = 1U; index < path.poses.size(); ++index) {
      const double segment = distance(path.poses[index - 1U], path.poses[index]);
      if (segment <= 1e-6) continue;
      if (traveled + segment >= lookahead) {
        *result = heading(path.poses[index - 1U], path.poses[index]);
        return true;
      }
      traveled += segment;
    }
    *result = heading(path.poses[path.poses.size() - 2U], path.poses.back());
    return true;
  }

  bool candidateHeadingErrorLarge(const nav_msgs::Path& candidate) const {
    geometry_msgs::PoseStamped current;
    double path_heading = 0.0;
    if (!currentPose(&current) ||
        !pathHeadingAtLookahead(candidate, reorient_lookahead_distance_,
                                &path_heading))
      return false;
    const double heading_error = angleDifference(
        tf2::getYaw(current.pose.orientation), path_heading);
    return heading_error > reorient_heading_threshold_;
  }

  bool shouldReorient(const nav_msgs::Path& candidate) const {
    if (!candidateHeadingErrorLarge(candidate)) return false;
    if (!have_active_path_ || active_path_.poses.empty()) return true;
    return distance(active_path_.poses.back(), candidate.poses.back()) >=
           reorient_goal_change_distance_;
  }

  void publishStatus(const std::string& text) {
    std_msgs::String message;
    message.data = text;
    status_publisher_.publish(message);
  }

  void publishActivePath() {
    path_publisher_.publish(active_path_);
    last_active_publish_time_ = ros::Time::now();
  }

  void cancelCallback(const std_msgs::Empty::ConstPtr&) {
    // Explicit navigation cancellation is also a task-boundary signal.  In
    // particular, the exploration Region FSM publishes it when entering or
    // leaving ROOM_LOCKED.  Keeping the old latched Active Path here allowed
    // the previous COMMON/ROOM route to survive the epoch change and later be
    // selected by KEEP_ACTIVE, producing an apparent cross-wall backtrack.
    have_active_path_ = false;
    active_path_.poses.clear();
    pending_candidate_valid_ = false;
    pending_candidate_count_ = 0;
    publishHeadingAlignment(false);

    nav_msgs::Path empty;
    empty.header.stamp = ros::Time::now();
    empty.header.frame_id = global_frame_;
    path_publisher_.publish(empty);
    last_active_publish_time_ = empty.header.stamp;
    publishStatus("收到导航取消：已清除旧Active路径，等待当前任务的新安全路径");
  }

  void reissueCallback(const std_msgs::Empty::ConstPtr&) {
    if (!have_active_path_ || active_path_.poses.size() < 2U) {
      publishStatus("恢复重发请求到达，但当前没有可重放的Active路径");
      return;
    }
    if (!forwardPathSafe(active_path_, active_mode_)) {
      publishStatus("恢复重发时旧Active路径已不安全，等待A*新路径");
      return;
    }
    publishActivePath();
    publishStatus("恢复重发：重新发布当前安全Active路径给SCAN");
  }

  void publishHeadingAlignment(const bool required) {
    heading_alignment_required_ = required;
    std_msgs::Bool message;
    message.data = required;
    heading_alignment_publisher_.publish(message);
  }

  // A* may refresh the same reverse route while the controller is still
  // rotating.  Do not let an ordinary refresh clear the alignment request
  // before the robot has actually reached the release heading.
  void clearHeadingAlignmentIfAligned() {
    if (!heading_alignment_required_ || !have_active_path_ ||
        active_path_.poses.size() < 2U)
      return;
    geometry_msgs::PoseStamped current;
    double path_heading = 0.0;
    if (!currentPose(&current) ||
        !pathHeadingAtLookahead(active_path_, reorient_lookahead_distance_,
                                &path_heading))
      return;
    const double error = angleDifference(
        tf2::getYaw(current.pose.orientation), path_heading);
    if (error <= heading_alignment_release_threshold_)
      publishHeadingAlignment(false);
  }

  bool activePathCompletedByRobot(const nav_msgs::Path& candidate) const {
    if (!have_active_path_ || active_path_.poses.empty() ||
        candidate.poses.empty())
      return false;
    geometry_msgs::PoseStamped current;
    if (!currentPose(&current)) return false;
    const double distance_to_active_goal =
        distance(current, active_path_.poses.back());
    // Only drop the completed route when the incoming candidate has a
    // genuinely different endpoint.  This avoids repeatedly re-accepting the
    // same one-point route that A* may refresh after a goal has been reached.
    const double candidate_goal_change =
        distance(active_path_.poses.back(), candidate.poses.back());
    return distance_to_active_goal <= active_completion_distance_ &&
           candidate_goal_change >= active_completion_distance_;
  }

  static std::string stageName(const unsigned char stage) {
    return stage == 1U ? "SAFE" : "SOFT_FALLBACK";
  }

  bool currentPose(geometry_msgs::PoseStamped* pose) const {
    if (pose == nullptr) return false;
    try {
      const auto transform = transform_buffer_.lookupTransform(
          global_frame_, base_frame_, ros::Time(0), ros::Duration(0.15));
      pose->header = transform.header;
      pose->header.frame_id = global_frame_;
      pose->pose.position.x = transform.transform.translation.x;
      pose->pose.position.y = transform.transform.translation.y;
      pose->pose.position.z = transform.transform.translation.z;
      pose->pose.orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  std::size_t nearestIndex(const geometry_msgs::PoseStamped& pose,
                           const nav_msgs::Path& path) const {
    std::size_t best = 0U;
    double best_distance = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0U; index < path.poses.size(); ++index) {
      const double current = distance(pose, path.poses[index]);
      if (current < best_distance) {
        best_distance = current;
        best = index;
      }
    }
    return best;
  }

  std::size_t anchorIndex(const nav_msgs::Path& path,
                          const std::size_t nearest) const {
    if (path.poses.empty()) return 0U;
    double traveled = 0.0;
    std::size_t index = nearest;
    while (index + 1U < path.poses.size() && traveled < anchor_distance_) {
      traveled += distance(path.poses[index], path.poses[index + 1U]);
      ++index;
    }
    return index;
  }

  double overlapRatio(const nav_msgs::Path& old_path,
                      const nav_msgs::Path& new_path,
                      const std::size_t old_begin) const {
    if (old_path.poses.empty() || new_path.poses.empty()) return 0.0;
    const std::size_t stride =
        std::max<std::size_t>(1U, new_path.poses.size() / 64U);
    std::size_t samples = 0U;
    std::size_t overlaps = 0U;
    for (std::size_t index = 0U; index < new_path.poses.size();
         index += stride) {
      ++samples;
      double minimum = std::numeric_limits<double>::infinity();
      for (std::size_t old = old_begin; old < old_path.poses.size(); ++old)
        minimum = std::min(minimum,
                           distance(new_path.poses[index], old_path.poses[old]));
      if (minimum <= splice_search_distance_) ++overlaps;
    }
    return samples == 0U ? 0.0
                         : static_cast<double>(overlaps) / samples;
  }

  bool splice(const nav_msgs::Path& candidate, nav_msgs::Path* output,
              std::size_t* suffix_start, double* splice_cost) const {
    if (output == nullptr || !have_active_path_ || active_path_.poses.size() < 2U)
      return false;
    geometry_msgs::PoseStamped current;
    if (!currentPose(&current)) return false;
    const std::size_t old_nearest = nearestIndex(current, active_path_);
    const std::size_t old_anchor = anchorIndex(active_path_, old_nearest);
    const auto& anchor_pose = active_path_.poses[old_anchor];
    const double old_heading = heading(
        active_path_.poses[old_anchor > 0U ? old_anchor - 1U : old_anchor],
        active_path_.poses[std::min(old_anchor + 1U,
                                    active_path_.poses.size() - 1U)]);
    std::size_t best_candidate = candidate.poses.size();
    double best_score = std::numeric_limits<double>::infinity();
    const double candidate_overlap = overlapRatio(active_path_, candidate, 0U);
    for (std::size_t index = 1U; index < candidate.poses.size(); ++index) {
      const double gap = distance(anchor_pose, candidate.poses[index]);
      if (gap > splice_search_distance_) continue;
      const double new_heading = heading(
          candidate.poses[index],
          candidate.poses[std::min(index + 1U, candidate.poses.size() - 1U)]);
      const double jump = angleDifference(old_heading, new_heading);
      // Continuity terms are deliberately soft.  A 25-degree change is a
      // preferred splice, not a validity gate; a safe new route may need a
      // larger turn when exploration changes rooms or reverses direction.
      const double angle_cost =
          jump / std::max(0.05, max_splice_heading_difference_);
      const double overlap_gap = std::max(
          0.0, minimum_overlap_ratio_ - candidate_overlap);
      const double overlap_cost = (1.0 - candidate_overlap) +
          overlap_gap / std::max(0.05, minimum_overlap_ratio_);
      const double score = gap + 0.5 * angle_cost + 0.75 * overlap_cost;
      if (score < best_score) {
        best_score = score;
        best_candidate = index;
      }
    }
    if (best_candidate >= candidate.poses.size()) return false;
    if (!segmentSafe(anchor_pose, candidate.poses[best_candidate])) return false;
    if (splice_cost != nullptr) *splice_cost = best_score;
    output->header = candidate.header;
    output->poses.clear();
    output->poses.push_back(current);
    for (std::size_t index = old_nearest + 1U; index <= old_anchor; ++index)
      output->poses.push_back(active_path_.poses[index]);
    const std::size_t anchor_index = output->poses.size() - 1U;
    for (std::size_t index = best_candidate; index < candidate.poses.size();
         ++index)
      output->poses.push_back(candidate.poses[index]);
    if (suffix_start != nullptr) *suffix_start = anchor_index + 1U;
    return output->poses.size() >= 2U;
  }

  void pathCallback(const nav_msgs::Path::ConstPtr& message) {
    if (message == nullptr || message->poses.empty()) return;
    if (!startup_pose_initialized_) {
      startup_x_ = message->poses.front().pose.position.x;
      startup_y_ = message->poses.front().pose.position.y;
      startup_pose_initialized_ = true;
    }
    mode_ = inferPathMode(*message);
    nav_msgs::Path candidate = preprocessPath(*message);
    if (candidate.poses.size() < 2U || !pathSafe(candidate)) {
      publishStatus("stage=" + stageName(mode_) +
                    " 候选路径预处理后不满足安全约束");
      return;
    }
    candidate.header.frame_id = global_frame_;
    if (activePathCompletedByRobot(candidate)) {
      // The robot has already reached the old Active endpoint.  There is no
      // meaningful anchor on that exhausted route; treat the new candidate as
      // a fresh route so a nearby/new goal is not rejected by the normal
      // overlap and 25-degree stitching rules.
      have_active_path_ = false;
      active_path_.poses.clear();
      pending_candidate_valid_ = false;
      pending_candidate_count_ = 0;
      publishHeadingAlignment(false);
      publishStatus("Active路径已到达终点，接管新的候选路径");
    }
    if (have_active_path_ &&
        !forwardPathSafe(active_path_, active_mode_)) {
      // Safety always wins over hysteresis.  Once the remaining part of the
      // Active path is no longer safe, the current candidate is allowed to
      // take over immediately.
      have_active_path_ = false;
      active_path_.poses.clear();
      pending_candidate_valid_ = false;
      pending_candidate_count_ = 0;
      publishHeadingAlignment(false);
      publishStatus("Active路径前方不再安全，绕过滞回立即接管候选路径");
    }

    if (!have_active_path_) {
      int smoothing_level = 0;
      nav_msgs::Path smoothed;
      if (!smoothWithFallback(candidate, 1U, &smoothed, &smoothing_level)) {
        publishStatus("首条候选路径平滑和安全验证均失败");
        return;
      }
      const bool reorient = shouldReorient(candidate);
      active_path_ = smoothed;
      active_mode_ = mode_;
      have_active_path_ = true;
      publishHeadingAlignment(reorient);
      publishActivePath();
      publishStatus("stage=" + stageName(mode_) +
                    " 首条安全路径已原子发布，平滑等级=" +
                    std::to_string(smoothing_level));
      return;
    }

    const GoalClass goal_class = classifyGoal(active_path_, candidate);
    const bool large_reorientation = shouldReorient(candidate);
    const bool robot_off_path = robotFarFromPath(active_path_);
    const bool emergency_update = large_reorientation || robot_off_path;
    const PathSimilarity similarity =
        compareForwardPaths(active_path_, candidate);

    // A SAFE route is never replaced by an ordinary SOFT_FALLBACK refresh for
    // the same goal.  This keeps transient A* cost changes from degrading a
    // path that is already executable.
    if (!emergency_update && active_mode_ == 1U && mode_ != 1U &&
        goal_class == GoalClass::SAME) {
      pending_candidate_valid_ = false;
      pending_candidate_count_ = 0;
      publishStatus("KEEP_ACTIVE：SAFE路径优先于同目标SOFT_FALLBACK刷新");
      return;
    }

    if (!emergency_update && goal_class == GoalClass::SAME) {
      const PathQuality active_quality =
          evaluatePathQuality(active_path_, active_mode_);
      const PathQuality candidate_quality =
          evaluatePathQuality(candidate, mode_);
      const double active_score = qualityScore(active_quality);
      const double candidate_score = qualityScore(candidate_quality);
      const double benefit = active_score - candidate_score;
      const double relative_benefit =
          benefit / std::max(1e-3, std::abs(active_score));
      double switch_penalty = same_goal_switch_penalty_;
      double required_relative_benefit = min_relative_benefit_;
      if (goal_class == GoalClass::SHIFTED) {
        switch_penalty = shifted_goal_switch_penalty_;
        required_relative_benefit *= 0.5;
      } else if (goal_class == GoalClass::NEW) {
        switch_penalty = new_goal_switch_penalty_;
        required_relative_benefit *= 0.5;
      }
      if (similarity.valid) {
        switch_penalty += 0.50 * similarity.mean_lateral_deviation +
                          0.20 * similarity.max_lateral_deviation +
                          0.10 * similarity.max_heading_change;
      }
      const bool geometry_same =
          similarity.valid &&
          similarity.mean_lateral_deviation <= mean_path_deviation_threshold_ &&
          similarity.max_lateral_deviation <= max_path_deviation_threshold_ &&
          similarity.max_heading_change <= heading_change_threshold_;
      const bool utility_better =
          std::isfinite(active_score) && std::isfinite(candidate_score) &&
          benefit > switch_penalty &&
          relative_benefit > required_relative_benefit;
      if (!utility_better || (goal_class == GoalClass::SAME && geometry_same)) {
        pending_candidate_valid_ = false;
        pending_candidate_count_ = 0;
        publishStatus("KEEP_ACTIVE：候选路径收益不足或前视几何变化很小");
        return;
      }

      // Same-goal improvements need two consecutive confirmations.  A shifted
      // or new goal is accepted after the utility gate because waiting for an
      // identical endpoint would delay a legitimate task change.
      if (goal_class == GoalClass::SAME && candidate_confirmations_ > 1) {
        const geometry_msgs::PoseStamped& candidate_goal = candidate.poses.back();
        const bool same_pending =
            pending_candidate_valid_ &&
            pending_candidate_mode_ == mode_ &&
            distance(pending_candidate_goal_, candidate_goal) <=
                goal_position_change_threshold_ &&
            angleDifference(tf2::getYaw(pending_candidate_goal_.pose.orientation),
                            tf2::getYaw(candidate_goal.pose.orientation)) <=
                goal_heading_change_threshold_;
        if (same_pending) {
          ++pending_candidate_count_;
        } else {
          pending_candidate_goal_ = candidate_goal;
          pending_candidate_mode_ = mode_;
          pending_candidate_count_ = 1;
          pending_candidate_valid_ = true;
        }
        if (pending_candidate_count_ < candidate_confirmations_) {
          publishStatus("HOLD_PENDING：等待同目标候选路径连续确认");
          return;
        }
      }

      if (!last_active_publish_time_.isZero() &&
          (ros::Time::now() - last_active_publish_time_).toSec() <
              normal_min_update_interval_) {
        publishStatus("HOLD_PENDING：未达到正常路径最小更新间隔");
        return;
      }
      pending_candidate_valid_ = false;
      pending_candidate_count_ = 0;
      publishStatus("UPDATE_NORMAL：候选路径通过安全、几何和收益门槛");
    } else if (!emergency_update) {
      pending_candidate_valid_ = false;
      pending_candidate_count_ = 0;
      publishStatus("UPDATE_TASK_CHANGE：目标已变化，绕过同目标连续性滞回");
    } else {
      pending_candidate_valid_ = false;
      pending_candidate_count_ = 0;
      publishStatus("UPDATE_EMERGENCY：安全/脱轨/大角度换向绕过路径滞回");
    }

    if (goal_class != GoalClass::SAME) {
      // Continuity hysteresis is only for map refreshes of the same task.  A
      // shifted/new goal is an explicit navigation decision, so once the
      // complete candidate passed safety validation, accept it directly rather
      // than making it compete with the old route's overlap/heading score.
      int smoothing_level = 0;
      nav_msgs::Path smoothed;
      if (!smoothWithFallback(candidate, 1U, &smoothed, &smoothing_level)) {
        publishStatus("目标变化路径平滑失败，保留当前Active路径");
        return;
      }
      active_path_ = smoothed;
      active_mode_ = mode_;
      publishHeadingAlignment(candidateHeadingErrorLarge(candidate));
      publishActivePath();
      publishStatus("目标已变化，安全新路径已直接原子接管，平滑等级=" +
                    std::to_string(smoothing_level));
      return;
    }

    if (large_reorientation) {
      int smoothing_level = 0;
      nav_msgs::Path smoothed;
      if (!smoothWithFallback(candidate, 1U, &smoothed, &smoothing_level)) {
        publishStatus("大角度换向候选路径平滑失败，保留当前Active路径");
        return;
      }
      active_path_ = smoothed;
      active_mode_ = mode_;
      publishHeadingAlignment(true);
      publishActivePath();
      publishStatus("检测到大角度任务换向，Pending路径已直接原子接管，等待航向对准");
      return;
    }

    nav_msgs::Path stitched;
    std::size_t suffix_start = 0U;
    double splice_cost = std::numeric_limits<double>::infinity();
    if (splice(candidate, &stitched, &suffix_start, &splice_cost) &&
        splice_cost <= soft_splice_cost_limit_) {
      int smoothing_level = 0;
      nav_msgs::Path smoothed;
      if (!smoothWithFallback(stitched, suffix_start, &smoothed,
                              &smoothing_level)) {
        publishStatus("suffix平滑失败，保留当前Active路径");
        return;
      }
      active_path_ = smoothed;
      active_mode_ = mode_;
      clearHeadingAlignmentIfAligned();
      publishActivePath();
      publishStatus("stage=" + stageName(mode_) +
                    " Pending路径已在前视Anchor处安全拼接，平滑等级=" +
                    std::to_string(smoothing_level));
      return;
    }

    // No low-cost splice is available.  Continuity may be poor, but it must
    // not veto a route that already passed the complete safety validation.
    // Replace it atomically and let the heading-alignment channel handle a
    // genuine large reorientation.
    int smoothing_level = 0;
    nav_msgs::Path smoothed;
    if (!smoothWithFallback(candidate, 1U, &smoothed, &smoothing_level)) {
      publishStatus("重叠路径平滑失败，保留当前Active路径");
      return;
    }
    active_path_ = smoothed;
    active_mode_ = mode_;
    clearHeadingAlignmentIfAligned();
    publishActivePath();
    publishStatus("stage=" + stageName(mode_) +
                  " 拼接代价过高，安全新路径已直接原子替换，平滑等级=" +
                  std::to_string(smoothing_level));
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  std::vector<ros::Subscriber> map_subscribers_;
  ros::Subscriber floor_subscriber_;
  ros::Subscriber mode_subscriber_;
  ros::Subscriber path_subscriber_;
  ros::Subscriber reissue_subscriber_;
  ros::Subscriber cancel_subscriber_;
  ros::Publisher path_publisher_;
  ros::Publisher status_publisher_;
  ros::Publisher heading_alignment_publisher_;
  std::array<GridMap, 3> floor_maps_;
  GridMap map_;
  nav_msgs::Path active_path_;
  bool have_active_path_ = false;
  unsigned char active_mode_ = 1U;
  std::string global_frame_;
  std::string base_frame_;
  std::string input_path_topic_;
  std::string output_path_topic_;
  std::string status_topic_;
  std::string heading_alignment_topic_;
  std::string reissue_request_topic_;
  std::string cancel_topic_;
  std::array<std::string, 3> floor_map_topics_;
  std::string active_floor_topic_;
  std::string mode_topic_;
  int active_floor_ = 0;
  unsigned char mode_ = 1U;
  int safe_cost_max_ = 0;
  int soft_cost_max_ = 252;
  double startup_free_radius_ = 1.0;
  double startup_x_ = 0.0;
  double startup_y_ = 0.0;
  bool startup_pose_initialized_ = false;
  double anchor_distance_ = 0.80;
  double splice_search_distance_ = 2.50;
  double max_splice_heading_difference_degrees_ = 25.0;
  double max_splice_heading_difference_ = 25.0 * M_PI / 180.0;
  double minimum_overlap_ratio_ = 0.50;
  double soft_splice_cost_limit_ = 2.0;
  double preprocess_spacing_ = 0.10;
  double local_prune_max_length_ = 0.30;
  double smoothing_corridor_radius_ = 0.50;
  double reorient_heading_threshold_degrees_ = 85.0;
  double reorient_heading_threshold_ = 85.0 * M_PI / 180.0;
  double reorient_lookahead_distance_ = 0.80;
  double reorient_goal_change_distance_ = 1.00;
  double heading_alignment_release_threshold_degrees_ = 30.0;
  double heading_alignment_release_threshold_ = 30.0 * M_PI / 180.0;
  double active_completion_distance_ = 0.45;
  double path_compare_horizon_ = 3.0;
  double mean_path_deviation_threshold_ = 0.12;
  double max_path_deviation_threshold_ = 0.25;
  double heading_change_threshold_degrees_ = 12.0;
  double heading_change_threshold_ = 12.0 * M_PI / 180.0;
  double normal_min_update_interval_ = 1.0;
  double goal_position_change_threshold_ = 0.40;
  double goal_heading_change_threshold_degrees_ = 20.0;
  double goal_heading_change_threshold_ = 20.0 * M_PI / 180.0;
  double shifted_goal_distance_threshold_ = 1.0;
  double same_goal_switch_penalty_ = 0.25;
  double shifted_goal_switch_penalty_ = 0.15;
  double new_goal_switch_penalty_ = 0.10;
  double min_relative_benefit_ = 0.10;
  double quality_smoothness_weight_ = 0.20;
  int candidate_confirmations_ = 2;
  double emergency_off_path_distance_ = 0.60;
  ros::Time last_active_publish_time_;
  geometry_msgs::PoseStamped pending_candidate_goal_;
  unsigned char pending_candidate_mode_ = 1U;
  int pending_candidate_count_ = 0;
  bool pending_candidate_valid_ = false;
  bool heading_alignment_required_ = false;
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "global_path_manager_node");
  competition_navigation::GlobalPathManagerNode node;
  ros::spin();
  return 0;
}
