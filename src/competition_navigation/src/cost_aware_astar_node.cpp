#include <costmap_2d/cost_values.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/GetPlan.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Int32.h>
#include <std_msgs/UInt8.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace competition_navigation {

class CostAwareAstarNode {
 public:
  CostAwareAstarNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>("global_frame", global_frame_,
                                            "map");
    private_node_handle_.param<std::string>(
        "base_frame", base_frame_, "base");
    private_node_handle_.param<std::string>(
        "map_topic", map_topic_, "/global_costmap/costmap/costmap");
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
        "goal_topic", goal_topic_, "/move_base_simple/goal");
    private_node_handle_.param<std::string>(
        "raw_path_topic", raw_path_topic_,
        "/competition_navigation/astar_path");
    private_node_handle_.param<std::string>(
        "plan_service", plan_service_,
        "/competition_navigation/cost_aware_plan");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_,
        "/competition_navigation/cost_aware_astar_status");
    private_node_handle_.param("safe_cost_max", safe_cost_max_, 0);
    private_node_handle_.param("soft_cost_max", soft_cost_max_, 252);
    private_node_handle_.param("soft_penalty_weight", soft_penalty_weight_,
                               10.0);
    private_node_handle_.param("soft_penalty_power", soft_penalty_power_, 2.0);
    private_node_handle_.param("turn_penalty_weight", turn_penalty_weight_,
                               0.50);
    private_node_handle_.param("reverse_start_penalty", reverse_start_penalty_,
                               0.0);
    private_node_handle_.param("reverse_start_angle_degrees",
                               reverse_start_angle_degrees_, 90.0);
    private_node_handle_.param("allow_unknown", allow_unknown_, false);
    private_node_handle_.param("goal_search_radius", goal_search_radius_,
                               0.30);
    private_node_handle_.param("startup_free_radius", startup_free_radius_,
                               1.0);

    safe_cost_max_ = std::max(0, std::min(252, safe_cost_max_));
    soft_cost_max_ = std::max(safe_cost_max_, std::min(252, soft_cost_max_));
    soft_penalty_weight_ = std::max(0.0, soft_penalty_weight_);
    soft_penalty_power_ = std::max(1.0, soft_penalty_power_);
    turn_penalty_weight_ = std::max(0.0, turn_penalty_weight_);
    reverse_start_penalty_ = std::max(0.0, reverse_start_penalty_);
    reverse_start_angle_ = std::max(
        0.0, std::min(M_PI, reverse_start_angle_degrees_ * M_PI / 180.0));
    goal_search_radius_ = std::max(0.0, goal_search_radius_);

    for (std::size_t floor = 0U; floor < floor_map_topics_.size(); ++floor) {
      map_subscribers_.push_back(node_handle_.subscribe<nav_msgs::OccupancyGrid>(
          floor_map_topics_[floor], 1,
          [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
            mapCallback(message, floor);
          }));
    }
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 1, &CostAwareAstarNode::floorCallback, this);
    goal_subscriber_ = node_handle_.subscribe(
        goal_topic_, 2, &CostAwareAstarNode::goalCallback, this);
    raw_path_publisher_ = node_handle_.advertise<nav_msgs::Path>(
        raw_path_topic_, 1, true);
    mode_publisher_ = node_handle_.advertise<std_msgs::UInt8>(
        "/competition_navigation/astar_mode", 1, true);
    status_publisher_ = node_handle_.advertise<std_msgs::String>(
        status_topic_, 1, true);
    plan_service_server_ = node_handle_.advertiseService(
        plan_service_, &CostAwareAstarNode::planServiceCallback, this);

    publishStatus("等待全局代价地图和目标");
    ROS_INFO("Cost-aware A* 已启动：map=%s goal=%s safe<=%d soft<=%d "
             "turn=%.2f reverse=%.2f@%.0fdeg。",
             map_topic_.c_str(), goal_topic_.c_str(), safe_cost_max_,
             soft_cost_max_, turn_penalty_weight_, reverse_start_penalty_,
             reverse_start_angle_degrees_);
  }

 private:
  struct GridMap {
    unsigned int width = 0U;
    unsigned int height = 0U;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::string frame_id;
    ros::Time stamp;
    std::vector<unsigned char> cost;

    bool valid() const {
      return width > 0U && height > 0U && resolution > 0.0 &&
             cost.size() == static_cast<std::size_t>(width) * height;
    }
    std::size_t index(const int x, const int y) const {
      return static_cast<std::size_t>(y) * width +
             static_cast<std::size_t>(x);
    }
    bool inBounds(const int x, const int y) const {
      return x >= 0 && y >= 0 && x < static_cast<int>(width) &&
             y < static_cast<int>(height);
    }
  };

  struct QueueEntry {
    double f = 0.0;
    std::size_t index = 0U;
    bool operator<(const QueueEntry& other) const { return f > other.f; }
  };

  static constexpr int kDirectionCount = 8;
  static constexpr int kParentDirectionMask = 0x07;
  static constexpr int kParentRotationBit = 0x08;

  static double wrapAngle(const double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  static double angleDifference(const double first, const double second) {
    return std::abs(wrapAngle(first - second));
  }

  static double directionYaw(const int direction) {
    return static_cast<double>(direction) * M_PI / 4.0;
  }

  static int nearestDirection(const double yaw) {
    int direction = static_cast<int>(std::lround(wrapAngle(yaw) /
                                                 (M_PI / 4.0)));
    direction %= kDirectionCount;
    if (direction < 0) direction += kDirectionCount;
    return direction;
  }

  static double scoreTolerance(const double score) {
    // g_score is intentionally float to keep the 8-heading search below
    // roughly 55 MB on the 1000 x 1350 global map.  Comparisons therefore
    // need a float-scale tolerance; a double epsilon can discard a freshly
    // inserted state solely because of float rounding.
    return 1e-6 * std::max(1.0, std::abs(score));
  }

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

  void publishStatus(const std::string& text) {
    std_msgs::String message;
    message.data = text;
    status_publisher_.publish(message);
  }

  bool transformPose(const geometry_msgs::PoseStamped& input,
                     geometry_msgs::PoseStamped* output) const {
    if (output == nullptr) return false;
    geometry_msgs::PoseStamped source = input;
    if (source.header.frame_id.empty()) source.header.frame_id = global_frame_;
    if (source.header.stamp.isZero()) source.header.stamp = ros::Time(0);
    if (source.header.frame_id == global_frame_) {
      *output = source;
      output->header.frame_id = global_frame_;
      return true;
    }
    try {
      transform_buffer_.transform(source, *output, global_frame_,
                                  ros::Duration(0.2));
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0, "A*目标无法从 %s 转换到 %s：%s",
                        source.header.frame_id.c_str(), global_frame_.c_str(),
                        exception.what());
      return false;
    }
  }

  bool currentPose(geometry_msgs::PoseStamped* pose) const {
    if (pose == nullptr) return false;
    try {
      const auto transform = transform_buffer_.lookupTransform(
          global_frame_, base_frame_, ros::Time(0), ros::Duration(0.2));
      pose->header = transform.header;
      pose->header.frame_id = global_frame_;
      pose->pose.position.x = transform.transform.translation.x;
      pose->pose.position.y = transform.transform.translation.y;
      pose->pose.position.z = transform.transform.translation.z;
      pose->pose.orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0, "A*无法获取 %s 到 %s 的当前位姿：%s",
                        global_frame_.c_str(), base_frame_.c_str(),
                        exception.what());
      return false;
    }
  }

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message,
                   const std::size_t floor) {
    if (message == nullptr || message->info.width == 0U ||
        message->info.height == 0U || message->info.resolution <= 0.0 ||
        message->data.size() != static_cast<std::size_t>(message->info.width) *
                                      message->info.height) {
      publishStatus("收到无效全局代价地图");
      return;
    }
    if (floor >= floor_maps_.size()) return;
    GridMap& target = floor_maps_[floor];
    target.width = message->info.width;
    target.height = message->info.height;
    target.resolution = message->info.resolution;
    target.origin_x = message->info.origin.position.x;
    target.origin_y = message->info.origin.position.y;
    target.frame_id = message->header.frame_id.empty() ? global_frame_
                                                         : message->header.frame_id;
    target.stamp = message->header.stamp;
    target.cost.resize(message->data.size());
    for (std::size_t index = 0U; index < message->data.size(); ++index)
      target.cost[index] = occupancyToCost(message->data[index]);

    if (static_cast<int>(floor) == active_floor_) {
      map_ = target;
      if (!startup_pose_initialized_) {
        geometry_msgs::PoseStamped initial_pose;
        if (currentPose(&initial_pose)) {
          startup_x_ = initial_pose.pose.position.x;
          startup_y_ = initial_pose.pose.position.y;
          startup_pose_initialized_ = true;
        }
      }
      if (have_goal_) planAndPublish(goal_);
    }
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr) return;
    active_floor_ = std::max(0, std::min(2, message->data));
    if (floor_maps_[static_cast<std::size_t>(active_floor_)].valid()) {
      map_ = floor_maps_[static_cast<std::size_t>(active_floor_)];
      if (have_goal_) planAndPublish(goal_);
    }
  }

  bool worldToMap(const double x, const double y, int* mx, int* my) const {
    if (mx == nullptr || my == nullptr || !map_.valid()) return false;
    *mx = static_cast<int>(std::floor((x - map_.origin_x) / map_.resolution));
    *my = static_cast<int>(std::floor((y - map_.origin_y) / map_.resolution));
    return map_.inBounds(*mx, *my);
  }

  void mapToWorld(const int mx, const int my, double* x, double* y) const {
    *x = map_.origin_x + (static_cast<double>(mx) + 0.5) * map_.resolution;
    *y = map_.origin_y + (static_cast<double>(my) + 0.5) * map_.resolution;
  }

  bool startupFreeWorld(const double x, const double y) const {
    if (!startup_pose_initialized_) return false;
    return std::hypot(x - startup_x_, y - startup_y_) <=
           startup_free_radius_;
  }

  bool cellAllowed(const unsigned char cost, const bool strict,
                   const double world_x, const double world_y) const {
    if (cost == costmap_2d::NO_INFORMATION)
      return allow_unknown_ || startupFreeWorld(world_x, world_y);
    if (cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return false;
    return strict ? cost <= safe_cost_max_ : cost <= soft_cost_max_;
  }

  double traversalCost(const unsigned char cost, const bool strict) const {
    if (strict || cost <= safe_cost_max_) return 1.0;
    const double denominator = std::max(
        1.0, static_cast<double>(soft_cost_max_ - safe_cost_max_));
    const double normalized = std::min(
        1.0, static_cast<double>(cost - safe_cost_max_) / denominator);
    return 1.0 + soft_penalty_weight_ *
                       std::pow(normalized, soft_penalty_power_);
  }

  bool segmentAllowed(const double x0, const double y0, const double x1,
                      const double y1, const bool strict) const {
    const double distance = std::hypot(x1 - x0, y1 - y0);
    const int samples = std::max(
        1, static_cast<int>(std::ceil(distance / (0.5 * map_.resolution))));
    for (int sample = 0; sample <= samples; ++sample) {
      const double ratio = static_cast<double>(sample) / samples;
      int mx = 0;
      int my = 0;
      if (!worldToMap(x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0), &mx,
                      &my) ||
          !cellAllowed(map_.cost[map_.index(mx, my)], strict,
                       x0 + ratio * (x1 - x0), y0 + ratio * (y1 - y0))) {
        return false;
      }
    }
    return true;
  }

  bool nearestAllowedCell(const int requested_x, const int requested_y,
                          const bool strict, int* result_x,
                          int* result_y) const {
    if (result_x == nullptr || result_y == nullptr) return false;
    const int radius = static_cast<int>(std::ceil(
        goal_search_radius_ / std::max(1e-6, map_.resolution)));
    double best = std::numeric_limits<double>::infinity();
    bool found = false;
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        const int x = requested_x + dx;
        const int y = requested_y + dy;
        double world_x = 0.0;
        double world_y = 0.0;
        if (!map_.inBounds(x, y)) continue;
        mapToWorld(x, y, &world_x, &world_y);
        if (!cellAllowed(map_.cost[map_.index(x, y)], strict, world_x,
                         world_y))
          continue;
        const double distance = std::hypot(dx, dy);
        if (distance < best) {
          best = distance;
          *result_x = x;
          *result_y = y;
          found = true;
        }
      }
    }
    return found;
  }

  bool runAstar(const geometry_msgs::PoseStamped& start,
                const geometry_msgs::PoseStamped& goal, const bool strict,
                nav_msgs::Path* output) const {
    if (output == nullptr || !map_.valid()) return false;
    int start_x = 0;
    int start_y = 0;
    int requested_goal_x = 0;
    int requested_goal_y = 0;
    if (!worldToMap(start.pose.position.x, start.pose.position.y, &start_x,
                    &start_y) ||
        !worldToMap(goal.pose.position.x, goal.pose.position.y,
                    &requested_goal_x, &requested_goal_y)) {
      ROS_WARN_THROTTLE(2.0, "A*起点或目标超出当前全局代价地图。");
      return false;
    }
    if (!cellAllowed(map_.cost[map_.index(start_x, start_y)], strict,
                     start.pose.position.x, start.pose.position.y)) {
      ROS_WARN_THROTTLE(2.0, "A*起点不满足当前阶段的代价地图安全约束。");
      return false;
    }
    int goal_x = 0;
    int goal_y = 0;
    if (!nearestAllowedCell(requested_goal_x, requested_goal_y, strict, &goal_x,
                            &goal_y)) {
      ROS_WARN_THROTTLE(2.0, "A*目标附近没有满足当前阶段的可行栅格。");
      return false;
    }

    // Arrival direction is part of the search state.  Without it, reaching
    // the same cell from the front and from behind shares one g-score, so the
    // start quaternion cannot influence route selection and turn penalties
    // are mathematically inconsistent.
    const std::size_t cell_count = map_.cost.size();
    const std::size_t state_count =
        cell_count * static_cast<std::size_t>(kDirectionCount);
    const float infinity = std::numeric_limits<float>::infinity();
    std::vector<float> g_score(state_count, infinity);
    // One byte stores the previous direction (low three bits) and whether the
    // transition was an in-place rotation (bit three).  This keeps the
    // 8-heading state space practical on the 3 cm global map.
    std::vector<std::int8_t> parent_code(state_count, -1);
    std::priority_queue<QueueEntry> open;
    const auto cellIndex = [this](const int x, const int y) {
      return map_.index(x, y);
    };
    const auto heuristic = [this, goal_x, goal_y](const int x, const int y) {
      return std::hypot(static_cast<double>(goal_x - x),
                        static_cast<double>(goal_y - y)) * map_.resolution;
    };

    const auto stateIndex = [](const std::size_t cell, const int direction) {
      return cell * static_cast<std::size_t>(kDirectionCount) +
             static_cast<std::size_t>(direction);
    };
    const auto stateCell = [](const std::size_t state) {
      return state / static_cast<std::size_t>(kDirectionCount);
    };
    const auto stateDirection = [](const std::size_t state) {
      return static_cast<int>(state %
                              static_cast<std::size_t>(kDirectionCount));
    };
    constexpr int directions[kDirectionCount][2] = {
        {1, 0}, {1, 1}, {0, 1}, {-1, 1},
        {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};
    const std::size_t start_cell = cellIndex(start_x, start_y);
    const std::size_t goal_cell = cellIndex(goal_x, goal_y);
    const double start_yaw = tf2::getYaw(start.pose.orientation);
    const int start_direction = nearestDirection(start_yaw);
    const std::size_t start_state = stateIndex(start_cell, start_direction);
    std::size_t goal_state = state_count;
    g_score[start_state] = 0.0;
    open.push({heuristic(start_x, start_y), start_state});
    while (!open.empty()) {
      const QueueEntry current = open.top();
      open.pop();
      const std::size_t current_cell = stateCell(current.index);
      const int current_x = static_cast<int>(current_cell % map_.width);
      const int current_y = static_cast<int>(current_cell / map_.width);
      const double expected_f = g_score[current.index] +
                                heuristic(current_x, current_y);
      if (current.f > expected_f + scoreTolerance(expected_f)) continue;
      if (current_cell == goal_cell) {
        goal_state = current.index;
        break;
      }
      const int current_direction = stateDirection(current.index);

      // Rotate in place by one 45-degree heading bin.  Modelling rotation as
      // a real transition lets a target behind the robot retain the shortest
      // geometric route: the planner pays the turn cost and the path manager
      // requests ALIGN, instead of inventing a loop merely to avoid a costly
      // first backward step.
      for (const int delta : {-1, 1}) {
        const int next_direction =
            (current_direction + delta + kDirectionCount) % kDirectionCount;
        const std::size_t next_state =
            stateIndex(current_cell, next_direction);
        const double from_yaw =
            current.index == start_state ? start_yaw
                                         : directionYaw(current_direction);
        const double rotation =
            angleDifference(from_yaw, directionYaw(next_direction));
        const double tentative =
            static_cast<double>(g_score[current.index]) +
            turn_penalty_weight_ * rotation;
        if (tentative + scoreTolerance(tentative) >= g_score[next_state])
          continue;
        g_score[next_state] = static_cast<float>(tentative);
        parent_code[next_state] = static_cast<std::int8_t>(
            current_direction | kParentRotationBit);
        open.push({tentative + heuristic(current_x, current_y), next_state});
      }

      // Translation follows the state's heading.  Direction changes happen
      // through the rotation transitions above, so every positional segment
      // and its stored heading remain consistent.
      const int next_x = current_x + directions[current_direction][0];
      const int next_y = current_y + directions[current_direction][1];
      if (map_.inBounds(next_x, next_y)) {
        const unsigned char next_cost = map_.cost[map_.index(next_x, next_y)];
        double current_world_x = 0.0;
        double current_world_y = 0.0;
        double next_world_x = 0.0;
        double next_world_y = 0.0;
        mapToWorld(current_x, current_y, &current_world_x, &current_world_y);
        mapToWorld(next_x, next_y, &next_world_x, &next_world_y);
        if (cellAllowed(next_cost, strict, next_world_x, next_world_y) &&
            segmentAllowed(current_world_x, current_world_y, next_world_x,
                           next_world_y, strict)) {
          const double step = std::hypot(
              static_cast<double>(directions[current_direction][0]),
              static_cast<double>(directions[current_direction][1])) *
              map_.resolution;
          const double exact_start_alignment =
              current.index == start_state
                  ? turn_penalty_weight_ * angleDifference(
                        start_yaw, directionYaw(current_direction))
                  : 0.0;
          const double reverse_penalty =
              current_cell == start_cell &&
                      angleDifference(start_yaw,
                                      directionYaw(current_direction)) >
                          reverse_start_angle_
                  ? reverse_start_penalty_
                  : 0.0;
          const double tentative =
              static_cast<double>(g_score[current.index]) +
              step * traversalCost(next_cost, strict) +
              exact_start_alignment + reverse_penalty;
          const std::size_t next_state = stateIndex(
              cellIndex(next_x, next_y), current_direction);
          if (tentative + scoreTolerance(tentative) < g_score[next_state]) {
            g_score[next_state] = static_cast<float>(tentative);
            parent_code[next_state] =
                static_cast<std::int8_t>(current_direction);
            open.push({tentative + heuristic(next_x, next_y), next_state});
          }
        }
      }
    }
    if (goal_state == state_count || !std::isfinite(g_score[goal_state])) {
      ROS_WARN_THROTTLE(2.0,
                        "朝向感知 A*搜索耗尽，未找到可行目标状态。");
      return false;
    }

    std::vector<std::size_t> states;
    for (std::size_t index = goal_state; index != state_count;) {
      states.push_back(index);
      if (index == start_state) break;
      const std::size_t cell = stateCell(index);
      const int direction = stateDirection(index);
      const int code = parent_code[index];
      if (code < 0) {
        ROS_ERROR("A*回溯失败：状态缺少父方向。");
        return false;
      }
      const int previous_direction = code & kParentDirectionMask;
      const bool rotation = (code & kParentRotationBit) != 0;
      const int x = static_cast<int>(cell % map_.width) -
                    (rotation ? 0 : directions[direction][0]);
      const int y = static_cast<int>(cell / map_.width) -
                    (rotation ? 0 : directions[direction][1]);
      if (!map_.inBounds(x, y)) {
        ROS_ERROR("A*回溯失败：父栅格超出地图。");
        return false;
      }
      index = stateIndex(cellIndex(x, y), previous_direction);
    }
    if (states.empty() || states.back() != start_state) {
      ROS_ERROR("A*回溯失败：状态链未回到起点。");
      return false;
    }
    std::reverse(states.begin(), states.end());

    output->header.frame_id = global_frame_;
    output->header.stamp = ros::Time::now();
    output->poses.clear();
    output->poses.push_back(start);
    std::size_t previous_cell = start_cell;
    for (std::size_t position = 1U; position + 1U < states.size(); ++position) {
      const std::size_t cell = stateCell(states[position]);
      if (cell == previous_cell) continue;
      const int x = static_cast<int>(cell % map_.width);
      const int y = static_cast<int>(cell / map_.width);
      geometry_msgs::PoseStamped pose = start;
      mapToWorld(x, y, &pose.pose.position.x, &pose.pose.position.y);
      pose.header = output->header;
      output->poses.push_back(pose);
      previous_cell = cell;
    }
    geometry_msgs::PoseStamped exact_goal = goal;
    exact_goal.header = output->header;
    double goal_cell_x = 0.0;
    double goal_cell_y = 0.0;
    mapToWorld(goal_x, goal_y, &goal_cell_x, &goal_cell_y);
    const geometry_msgs::PoseStamped& previous = output->poses.back();
    if (!segmentAllowed(previous.pose.position.x, previous.pose.position.y,
                        exact_goal.pose.position.x,
                        exact_goal.pose.position.y, strict)) {
      exact_goal.pose.position.x = goal_cell_x;
      exact_goal.pose.position.y = goal_cell_y;
    }
    output->poses.push_back(exact_goal);

    // This planner searches a 2-D costmap.  Do not mix the current base_link
    // height into intermediate cells while leaving the goal at floor height;
    // downstream resampling would turn that mismatch into a fictitious 3-D
    // ramp.  Keep the complete global route on the goal's active-floor plane.
    const double planar_path_z = goal.pose.position.z;
    for (auto& pose : output->poses)
      pose.pose.position.z = planar_path_z;

    for (std::size_t index = 1U; index < output->poses.size(); ++index) {
      const double yaw = std::atan2(
          output->poses[index].pose.position.y -
              output->poses[index - 1U].pose.position.y,
          output->poses[index].pose.position.x -
              output->poses[index - 1U].pose.position.x);
      output->poses[index - 1U].pose.orientation.z = std::sin(0.5 * yaw);
      output->poses[index - 1U].pose.orientation.w = std::cos(0.5 * yaw);
    }
    return true;
  }

  bool makePlan(const geometry_msgs::PoseStamped& requested_start,
                const geometry_msgs::PoseStamped& requested_goal,
                nav_msgs::Path* output, std_msgs::UInt8* mode) {
    if (output == nullptr) return false;
    if (!map_.valid()) {
      ROS_WARN_THROTTLE(2.0, "A*请求被拒绝：全局代价地图尚未就绪。");
      return false;
    }
    geometry_msgs::PoseStamped start;
    if (requested_start.header.frame_id.empty()) {
      if (!currentPose(&start)) return false;
    } else if (!transformPose(requested_start, &start)) {
      return false;
    }
    if (!startup_pose_initialized_) {
      startup_x_ = start.pose.position.x;
      startup_y_ = start.pose.position.y;
      startup_pose_initialized_ = true;
    }
    geometry_msgs::PoseStamped goal;
    if (!transformPose(requested_goal, &goal)) return false;
    if (runAstar(start, goal, true, output)) {
      if (mode) mode->data = 1U;
      return true;
    }
    if (runAstar(start, goal, false, output)) {
      if (mode) mode->data = 2U;
      return true;
    }
    return false;
  }

  void publishPlan(const nav_msgs::Path& path, const std_msgs::UInt8& mode) {
    raw_path_publisher_.publish(path);
    mode_publisher_.publish(mode);
  }

  void planAndPublish(const geometry_msgs::PoseStamped& goal) {
    nav_msgs::Path path;
    std_msgs::UInt8 mode;
    if (!makePlan(geometry_msgs::PoseStamped(), goal, &path, &mode)) {
      publishStatus("两阶段 A* 均无可行路径，保留上一条候选路径");
      return;
    }
    publishPlan(path, mode);
    publishStatus(mode.data == 1U ? "Stage 1 安全路径已生成"
                                  : "Stage 1 无路，Stage 2 窄通道回退路径已生成");
  }

  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
    if (message == nullptr) return;
    geometry_msgs::PoseStamped goal;
    if (!transformPose(*message, &goal)) return;
    if (goal.pose.orientation.w == 0.0 && goal.pose.orientation.x == 0.0 &&
        goal.pose.orientation.y == 0.0 && goal.pose.orientation.z == 0.0)
      goal.pose.orientation.w = 1.0;
    goal_ = goal;
    have_goal_ = true;
    if (map_.valid()) planAndPublish(goal_);
  }

  bool planServiceCallback(nav_msgs::GetPlan::Request& request,
                           nav_msgs::GetPlan::Response& response) {
    nav_msgs::Path path;
    std_msgs::UInt8 mode;
    if (!makePlan(request.start, request.goal, &path, &mode)) {
      response.plan = nav_msgs::Path();
      return false;
    }
    response.plan = path;
    return true;
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  std::vector<ros::Subscriber> map_subscribers_;
  ros::Subscriber floor_subscriber_;
  ros::Subscriber goal_subscriber_;
  ros::Publisher raw_path_publisher_;
  ros::Publisher mode_publisher_;
  ros::Publisher status_publisher_;
  ros::ServiceServer plan_service_server_;
  GridMap map_;
  std::array<GridMap, 3> floor_maps_;
  geometry_msgs::PoseStamped goal_;
  bool have_goal_ = false;
  std::string global_frame_;
  std::string base_frame_;
  std::string map_topic_;
  std::array<std::string, 3> floor_map_topics_;
  std::string active_floor_topic_;
  std::string goal_topic_;
  std::string raw_path_topic_;
  std::string plan_service_;
  std::string status_topic_;
  int safe_cost_max_ = 0;
  int soft_cost_max_ = 252;
  double soft_penalty_weight_ = 10.0;
  double soft_penalty_power_ = 2.0;
  double turn_penalty_weight_ = 0.50;
  double reverse_start_penalty_ = 0.0;
  double reverse_start_angle_degrees_ = 90.0;
  double reverse_start_angle_ = M_PI / 2.0;
  bool allow_unknown_ = false;
  double goal_search_radius_ = 0.30;
  double startup_free_radius_ = 1.0;
  double startup_x_ = 0.0;
  double startup_y_ = 0.0;
  bool startup_pose_initialized_ = false;
  int active_floor_ = 0;
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "cost_aware_astar_node");
  competition_navigation::CostAwareAstarNode node;
  ros::spin();
  return 0;
}
