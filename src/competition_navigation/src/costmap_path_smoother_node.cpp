#include <costmap_2d/cost_values.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/UInt8.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace competition_navigation {

class CostmapPathSmootherNode {
 public:
  CostmapPathSmootherNode() : private_node_handle_("~") {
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
        "input_path_topic", input_path_topic_,
        "/competition_navigation/astar_path");
    private_node_handle_.param<std::string>(
        "output_path_topic", output_path_topic_,
        "/competition_navigation/smoothed_path");
    private_node_handle_.param("safe_cost_max", safe_cost_max_, 0);
    private_node_handle_.param("soft_cost_max", soft_cost_max_, 252);
    private_node_handle_.param("max_smoothing_passes", max_smoothing_passes_,
                               2);
    private_node_handle_.param("startup_free_radius", startup_free_radius_,
                               1.0);
    safe_cost_max_ = std::max(0, std::min(252, safe_cost_max_));
    soft_cost_max_ = std::max(safe_cost_max_, std::min(252, soft_cost_max_));
    max_smoothing_passes_ = std::max(0, std::min(5, max_smoothing_passes_));

    for (std::size_t floor = 0U; floor < floor_map_topics_.size(); ++floor) {
      map_subscribers_.push_back(node_handle_.subscribe<nav_msgs::OccupancyGrid>(
          floor_map_topics_[floor], 1,
          [this, floor](const nav_msgs::OccupancyGrid::ConstPtr& message) {
            mapCallback(message, floor);
          }));
    }
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 1, &CostmapPathSmootherNode::floorCallback, this);
    path_subscriber_ = node_handle_.subscribe(
        input_path_topic_, 1, &CostmapPathSmootherNode::pathCallback, this);
    mode_subscriber_ = node_handle_.subscribe(
        "/competition_navigation/astar_mode", 1,
        &CostmapPathSmootherNode::modeCallback, this);
    path_publisher_ = node_handle_.advertise<nav_msgs::Path>(
        output_path_topic_, 1, true);
    ROS_INFO("Costmap约束平滑器已启动：%s -> %s。", input_path_topic_.c_str(),
             output_path_topic_.c_str());
  }

 private:
  struct MapData {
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
    if (message == nullptr || message->info.width == 0U ||
        message->info.height == 0U || message->info.resolution <= 0.0 ||
        message->data.size() != static_cast<std::size_t>(message->info.width) *
                                      message->info.height)
      return;
    if (floor >= floor_maps_.size()) return;
    MapData& target = floor_maps_[floor];
    target.width = message->info.width;
    target.height = message->info.height;
    target.resolution = message->info.resolution;
    target.origin_x = message->info.origin.position.x;
    target.origin_y = message->info.origin.position.y;
    target.cost.resize(message->data.size());
    for (std::size_t index = 0U; index < message->data.size(); ++index)
      target.cost[index] = occupancyToCost(message->data[index]);
    if (static_cast<int>(floor) == active_floor_) {
      map_ = target;
      if (!last_path_.poses.empty()) publishSmoothed(last_path_);
    }
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr) return;
    active_floor_ = std::max(0, std::min(2, message->data));
    if (floor_maps_[static_cast<std::size_t>(active_floor_)].valid()) {
      map_ = floor_maps_[static_cast<std::size_t>(active_floor_)];
      if (!last_path_.poses.empty()) publishSmoothed(last_path_);
    }
  }

  bool worldToMap(const double x, const double y, int* mx, int* my) const {
    if (mx == nullptr || my == nullptr || !map_.valid()) return false;
    *mx = static_cast<int>(std::floor((x - map_.origin_x) / map_.resolution));
    *my = static_cast<int>(std::floor((y - map_.origin_y) / map_.resolution));
    return map_.inBounds(*mx, *my);
  }

  unsigned char costAt(const double x, const double y) const {
    int mx = 0;
    int my = 0;
    if (!worldToMap(x, y, &mx, &my)) return costmap_2d::NO_INFORMATION;
    return map_.cost[map_.index(mx, my)];
  }

  bool startupFreeWorld(const double x, const double y) const {
    if (!startup_pose_initialized_) return false;
    return std::hypot(x - startup_x_, y - startup_y_) <=
           startup_free_radius_;
  }

  bool segmentAllowed(const geometry_msgs::PoseStamped& first,
                      const geometry_msgs::PoseStamped& second,
                      const unsigned char max_cost) const {
    if (!map_.valid()) return false;
    const double dx = second.pose.position.x - first.pose.position.x;
    const double dy = second.pose.position.y - first.pose.position.y;
    const double distance = std::hypot(dx, dy);
    const int samples = std::max(
        1, static_cast<int>(std::ceil(distance / (0.5 * map_.resolution))));
    for (int sample = 0; sample <= samples; ++sample) {
      const double ratio = static_cast<double>(sample) / samples;
      const unsigned char costAtSample = costAt(
          first.pose.position.x + ratio * dx,
          first.pose.position.y + ratio * dy);
      const double sample_x = first.pose.position.x + ratio * dx;
      const double sample_y = first.pose.position.y + ratio * dy;
      if (costAtSample == costmap_2d::NO_INFORMATION &&
          startupFreeWorld(sample_x, sample_y))
        continue;
      if (costAtSample > max_cost ||
          costAtSample >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        return false;
    }
    return true;
  }

  double segmentCost(const geometry_msgs::PoseStamped& first,
                     const geometry_msgs::PoseStamped& second) const {
    const double dx = second.pose.position.x - first.pose.position.x;
    const double dy = second.pose.position.y - first.pose.position.y;
    const double distance = std::hypot(dx, dy);
    const int samples = std::max(
        1, static_cast<int>(std::ceil(distance / (0.5 * map_.resolution))));
    double result = 0.0;
    for (int sample = 1; sample <= samples; ++sample) {
      const double ratio = static_cast<double>(sample) / samples;
      const unsigned char cost = costAt(first.pose.position.x + ratio * dx,
                                        first.pose.position.y + ratio * dy);
      if (cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        return std::numeric_limits<double>::infinity();
      const double normalized = std::min(
          1.0, static_cast<double>(cost) /
                    std::max(1, soft_cost_max_));
      result += distance / samples * (1.0 + normalized * normalized);
    }
    return result;
  }

  nav_msgs::Path shortcutPath(const nav_msgs::Path& input,
                              const unsigned char max_cost) const {
    if (input.poses.size() < 3U) return input;
    std::vector<geometry_msgs::PoseStamped> output;
    output.reserve(input.poses.size());
    output.push_back(input.poses.front());
    std::size_t anchor = 0U;
    while (anchor + 1U < input.poses.size()) {
      std::size_t selected = anchor + 1U;
      for (std::size_t candidate = anchor + 2U;
           candidate < input.poses.size(); ++candidate) {
        if (!segmentAllowed(input.poses[anchor], input.poses[candidate],
                            max_cost))
          break;
        double original_cost = 0.0;
        for (std::size_t index = anchor + 1U; index <= candidate; ++index)
          original_cost += segmentCost(input.poses[index - 1U],
                                       input.poses[index]);
        const double shortcut_cost =
            segmentCost(input.poses[anchor], input.poses[candidate]);
        if (std::isfinite(shortcut_cost) && shortcut_cost <= original_cost + 1e-6)
          selected = candidate;
        else
          break;
      }
      output.push_back(input.poses[selected]);
      anchor = selected;
    }
    nav_msgs::Path result = input;
    result.poses = std::move(output);
    return result;
  }

  nav_msgs::Path localRound(const nav_msgs::Path& input,
                            const unsigned char max_cost) const {
    if (input.poses.size() < 3U) return input;
    nav_msgs::Path result = input;
    for (std::size_t index = 1U; index + 1U < input.poses.size(); ++index) {
      geometry_msgs::PoseStamped candidate = input.poses[index];
      candidate.pose.position.x =
          0.25 * input.poses[index - 1U].pose.position.x +
          0.50 * input.poses[index].pose.position.x +
          0.25 * input.poses[index + 1U].pose.position.x;
      candidate.pose.position.y =
          0.25 * input.poses[index - 1U].pose.position.y +
          0.50 * input.poses[index].pose.position.y +
          0.25 * input.poses[index + 1U].pose.position.y;
      if (!segmentAllowed(input.poses[index - 1U], candidate, max_cost) ||
          !segmentAllowed(candidate, input.poses[index + 1U], max_cost))
        continue;
      result.poses[index] = candidate;
    }
    return result;
  }

  void updateOrientations(nav_msgs::Path* path) const {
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
  }

  void publishSmoothed(const nav_msgs::Path& input) {
    if (!map_.valid() || input.poses.empty()) return;
    const unsigned char max_cost = mode_ == 1U
                                       ? static_cast<unsigned char>(safe_cost_max_)
                                       : static_cast<unsigned char>(soft_cost_max_);
    nav_msgs::Path result = shortcutPath(input, max_cost);
    for (int pass = 0; pass < max_smoothing_passes_; ++pass)
      result = localRound(result, max_cost);
    updateOrientations(&result);
    path_publisher_.publish(result);
  }

  void pathCallback(const nav_msgs::Path::ConstPtr& message) {
    if (message == nullptr) return;
    last_path_ = *message;
    if (!startup_pose_initialized_ && !last_path_.poses.empty()) {
      startup_x_ = last_path_.poses.front().pose.position.x;
      startup_y_ = last_path_.poses.front().pose.position.y;
      startup_pose_initialized_ = true;
    }
    publishSmoothed(last_path_);
  }

  void modeCallback(const std_msgs::UInt8::ConstPtr& message) {
    if (message == nullptr) return;
    mode_ = message->data;
    if (!last_path_.poses.empty()) publishSmoothed(last_path_);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::vector<ros::Subscriber> map_subscribers_;
  ros::Subscriber floor_subscriber_;
  ros::Subscriber path_subscriber_;
  ros::Subscriber mode_subscriber_;
  ros::Publisher path_publisher_;
  MapData map_;
  std::array<MapData, 3> floor_maps_;
  nav_msgs::Path last_path_;
  unsigned char mode_ = 1U;
  std::string map_topic_;
  std::array<std::string, 3> floor_map_topics_;
  std::string active_floor_topic_;
  std::string input_path_topic_;
  std::string output_path_topic_;
  int safe_cost_max_ = 0;
  int soft_cost_max_ = 252;
  int max_smoothing_passes_ = 2;
  int active_floor_ = 0;
  double startup_free_radius_ = 1.0;
  double startup_x_ = 0.0;
  double startup_y_ = 0.0;
  bool startup_pose_initialized_ = false;
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "costmap_path_smoother_node");
  competition_navigation::CostmapPathSmootherNode node;
  ros::spin();
  return 0;
}
