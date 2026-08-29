#include <costmap_2d/costmap_layer.h>
#include <costmap_2d/costmap_math.h>
#include <costmap_2d/layered_costmap.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <utility>
#include <vector>

namespace competition_slam {

class ElevationEdgeLayer : public costmap_2d::CostmapLayer {
 public:
  ElevationEdgeLayer() = default;

  void onInitialize() override {
    ros::NodeHandle private_handle("~" + name_);
    private_handle.param<std::string>(
        "edge_topic", edge_topic_, "/competition_slam/floor_0/edge_layer");
    private_handle.param("safety_margin", safety_margin_m_, 0.30);
    safety_margin_m_ = std::max(0.0, safety_margin_m_);
    edge_subscriber_ = private_handle.subscribe(
        edge_topic_, 1, &ElevationEdgeLayer::edgeMapCallback, this);
    current_ = true;
    ROS_INFO("V1镂空边缘代价层已启动：输入=%s，安全半径=%.2fm。",
             edge_topic_.c_str(), safety_margin_m_);
  }

  void updateBounds(double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
                   double* min_x, double* min_y, double* max_x,
                   double* max_y) override {
    nav_msgs::MapMetaData edge_info;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_map_) return;
      edge_info = edge_map_.info;
    }
    if (edge_info.width == 0 || edge_info.height == 0) return;
    *min_x = std::min(*min_x, edge_info.origin.position.x);
    *min_y = std::min(*min_y, edge_info.origin.position.y);
    *max_x = std::max(
        *max_x, edge_info.origin.position.x +
                    edge_info.width * edge_info.resolution);
    *max_y = std::max(
        *max_y, edge_info.origin.position.y +
                    edge_info.height * edge_info.resolution);
  }

  void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j,
                   int max_i, int max_j) override {
    nav_msgs::MapMetaData edge_info;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edge_cells;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!has_map_) return;
      edge_info = edge_map_.info;
      edge_cells = edge_cells_;
    }
    if (edge_info.width == 0 || edge_info.height == 0 ||
        edge_info.resolution <= 0.0) {
      return;
    }
    const int radius_cells = static_cast<int>(std::ceil(
        safety_margin_m_ / edge_info.resolution));
    for (const auto& edge_cell : edge_cells) {
      const std::uint32_t row = edge_cell.second;
      const std::uint32_t column = edge_cell.first;
        const double world_x =
            edge_info.origin.position.x +
            (static_cast<double>(column) + 0.5) * edge_info.resolution;
        const double world_y =
            edge_info.origin.position.y +
            (static_cast<double>(row) + 0.5) * edge_info.resolution;
        unsigned int center_i = 0;
        unsigned int center_j = 0;
        if (!master_grid.worldToMap(world_x, world_y, center_i, center_j)) {
          continue;
        }
        const int ci = static_cast<int>(center_i);
        const int cj = static_cast<int>(center_j);
        for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
          for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
            if (dx * dx + dy * dy > radius_cells * radius_cells) continue;
            const int target_i = ci + dx;
            const int target_j = cj + dy;
            if (target_i < min_i || target_j < min_j || target_i >= max_i ||
                target_j >= max_j || target_i < 0 || target_j < 0 ||
                target_i >= static_cast<int>(master_grid.getSizeInCellsX()) ||
                target_j >= static_cast<int>(master_grid.getSizeInCellsY())) {
              continue;
            }
            master_grid.setCost(static_cast<unsigned int>(target_i),
                                static_cast<unsigned int>(target_j),
                                costmap_2d::LETHAL_OBSTACLE);
          }
        }
    }
  }

  void reset() override {
    std::lock_guard<std::mutex> lock(mutex_);
    edge_map_.data.clear();
    edge_cells_.clear();
    has_map_ = false;
    current_ = true;
  }

 private:
  void edgeMapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message) {
    if (message == nullptr || message->info.width == 0 ||
        message->info.height == 0 || message->info.resolution <= 0.0 ||
        message->data.size() !=
            static_cast<std::size_t>(message->info.width) *
                message->info.height) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    edge_map_ = *message;
    edge_cells_.clear();
    edge_cells_.reserve(message->data.size() / 100);
    for (std::uint32_t row = 0; row < message->info.height; ++row) {
      for (std::uint32_t column = 0; column < message->info.width; ++column) {
        const std::size_t index =
            static_cast<std::size_t>(row) * message->info.width + column;
        if (message->data[index] >= 100) {
          edge_cells_.emplace_back(column, row);
        }
      }
    }
    has_map_ = true;
    current_ = true;
  }

  ros::Subscriber edge_subscriber_;
  std::string edge_topic_;
  double safety_margin_m_ = 0.30;
  nav_msgs::OccupancyGrid edge_map_;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> edge_cells_;
  std::mutex mutex_;
  bool has_map_ = false;
};

}  // namespace competition_slam

PLUGINLIB_EXPORT_CLASS(competition_slam::ElevationEdgeLayer, costmap_2d::Layer)
