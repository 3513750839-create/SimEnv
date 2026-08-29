#include <competition_slam/scan_occupancy_grid.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace competition_slam {

ScanOccupancyGrid::ScanOccupancyGrid(
    const ScanOccupancyGridConfig& config)
    : config_(config) {
  if (!(config_.maximum_x > config_.minimum_x) ||
      !(config_.maximum_y > config_.minimum_y) ||
      !(config_.resolution > 0.0)) {
    throw std::invalid_argument("二维激光栅格参数无效");
  }
  const auto validate_rectangle = [](const bool enabled,
                                     const double minimum_x,
                                     const double maximum_x,
                                     const double minimum_y,
                                     const double maximum_y) {
    if (enabled && (!(maximum_x > minimum_x) ||
                    !(maximum_y > minimum_y))) {
      throw std::invalid_argument("强制白色矩形参数无效");
    }
  };
  validate_rectangle(config_.force_free_rectangle_1_enabled,
                     config_.force_free_rectangle_1_minimum_x,
                     config_.force_free_rectangle_1_maximum_x,
                     config_.force_free_rectangle_1_minimum_y,
                     config_.force_free_rectangle_1_maximum_y);
  validate_rectangle(config_.force_free_rectangle_2_enabled,
                     config_.force_free_rectangle_2_minimum_x,
                     config_.force_free_rectangle_2_maximum_x,
                     config_.force_free_rectangle_2_minimum_y,
                     config_.force_free_rectangle_2_maximum_y);
  width_ = static_cast<std::size_t>(std::ceil(
      (config_.maximum_x - config_.minimum_x) / config_.resolution));
  height_ = static_cast<std::size_t>(std::ceil(
      (config_.maximum_y - config_.minimum_y) / config_.resolution));
  data_.assign(width_ * height_, -1);
  evidence_.assign(width_ * height_, 0);
  if (config_.force_free_rectangle_1_enabled) {
    appendForcedFreeRectangle(
        config_.force_free_rectangle_1_minimum_x,
        config_.force_free_rectangle_1_maximum_x,
        config_.force_free_rectangle_1_minimum_y,
        config_.force_free_rectangle_1_maximum_y);
  }
  if (config_.force_free_rectangle_2_enabled) {
    appendForcedFreeRectangle(
        config_.force_free_rectangle_2_minimum_x,
        config_.force_free_rectangle_2_maximum_x,
        config_.force_free_rectangle_2_minimum_y,
        config_.force_free_rectangle_2_maximum_y);
  }
  std::sort(forced_free_cells_.begin(), forced_free_cells_.end());
  forced_free_cells_.erase(
      std::unique(forced_free_cells_.begin(), forced_free_cells_.end()),
      forced_free_cells_.end());
  forceFreeCells();
}

void ScanOccupancyGrid::appendForcedFreeRectangle(
    const double minimum_x, const double maximum_x,
    const double minimum_y, const double maximum_y) {
  for (std::size_t row = 0; row < height_; ++row) {
    const double y = config_.minimum_y +
                     (static_cast<double>(row) + 0.5) * config_.resolution;
    if (y < minimum_y || y >= maximum_y) continue;
    for (std::size_t column = 0; column < width_; ++column) {
      const double x = config_.minimum_x +
                       (static_cast<double>(column) + 0.5) *
                           config_.resolution;
      if (x >= minimum_x && x < maximum_x) {
        forced_free_cells_.push_back(row * width_ + column);
      }
    }
  }
}

void ScanOccupancyGrid::forceFreeCells() {
  for (const std::size_t index : forced_free_cells_) {
    data_[index] = 0;
    evidence_[index] = -20;
  }
}

bool ScanOccupancyGrid::worldToCell(const double x, const double y,
                                    int* const column, int* const row) const {
  if (column == nullptr || row == nullptr || !std::isfinite(x) ||
      !std::isfinite(y) || x < config_.minimum_x ||
      x >= config_.maximum_x || y < config_.minimum_y ||
      y >= config_.maximum_y) {
    return false;
  }
  *column = static_cast<int>((x - config_.minimum_x) / config_.resolution);
  *row = static_cast<int>((y - config_.minimum_y) / config_.resolution);
  return *column >= 0 && *row >= 0 &&
         *column < static_cast<int>(width_) &&
         *row < static_cast<int>(height_);
}

void ScanOccupancyGrid::collectFreeRay(
    const Point2d& origin, const Point2d& endpoint,
    std::vector<std::size_t>* const cells) const {
  if (cells == nullptr) return;
  const double dx = endpoint.x - origin.x;
  const double dy = endpoint.y - origin.y;
  const double distance = std::hypot(dx, dy);
  if (!std::isfinite(distance) || distance <= 1e-9) return;

  const int steps = std::max(
      1, static_cast<int>(std::ceil(distance / (0.5 * config_.resolution))));
  std::size_t previous_index = data_.size();
  // 不包含障碍端点；端点在本帧结束时统一写成占用。
  for (int step = 0; step < steps; ++step) {
    const double fraction =
        static_cast<double>(step) / static_cast<double>(steps);
    int column = 0;
    int row = 0;
    if (worldToCell(origin.x + fraction * dx, origin.y + fraction * dy,
                    &column, &row)) {
      const std::size_t index =
          static_cast<std::size_t>(row) * width_ + column;
      if (index != previous_index) cells->push_back(index);
      previous_index = index;
    }
  }
}

bool ScanOccupancyGrid::cellIndex(const Point2d& point,
                                  std::size_t* const index) const {
  if (index == nullptr) return false;
  int column = 0;
  int row = 0;
  if (!worldToCell(point.x, point.y, &column, &row)) return false;
  *index = static_cast<std::size_t>(row) * width_ + column;
  return true;
}

void ScanOccupancyGrid::applyFree(const std::size_t index) {
  if (index >= data_.size()) return;
  evidence_[index] = std::max<std::int16_t>(-20, evidence_[index] - 1);
  data_[index] = evidence_[index] > 0 ? 100 : 0;
}

void ScanOccupancyGrid::applyOccupied(const std::size_t index) {
  if (index >= data_.size()) return;
  // 当前帧的真实最近回波应立即战胜此前“无回波”的自由证据；墙体则
  // 需要连续多帧无回波才会被清除，抑制 Livox 稀疏扫描造成的穿墙。
  evidence_[index] = std::min<std::int16_t>(
      20, std::max<std::int16_t>(0, evidence_[index]) + 4);
  data_[index] = 100;
}

void ScanOccupancyGrid::update(
    const Point2d& sensor_origin,
    const std::vector<Point2d>& obstacle_endpoints) {
  update(sensor_origin, obstacle_endpoints, {});
}

void ScanOccupancyGrid::update(
    const Point2d& sensor_origin,
    const std::vector<Point2d>& obstacle_endpoints,
    const std::vector<Point2d>& free_endpoints) {
  // 官方 pointcloud_to_laserscan 已经保证每个水平角只有最近障碍。
  // 同一帧每个栅格只更新一次，避免角分辨率改变证据权重。
  std::vector<std::size_t> obstacle_free_cells;
  for (const Point2d& endpoint : obstacle_endpoints) {
    collectFreeRay(sensor_origin, endpoint, &obstacle_free_cells);
  }
  for (const Point2d& endpoint : free_endpoints) {
    collectFreeRay(sensor_origin, endpoint, &obstacle_free_cells);
  }

  std::unordered_set<std::size_t> occupied_cells;
  for (const Point2d& endpoint : obstacle_endpoints) {
    std::size_t index = 0;
    if (cellIndex(endpoint, &index)) occupied_cells.insert(index);
  }
  std::unordered_set<std::size_t> free_cells(obstacle_free_cells.begin(),
                                             obstacle_free_cells.end());
  for (const std::size_t index : occupied_cells) {
    free_cells.erase(index);
  }
  for (const std::size_t index : free_cells) {
    applyFree(index);
  }
  for (const std::size_t index : occupied_cells) applyOccupied(index);
  // 白名单区域最后覆盖本帧障碍证据，保证台阶和门洞中央永久可通行。
  forceFreeCells();
}

}  // namespace competition_slam
