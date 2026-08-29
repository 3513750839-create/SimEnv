#ifndef COMPETITION_SLAM_SCAN_OCCUPANCY_GRID_H_
#define COMPETITION_SLAM_SCAN_OCCUPANCY_GRID_H_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace competition_slam {

struct ScanOccupancyGridConfig {
  double minimum_x = -15.0;
  double maximum_x = 15.0;
  double minimum_y = -4.0;
  double maximum_y = 36.5;
  double resolution = 0.03;
  bool force_free_rectangle_1_enabled = false;
  double force_free_rectangle_1_minimum_x = 0.0;
  double force_free_rectangle_1_maximum_x = 0.0;
  double force_free_rectangle_1_minimum_y = 0.0;
  double force_free_rectangle_1_maximum_y = 0.0;
  bool force_free_rectangle_2_enabled = false;
  double force_free_rectangle_2_minimum_x = 0.0;
  double force_free_rectangle_2_maximum_x = 0.0;
  double force_free_rectangle_2_minimum_y = 0.0;
  double force_free_rectangle_2_maximum_y = 0.0;
};

struct Point2d {
  double x = 0.0;
  double y = 0.0;
};

class ScanOccupancyGrid {
 public:
  explicit ScanOccupancyGrid(const ScanOccupancyGridConfig& config);

  void update(const Point2d& sensor_origin,
              const std::vector<Point2d>& obstacle_endpoints);
  void update(const Point2d& sensor_origin,
              const std::vector<Point2d>& obstacle_endpoints,
              const std::vector<Point2d>& free_endpoints);

  const std::vector<std::int8_t>& data() const { return data_; }
  std::size_t width() const { return width_; }
  std::size_t height() const { return height_; }

 private:
  bool worldToCell(double x, double y, int* column, int* row) const;
  void collectFreeRay(const Point2d& origin, const Point2d& endpoint,
                      std::vector<std::size_t>* cells) const;
  bool cellIndex(const Point2d& point, std::size_t* index) const;
  void applyFree(std::size_t index);
  void applyOccupied(std::size_t index);
  void appendForcedFreeRectangle(double minimum_x, double maximum_x,
                                 double minimum_y, double maximum_y);
  void forceFreeCells();

  ScanOccupancyGridConfig config_;
  std::size_t width_ = 0;
  std::size_t height_ = 0;
  std::vector<std::int8_t> data_;
  std::vector<std::int16_t> evidence_;
  std::vector<std::size_t> forced_free_cells_;
};

}  // namespace competition_slam

#endif  // COMPETITION_SLAM_SCAN_OCCUPANCY_GRID_H_
