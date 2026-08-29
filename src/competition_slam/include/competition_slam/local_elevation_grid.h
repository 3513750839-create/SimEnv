#ifndef COMPETITION_SLAM_LOCAL_ELEVATION_GRID_H_
#define COMPETITION_SLAM_LOCAL_ELEVATION_GRID_H_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

namespace competition_slam {

// 数值会原样写入 PointCloud2 的 source 字段，供控制器区分数据可信度。
enum class ElevationSource : std::uint8_t {
  kMap = 0,
  kCurrent = 1,
  kHistory = 2,
};

struct LocalElevationGridConfig {
  // 以机器人为中心的 3 m x 3 m 局部窗口。
  double minimum_x = -1.5;
  double maximum_x = 1.5;
  double minimum_y = -1.5;
  double maximum_y = 1.5;
  double resolution = 0.03;
  double minimum_relative_height = -0.7;
  double maximum_relative_height = 0.55;
  double height_bin_size = 0.02;
  std::size_t minimum_live_points = 3;
  std::size_t minimum_history_points = 3;
  std::size_t minimum_map_points = 1;
  std::size_t minimum_map_neighbor_cells = 3;
  std::size_t map_neighbor_radius_cells = 2;
  double maximum_map_neighbor_height_difference = 0.04;
  double history_duration = 3.0;
};

struct ElevationCell {
  double x = 0.0;
  double y = 0.0;
  double height = 0.0;
  double roughness = 0.0;
  double confidence = 0.0;
  double age = 0.0;
  std::size_t observation_count = 0;
  ElevationSource source = ElevationSource::kMap;
};

struct ElevationPoint3d {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

class LocalElevationGrid {
 public:
  explicit LocalElevationGrid(const LocalElevationGridConfig& config);

  void reset(double origin_x, double origin_y, double yaw,
             double reference_height);
  bool insertOdomPoint(double x, double y, double z,
                       ElevationSource source, double age = 0.0);

  // 带输出参数的接口允许节点复用 vector 容量，避免 10 Hz 下反复分配。
  void buildCells(std::vector<ElevationCell>* output) const;
  void buildCurrentCells(std::vector<ElevationCell>* output) const;
  std::vector<ElevationCell> buildCells() const;

  std::size_t rows() const { return rows_; }
  std::size_t columns() const { return columns_; }

 private:
  struct Sample {
    double height = 0.0;
    double age = 0.0;
  };

  struct CellSamples {
    std::vector<Sample> current;
    std::vector<Sample> history;
    std::vector<Sample> map;
  };

  struct HeightEstimate {
    double height = 0.0;
    double roughness = 0.0;
    double youngest_age = 0.0;
    std::size_t selected_count = 0;
  };

  bool representativeHeight(const std::vector<Sample>& samples,
                            HeightEstimate* estimate) const;
  bool supportedMapEstimate(std::size_t row, std::size_t column,
                            const HeightEstimate& center,
                            std::size_t* supporting_cells,
                            std::size_t* supporting_observations) const;
  ElevationCell makeCell(std::size_t row, std::size_t column,
                         const HeightEstimate& estimate,
                         ElevationSource source,
                         std::size_t observation_count,
                         std::size_t map_supporting_cells = 0) const;

  LocalElevationGridConfig config_;
  std::size_t rows_ = 0;
  std::size_t columns_ = 0;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  double reference_height_ = 0.0;
  double cos_yaw_ = 1.0;
  double sin_yaw_ = 0.0;
  std::vector<CellSamples> cells_;
};

// 持续积累的局部三维高程点云。与 LocalElevationGrid 不同，它不会把同一
// XY 格的多个高度层压成一个代表高度，也不会按时间删除；只有离开机器人
// 当前局部窗口的体素才会被清除。
class LocalElevationPointAccumulator {
 public:
  LocalElevationPointAccumulator(double voxel_size,
                                 std::size_t maximum_voxels,
                                 std::size_t ray_clear_confirm_frames = 3,
                                 std::size_t ray_clear_window_frames = 5,
                                 double ray_clear_min_relative_height = 0.08,
                                 double ray_clear_max_relative_height = 0.30,
                                 double ray_clear_range_margin = 0.10,
                                 double ray_clear_angular_tolerance_degrees = 3.0,
                                 double ray_clear_floor_band_height = 0.30,
                                 double ray_clear_floor_point_tolerance = 0.08,
                                 double ray_clear_floor_assisted_min_height = 0.10,
                                 double ray_clear_z_margin = 0.05,
                                 std::size_t ground_replace_confirm_frames = 2);

  // 相同 observation_time 的所有点属于同一帧。
  void beginObservation(double observation_time);

  // 当前射线穿过历史高点，并在更远处产生有效回波时，记录一次清除证据。
  void updateRayClearing(const ElevationPoint3d& sensor_origin,
                         const std::vector<ElevationPoint3d>& endpoints,
                         double reference_height);

  bool insertPoint(double x, double y, double z,
                   double observation_time);
  void retainWindow(double origin_x, double origin_y, double yaw,
                    double reference_height,
                    const LocalElevationGridConfig& window);
  void buildCells(double origin_x, double origin_y, double yaw,
                  double reference_height, double current_time,
                  const LocalElevationGridConfig& window,
                  std::vector<ElevationCell>* output) const;
  void clear();
  std::size_t size() const { return voxels_.size(); }

 private:
  struct VoxelKey {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const VoxelKey& other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& key) const;
  };

  struct RayBinKey {
    int azimuth = 0;
    int elevation = 0;

    bool operator==(const RayBinKey& other) const {
      return azimuth == other.azimuth && elevation == other.elevation;
    }
  };

  struct RayBinKeyHash {
    std::size_t operator()(const RayBinKey& key) const;
  };

  struct CellKey {
    std::int64_t x = 0;
    std::int64_t y = 0;

    bool operator==(const CellKey& other) const {
      return x == other.x && y == other.y;
    }
  };

  struct CellKeyHash {
    std::size_t operator()(const CellKey& key) const;
  };

  struct VoxelValue {
    double mean_x = 0.0;
    double mean_y = 0.0;
    double mean_z = 0.0;
    double height_squared_error_sum = 0.0;
    double last_observation_time = 0.0;
    std::size_t observation_count = 0;
  };

  struct RayClearCandidate {
    std::deque<std::uint64_t> frame_indices;
  };

  using GroundReplaceCandidate = RayClearCandidate;

  static bool insideWindow(double x, double y, double z,
                           double origin_x, double origin_y, double yaw,
                           double reference_height,
                           const LocalElevationGridConfig& window);

  double voxel_size_ = 0.03;
  std::size_t maximum_voxels_ = 0;
  std::size_t ray_clear_confirm_frames_ = 3;
  std::size_t ray_clear_window_frames_ = 5;
  double ray_clear_min_relative_height_ = 0.08;
  double ray_clear_max_relative_height_ = 10.0;
  double ray_clear_range_margin_ = 0.05;
  double ray_clear_angular_tolerance_radians_ = 0.0523598776;
  double ray_clear_floor_band_height_ = 0.30;
  double ray_clear_floor_point_tolerance_ = 0.08;
  double ray_clear_floor_assisted_min_height_ = 0.10;
  double ray_clear_z_margin_ = 0.05;
  std::size_t ground_replace_confirm_frames_ = 2;
  double active_observation_time_ = 0.0;
  std::uint64_t active_frame_index_ = 0;
  bool has_active_observation_ = false;
  std::unordered_map<VoxelKey, VoxelValue, VoxelKeyHash> voxels_;
  std::unordered_map<VoxelKey, RayClearCandidate, VoxelKeyHash>
      ray_clear_candidates_;
  std::unordered_map<VoxelKey, bool, VoxelKeyHash>
      ray_cleared_voxels_this_frame_;
  std::unordered_map<CellKey, GroundReplaceCandidate, CellKeyHash>
      ground_replace_candidates_;
};

}  // namespace competition_slam

#endif  // COMPETITION_SLAM_LOCAL_ELEVATION_GRID_H_
