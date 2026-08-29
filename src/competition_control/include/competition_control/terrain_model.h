#ifndef COMPETITION_CONTROL_TERRAIN_MODEL_H_
#define COMPETITION_CONTROL_TERRAIN_MODEL_H_

#include <cstddef>
#include <vector>

namespace competition_control {

// source=0: Fast-LIO/历史地图；source=1: 实时深度；source=2: 其他实时融合层。
struct ElevationSample {
  double x = 0.0;
  double y = 0.0;
  double height = 0.0;
  double roughness = 0.0;
  int source = 0;
  double confidence = 1.0;
  double age = 0.0;
};

struct TerrainDetection {
  bool valid = false;
  double edge_x = 0.0;
  double height = 0.0;
  double landing_x = 0.0;
  double width = 0.0;
  double confidence = 0.0;
};

struct TerrainHeight {
  bool valid = false;
  double height = 0.0;
  double confidence = 0.0;
  int source = 0;
};

struct TerrainModelConfig {
  double resolution = 0.04;

  double minimum_detection_x = 0.30;
  double maximum_detection_x = 1.50;
  double minimum_detection_y = -0.35;
  double maximum_detection_y = 0.35;

  double minimum_step_height = 0.035;
  double maximum_step_height = 0.18;
  double minimum_platform_length = 0.10;
  double minimum_platform_width = 0.25;
  double landing_inset = 0.15;

  double maximum_roughness = 0.05;
  double minimum_sample_confidence = 0.15;
  double minimum_detection_confidence = 0.35;
  double maximum_realtime_age = 0.35;
  double maximum_map_age = 5.0;
  double height_outlier_tolerance = 0.025;
  double maximum_platform_height_mad = 0.03;

  // 地图层可补实时层的空洞，但每一个有效纵向切片都必须包含足够的
  // 实时观测，防止旧地图中的重影或孤立高点独立触发动作。
  double minimum_realtime_width = 0.12;
  // 深度相机在台阶边缘可能只有少量有效格子；覆盖率按横向跨度计算，
  // 这里仅要求实时观测参与候选，而不是要求实时点填满整个平台。
  double minimum_realtime_fraction = 0.10;
  double minimum_lateral_fill_fraction = 0.70;
  int maximum_lateral_gap_cells = 2;

  std::size_t confirmation_frames = 3;
  double temporal_edge_tolerance = 0.12;
  double temporal_height_tolerance = 0.03;
  double height_query_radius = 0.07;
};

// 无 ROS 的局部地形核心。调用 update() 输入一帧机器人局部坐标系下的
// 高程样本；连续 confirmation_frames 帧一致后才返回 valid=true。
class TerrainModel {
 public:
  explicit TerrainModel(
      const TerrainModelConfig& config = TerrainModelConfig());
  ~TerrainModel();

  TerrainDetection update(const std::vector<ElevationSample>& samples,
                          double support_plane_height);
  TerrainHeight heightAt(double x, double y) const;

  void reset();
  std::size_t confirmationCount() const { return confirmation_count_; }

 private:
  struct Cell;

  void buildCells(const std::vector<ElevationSample>& samples);
  TerrainDetection detectRaw(double support_plane_height) const;
  bool temporallyMatches(const TerrainDetection& lhs,
                         const TerrainDetection& rhs) const;

  TerrainModelConfig config_;
  std::vector<Cell> cells_;
  TerrainDetection pending_detection_;
  TerrainDetection latest_detection_;
  std::size_t confirmation_count_ = 0;
};

}  // namespace competition_control

#endif  // COMPETITION_CONTROL_TERRAIN_MODEL_H_
