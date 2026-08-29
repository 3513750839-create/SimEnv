#include <competition_slam/local_elevation_grid.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <functional>

namespace competition_slam {
namespace {

constexpr double kPi = 3.14159265358979323846;

double clampUnit(const double value) {
  return std::max(0.0, std::min(1.0, value));
}

}  // namespace

LocalElevationGrid::LocalElevationGrid(
    const LocalElevationGridConfig& config)
    : config_(config) {
  if (!(config_.maximum_x > config_.minimum_x) ||
      !(config_.maximum_y > config_.minimum_y) ||
      !(config_.resolution > 0.0) || !(config_.height_bin_size > 0.0) ||
      !(config_.maximum_relative_height > config_.minimum_relative_height) ||
      config_.minimum_live_points == 0 ||
      config_.minimum_history_points == 0 ||
      config_.minimum_map_points == 0 ||
      config_.minimum_map_neighbor_cells == 0 ||
      !(config_.maximum_map_neighbor_height_difference >= 0.0) ||
      !(config_.history_duration > 0.0)) {
    throw std::invalid_argument("局部高程图参数无效");
  }
  columns_ = static_cast<std::size_t>(
      std::ceil((config_.maximum_x - config_.minimum_x) /
                config_.resolution));
  rows_ = static_cast<std::size_t>(
      std::ceil((config_.maximum_y - config_.minimum_y) /
                config_.resolution));
  cells_.resize(rows_ * columns_);
}

void LocalElevationGrid::reset(const double origin_x, const double origin_y,
                               const double yaw,
                               const double reference_height) {
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  reference_height_ = reference_height;
  cos_yaw_ = std::cos(yaw);
  sin_yaw_ = std::sin(yaw);
  for (CellSamples& cell : cells_) {
    // clear() 保留每个格子的容量，连续帧不会反复申请样本内存。
    cell.current.clear();
    cell.history.clear();
    cell.map.clear();
  }
}

bool LocalElevationGrid::insertOdomPoint(const double x, const double y,
                                         const double z,
                                         const ElevationSource source,
                                         const double age) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      !std::isfinite(age) || age < 0.0) {
    return false;
  }

  const double dx = x - origin_x_;
  const double dy = y - origin_y_;
  const double local_x = cos_yaw_ * dx + sin_yaw_ * dy;
  const double local_y = -sin_yaw_ * dx + cos_yaw_ * dy;
  const double relative_height = z - reference_height_;
  if (local_x < config_.minimum_x || local_x >= config_.maximum_x ||
      local_y < config_.minimum_y || local_y >= config_.maximum_y ||
      relative_height < config_.minimum_relative_height ||
      relative_height > config_.maximum_relative_height) {
    return false;
  }

  const std::size_t column = static_cast<std::size_t>(
      (local_x - config_.minimum_x) / config_.resolution);
  const std::size_t row = static_cast<std::size_t>(
      (local_y - config_.minimum_y) / config_.resolution);
  if (row >= rows_ || column >= columns_) {
    return false;
  }

  CellSamples& cell = cells_[row * columns_ + column];
  std::vector<Sample>* samples = nullptr;
  switch (source) {
    case ElevationSource::kCurrent:
      samples = &cell.current;
      break;
    case ElevationSource::kHistory:
      samples = &cell.history;
      break;
    case ElevationSource::kMap:
      samples = &cell.map;
      break;
  }
  if (samples == nullptr) {
    return false;
  }
  samples->push_back({z, age});
  return true;
}

bool LocalElevationGrid::representativeHeight(
    const std::vector<Sample>& samples,
    HeightEstimate* const estimate) const {
  if (samples.empty() || estimate == nullptr) {
    return false;
  }

  // 一个 4 cm XY 格可能同时包含踏面与竖直立面。选择样本最多的高度层；
  // 票数相同则选择较低层，避免把立面上缘误认为可落脚面。
  std::map<long long, std::size_t> bin_counts;
  for (const Sample& sample : samples) {
    const long long bin = static_cast<long long>(std::floor(
        (sample.height - reference_height_) / config_.height_bin_size));
    ++bin_counts[bin];
  }
  auto best = bin_counts.begin();
  for (auto candidate = std::next(bin_counts.begin());
       candidate != bin_counts.end(); ++candidate) {
    if (candidate->second > best->second) {
      best = candidate;
    }
  }

  double selected_sum = 0.0;
  double youngest_age = std::numeric_limits<double>::infinity();
  std::size_t selected_count = 0;
  for (const Sample& sample : samples) {
    const long long bin = static_cast<long long>(std::floor(
        (sample.height - reference_height_) / config_.height_bin_size));
    if (bin == best->first) {
      selected_sum += sample.height;
      youngest_age = std::min(youngest_age, sample.age);
      ++selected_count;
    }
  }
  if (selected_count == 0) {
    return false;
  }

  estimate->height = selected_sum / static_cast<double>(selected_count);
  estimate->youngest_age = youngest_age;
  estimate->selected_count = selected_count;

  // roughness 保留所有高度层的离散程度。台阶立面跨越多个高度层时，
  // 即便已选出代表高度，置信度仍会因 roughness 增大而降低。
  double squared_sum = 0.0;
  for (const Sample& sample : samples) {
    const double error = sample.height - estimate->height;
    squared_sum += error * error;
  }
  estimate->roughness =
      std::sqrt(squared_sum / static_cast<double>(samples.size()));
  return true;
}

bool LocalElevationGrid::supportedMapEstimate(
    const std::size_t row, const std::size_t column,
    const HeightEstimate& center, std::size_t* const supporting_cells,
    std::size_t* const supporting_observations) const {
  if (supporting_cells == nullptr || supporting_observations == nullptr) {
    return false;
  }
  *supporting_cells = 0;
  *supporting_observations = 0;

  const std::size_t radius = config_.map_neighbor_radius_cells;
  const std::size_t minimum_row = row > radius ? row - radius : 0;
  const std::size_t minimum_column = column > radius ? column - radius : 0;
  const std::size_t maximum_row =
      std::min(rows_ - 1, row + radius);
  const std::size_t maximum_column =
      std::min(columns_ - 1, column + radius);

  for (std::size_t neighbor_row = minimum_row;
       neighbor_row <= maximum_row; ++neighbor_row) {
    for (std::size_t neighbor_column = minimum_column;
         neighbor_column <= maximum_column; ++neighbor_column) {
      const std::vector<Sample>& samples =
          cells_[neighbor_row * columns_ + neighbor_column].map;
      if (samples.size() < config_.minimum_map_points) {
        continue;
      }
      HeightEstimate neighbor;
      if (!representativeHeight(samples, &neighbor) ||
          neighbor.selected_count < config_.minimum_map_points ||
          std::abs(neighbor.height - center.height) >
              config_.maximum_map_neighbor_height_difference) {
        continue;
      }
      ++(*supporting_cells);
      *supporting_observations += neighbor.selected_count;
    }
  }
  return *supporting_cells >= config_.minimum_map_neighbor_cells;
}

ElevationCell LocalElevationGrid::makeCell(
    const std::size_t row, const std::size_t column,
    const HeightEstimate& estimate, const ElevationSource source,
    const std::size_t observation_count,
    const std::size_t map_supporting_cells) const {
  ElevationCell result;
  const double local_x = config_.minimum_x +
                         (static_cast<double>(column) + 0.5) *
                             config_.resolution;
  const double local_y = config_.minimum_y +
                         (static_cast<double>(row) + 0.5) *
                             config_.resolution;
  result.x = origin_x_ + cos_yaw_ * local_x - sin_yaw_ * local_y;
  result.y = origin_y_ + sin_yaw_ * local_x + cos_yaw_ * local_y;
  result.height = estimate.height;
  result.roughness = estimate.roughness;
  result.age = estimate.youngest_age;
  result.observation_count = observation_count;
  result.source = source;

  const double roughness_scale = std::max(0.02, 2.0 * config_.height_bin_size);
  const double normalized_roughness = estimate.roughness / roughness_scale;
  const double surface_quality =
      1.0 / (1.0 + normalized_roughness * normalized_roughness);
  if (source == ElevationSource::kCurrent) {
    const double support = clampUnit(
        static_cast<double>(estimate.selected_count) /
        static_cast<double>(config_.minimum_live_points));
    result.confidence = support * surface_quality;
  } else if (source == ElevationSource::kHistory) {
    const double support = clampUnit(
        static_cast<double>(estimate.selected_count) /
        static_cast<double>(config_.minimum_history_points));
    const double freshness = clampUnit(
        1.0 - estimate.youngest_age / config_.history_duration);
    result.confidence = 0.85 * support * freshness * surface_quality;
  } else {
    const double support = clampUnit(
        static_cast<double>(map_supporting_cells) /
        static_cast<double>(config_.minimum_map_neighbor_cells));
    // Fast-LIO 只负责补充未知区，最高置信度明确低于实时/历史深度。
    result.confidence = 0.5 * support * surface_quality;
  }
  return result;
}

void LocalElevationGrid::buildCurrentCells(
    std::vector<ElevationCell>* const output) const {
  if (output == nullptr) {
    return;
  }
  output->clear();
  if (output->capacity() < cells_.size()) {
    output->reserve(cells_.size());
  }
  for (std::size_t row = 0; row < rows_; ++row) {
    for (std::size_t column = 0; column < columns_; ++column) {
      const std::vector<Sample>& samples =
          cells_[row * columns_ + column].current;
      if (samples.size() < config_.minimum_live_points) {
        continue;
      }
      HeightEstimate estimate;
      if (!representativeHeight(samples, &estimate) ||
          estimate.selected_count < config_.minimum_live_points) {
        continue;
      }
      output->push_back(makeCell(row, column, estimate,
                                 ElevationSource::kCurrent,
                                 estimate.selected_count));
    }
  }
}

void LocalElevationGrid::buildCells(
    std::vector<ElevationCell>* const output) const {
  if (output == nullptr) {
    return;
  }
  output->clear();
  if (output->capacity() < cells_.size()) {
    output->reserve(cells_.size());
  }
  for (std::size_t row = 0; row < rows_; ++row) {
    for (std::size_t column = 0; column < columns_; ++column) {
      const CellSamples& cell = cells_[row * columns_ + column];
      HeightEstimate estimate;

      if (cell.current.size() >= config_.minimum_live_points &&
          representativeHeight(cell.current, &estimate) &&
          estimate.selected_count >= config_.minimum_live_points) {
        output->push_back(makeCell(row, column, estimate,
                                   ElevationSource::kCurrent,
                                   estimate.selected_count));
        continue;
      }

      if (cell.history.size() >= config_.minimum_history_points &&
          representativeHeight(cell.history, &estimate) &&
          estimate.selected_count >= config_.minimum_history_points) {
        output->push_back(makeCell(row, column, estimate,
                                   ElevationSource::kHistory,
                                   estimate.selected_count));
        continue;
      }

      if (cell.map.size() < config_.minimum_map_points ||
          !representativeHeight(cell.map, &estimate) ||
          estimate.selected_count < config_.minimum_map_points) {
        continue;
      }
      std::size_t supporting_cells = 0;
      std::size_t supporting_observations = 0;
      if (!supportedMapEstimate(row, column, estimate, &supporting_cells,
                                &supporting_observations)) {
        continue;
      }
      output->push_back(makeCell(row, column, estimate,
                                 ElevationSource::kMap,
                                 supporting_observations,
                                 supporting_cells));
    }
  }
}

std::vector<ElevationCell> LocalElevationGrid::buildCells() const {
  std::vector<ElevationCell> output;
  buildCells(&output);
  return output;
}

LocalElevationPointAccumulator::LocalElevationPointAccumulator(
    const double voxel_size, const std::size_t maximum_voxels,
    const std::size_t ray_clear_confirm_frames,
    const std::size_t ray_clear_window_frames,
    const double ray_clear_min_relative_height,
    const double ray_clear_max_relative_height,
    const double ray_clear_range_margin,
    const double ray_clear_angular_tolerance_degrees,
    const double ray_clear_floor_band_height,
    const double ray_clear_floor_point_tolerance,
    const double ray_clear_floor_assisted_min_height,
    const double ray_clear_z_margin,
    const std::size_t ground_replace_confirm_frames)
    : voxel_size_(voxel_size),
      maximum_voxels_(maximum_voxels),
      ray_clear_confirm_frames_(ray_clear_confirm_frames),
      ray_clear_window_frames_(ray_clear_window_frames),
      ray_clear_min_relative_height_(ray_clear_min_relative_height),
      ray_clear_max_relative_height_(ray_clear_max_relative_height),
      ray_clear_range_margin_(ray_clear_range_margin),
      ray_clear_angular_tolerance_radians_(
          ray_clear_angular_tolerance_degrees * kPi / 180.0),
      ray_clear_floor_band_height_(ray_clear_floor_band_height),
      ray_clear_floor_point_tolerance_(ray_clear_floor_point_tolerance),
      ray_clear_floor_assisted_min_height_(
          ray_clear_floor_assisted_min_height),
      ray_clear_z_margin_(ray_clear_z_margin),
      ground_replace_confirm_frames_(ground_replace_confirm_frames) {
  if (!std::isfinite(voxel_size_) || voxel_size_ <= 0.0 ||
      maximum_voxels_ == 0 || ray_clear_confirm_frames_ == 0 ||
      ray_clear_window_frames_ == 0 ||
      ray_clear_confirm_frames_ > ray_clear_window_frames_ ||
      !std::isfinite(ray_clear_min_relative_height_) ||
      !std::isfinite(ray_clear_max_relative_height_) ||
      !std::isfinite(ray_clear_range_margin_) ||
      ray_clear_min_relative_height_ < 0.0 ||
      ray_clear_max_relative_height_ < ray_clear_min_relative_height_ ||
      ray_clear_range_margin_ < 0.0 ||
      !std::isfinite(ray_clear_floor_band_height_) ||
      !std::isfinite(ray_clear_floor_point_tolerance_) ||
      ray_clear_floor_band_height_ < ray_clear_min_relative_height_ ||
      ray_clear_floor_point_tolerance_ < 0.0 ||
      !std::isfinite(ray_clear_floor_assisted_min_height_) ||
      ray_clear_floor_assisted_min_height_ < ray_clear_min_relative_height_ ||
      ray_clear_floor_assisted_min_height_ > ray_clear_floor_band_height_ ||
      !std::isfinite(ray_clear_z_margin_) || ray_clear_z_margin_ < 0.0 ||
      ground_replace_confirm_frames_ == 0 ||
      !std::isfinite(ray_clear_angular_tolerance_radians_) ||
      ray_clear_angular_tolerance_radians_ <= 0.0 ||
      ray_clear_angular_tolerance_radians_ >= kPi) {
    throw std::invalid_argument("局部累计点云参数无效");
  }
}

std::size_t LocalElevationPointAccumulator::VoxelKeyHash::operator()(
    const VoxelKey& key) const {
  const std::size_t x = std::hash<std::int64_t>{}(key.x);
  const std::size_t y = std::hash<std::int64_t>{}(key.y);
  const std::size_t z = std::hash<std::int64_t>{}(key.z);
  return x ^ (y + 0x9e3779b9U + (x << 6U) + (x >> 2U)) ^
         (z + 0x9e3779b9U + (y << 6U) + (y >> 2U));
}

std::size_t LocalElevationPointAccumulator::RayBinKeyHash::operator()(
    const RayBinKey& key) const {
  const std::size_t azimuth = std::hash<int>{}(key.azimuth);
  const std::size_t elevation = std::hash<int>{}(key.elevation);
  return azimuth ^ (elevation + 0x9e3779b9U + (azimuth << 6U) +
                    (azimuth >> 2U));
}

std::size_t LocalElevationPointAccumulator::CellKeyHash::operator()(
    const CellKey& key) const {
  const std::size_t x = std::hash<std::int64_t>{}(key.x);
  const std::size_t y = std::hash<std::int64_t>{}(key.y);
  return x ^ (y + 0x9e3779b9U + (x << 6U) + (x >> 2U));
}

void LocalElevationPointAccumulator::beginObservation(
    const double observation_time) {
  if (!std::isfinite(observation_time) || observation_time < 0.0) {
    return;
  }
  if (has_active_observation_ &&
      observation_time == active_observation_time_) {
    return;
  }
  ++active_frame_index_;
  active_observation_time_ = observation_time;
  has_active_observation_ = true;
  ray_cleared_voxels_this_frame_.clear();

  for (auto candidate = ray_clear_candidates_.begin();
       candidate != ray_clear_candidates_.end();) {
    std::deque<std::uint64_t>& frames = candidate->second.frame_indices;
    while (!frames.empty() &&
           frames.front() + ray_clear_window_frames_ <= active_frame_index_) {
      frames.pop_front();
    }
    if (frames.empty()) {
      candidate = ray_clear_candidates_.erase(candidate);
    } else {
      ++candidate;
    }
  }
  for (auto candidate = ground_replace_candidates_.begin();
       candidate != ground_replace_candidates_.end();) {
    std::deque<std::uint64_t>& frames = candidate->second.frame_indices;
    while (!frames.empty() &&
           frames.front() + ray_clear_window_frames_ <= active_frame_index_) {
      frames.pop_front();
    }
    if (frames.empty()) {
      candidate = ground_replace_candidates_.erase(candidate);
    } else {
      ++candidate;
    }
  }
}

void LocalElevationPointAccumulator::updateRayClearing(
    const ElevationPoint3d& sensor_origin,
    const std::vector<ElevationPoint3d>& endpoints,
    const double reference_height) {
  if (!has_active_observation_ || endpoints.empty()) {
    return;
  }

  struct RayObservation {
    ElevationPoint3d direction;
    double range = 0.0;
  };

  // 用二维方位角和垂直角建立方向桶。每个桶只保留最近回波：
  // 最近回波存在时，后方回波不能证明前方墙体已经消失。
  const double bin_width = 2.0 * kPi / 180.0;
  std::unordered_map<RayBinKey, RayObservation, RayBinKeyHash> rays;
  std::unordered_map<CellKey, bool, CellKeyHash> current_ground_cells;
  std::unordered_map<CellKey, bool, CellKeyHash> current_obstacle_cells;
  for (const ElevationPoint3d& endpoint : endpoints) {
    const double dx = endpoint.x - sensor_origin.x;
    const double dy = endpoint.y - sensor_origin.y;
    const double dz = endpoint.z - sensor_origin.z;
    const double horizontal = std::hypot(dx, dy);
    const double range = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!std::isfinite(range) || range <= 0.0 || !std::isfinite(horizontal)) {
      continue;
    }
    const double azimuth = std::atan2(dy, dx);
    const double elevation = std::atan2(dz, horizontal);
    const RayBinKey key{
        static_cast<int>(std::floor((azimuth + kPi) / bin_width)),
        static_cast<int>(std::floor((elevation + kPi / 2.0) / bin_width))};
    auto found = rays.find(key);
    if (found == rays.end() || range < found->second.range) {
      const double inverse_range = 1.0 / range;
      rays[key] = RayObservation{
          ElevationPoint3d{dx * inverse_range, dy * inverse_range,
                           dz * inverse_range},
          range};
    }
    const double relative_endpoint_height = endpoint.z - reference_height;
    const CellKey cell_key{
        static_cast<std::int64_t>(std::floor(endpoint.x / voxel_size_)),
        static_cast<std::int64_t>(std::floor(endpoint.y / voxel_size_))};
    if (std::abs(relative_endpoint_height) <=
        ray_clear_floor_point_tolerance_) {
      current_ground_cells[cell_key] = true;
    }
    if (relative_endpoint_height >= ray_clear_min_relative_height_) {
      current_obstacle_cells[cell_key] = true;
    }
  }
  if (rays.empty()) {
    return;
  }

  // 当前帧重新看到同一 XY 栅格的障碍物时，立即撤销该栅格的历史清除
  // 候选；静态墙体因此不会因为之前的零星证据累计到清除阈值。
  for (const auto& item : current_obstacle_cells) {
    const CellKey& cell_key = item.first;
    ground_replace_candidates_.erase(cell_key);
    for (auto candidate = ray_clear_candidates_.begin();
         candidate != ray_clear_candidates_.end();) {
      const CellKey candidate_cell{
          candidate->first.x, candidate->first.y};
      if (candidate_cell == cell_key) {
        candidate = ray_clear_candidates_.erase(candidate);
      } else {
        ++candidate;
      }
    }
  }

  // 同一 XY 栅格连续重新看到地面，是比“远处回波”更强的清除证据。
  // 只在该帧没有重新看到障碍物时累计，避免墙脚和墙面混合时误删。
  std::vector<CellKey> ground_confirmed_cells;
  for (const auto& item : current_ground_cells) {
    const CellKey& cell_key = item.first;
    if (current_obstacle_cells.find(cell_key) !=
        current_obstacle_cells.end()) {
      continue;
    }
    GroundReplaceCandidate& candidate =
        ground_replace_candidates_[cell_key];
    if (candidate.frame_indices.empty() ||
        candidate.frame_indices.back() != active_frame_index_) {
      if (!candidate.frame_indices.empty() &&
          candidate.frame_indices.back() + 1 < active_frame_index_) {
        candidate.frame_indices.clear();
      }
      candidate.frame_indices.push_back(active_frame_index_);
    }
    if (candidate.frame_indices.size() >= ground_replace_confirm_frames_) {
      ground_confirmed_cells.push_back(cell_key);
    }
  }

  auto eraseObstacleCell = [this, &reference_height](const CellKey& cell_key) {
    for (auto voxel = voxels_.begin(); voxel != voxels_.end();) {
      const CellKey voxel_cell{voxel->first.x, voxel->first.y};
      const double relative_height =
          voxel->second.mean_z - reference_height;
      if (voxel_cell == cell_key &&
          relative_height >= ray_clear_min_relative_height_) {
        ray_clear_candidates_.erase(voxel->first);
        ray_cleared_voxels_this_frame_.erase(voxel->first);
        voxel = voxels_.erase(voxel);
      } else {
        ++voxel;
      }
    }
    ground_replace_candidates_.erase(cell_key);
  };
  for (const CellKey& cell_key : ground_confirmed_cells) {
    eraseObstacleCell(cell_key);
  }

  // 计算每个历史 XY 栅格的最高障碍点，用于三维射线穿越检查。
  std::unordered_map<CellKey, double, CellKeyHash> historical_top_z;
  for (const auto& item : voxels_) {
    const VoxelValue& value = item.second;
    if (value.mean_z - reference_height < ray_clear_min_relative_height_) {
      continue;
    }
    const CellKey cell_key{item.first.x, item.first.y};
    auto found = historical_top_z.find(cell_key);
    if (found == historical_top_z.end() || value.mean_z > found->second) {
      historical_top_z[cell_key] = value.mean_z;
    }
  }

  const double cosine_tolerance =
      std::cos(ray_clear_angular_tolerance_radians_);
  std::vector<VoxelKey> confirmed_clearances;
  confirmed_clearances.reserve(ray_clear_candidates_.size());

  for (const auto& item : voxels_) {
    const VoxelKey& key = item.first;
    const VoxelValue& value = item.second;
    if (value.last_observation_time >= active_observation_time_) {
      continue;
    }
    const double relative_height = value.mean_z - reference_height;
    if (relative_height < ray_clear_min_relative_height_ ||
        relative_height > ray_clear_max_relative_height_) {
      continue;
    }

    const double dx = value.mean_x - sensor_origin.x;
    const double dy = value.mean_y - sensor_origin.y;
    const double dz = value.mean_z - sensor_origin.z;
    const double horizontal = std::hypot(dx, dy);
    const double range = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!std::isfinite(range) || range <= 0.0 || !std::isfinite(horizontal)) {
      continue;
    }
    const double azimuth = std::atan2(dy, dx);
    const double elevation = std::atan2(dz, horizontal);
    const int azimuth_bin =
        static_cast<int>(std::floor((azimuth + kPi) / bin_width));
    const int elevation_bin =
        static_cast<int>(std::floor((elevation + kPi / 2.0) / bin_width));
    const double inverse_range = 1.0 / range;
    const ElevationPoint3d direction{dx * inverse_range, dy * inverse_range,
                                     dz * inverse_range};

    bool has_clear_evidence = false;
    for (int azimuth_offset = -1; azimuth_offset <= 1 && !has_clear_evidence;
         ++azimuth_offset) {
      for (int elevation_offset = -1;
           elevation_offset <= 1 && !has_clear_evidence;
           ++elevation_offset) {
        const RayBinKey ray_key{azimuth_bin + azimuth_offset,
                                elevation_bin + elevation_offset};
        const auto ray = rays.find(ray_key);
        if (ray == rays.end() ||
            ray->second.range <= range + ray_clear_range_margin_) {
          continue;
        }
        const double dot = direction.x * ray->second.direction.x +
                           direction.y * ray->second.direction.y +
                           direction.z * ray->second.direction.z;
        if (dot < cosine_tolerance) {
          continue;
        }
        const auto top = historical_top_z.find(
            CellKey{key.x, key.y});
        if (top == historical_top_z.end()) {
          continue;
        }
        // 计算当前最近回波对应射线在历史栅格处的 z 高度。只有
        // 射线真正穿过旧竖直障碍物的高度范围，才能作为清除证据。
        const double ray_z_at_old_cell =
            sensor_origin.z + ray->second.direction.z * range;
        const double obstacle_bottom =
            reference_height + ray_clear_min_relative_height_;
        if (ray_z_at_old_cell >= obstacle_bottom - ray_clear_z_margin_ &&
            ray_z_at_old_cell <= top->second + ray_clear_z_margin_) {
          has_clear_evidence = true;
        }
      }
    }
    if (!has_clear_evidence ||
        ray_cleared_voxels_this_frame_.find(key) !=
            ray_cleared_voxels_this_frame_.end()) {
      continue;
    }

    ray_cleared_voxels_this_frame_[key] = true;
    RayClearCandidate& candidate = ray_clear_candidates_[key];
    if (candidate.frame_indices.empty() ||
        candidate.frame_indices.back() != active_frame_index_) {
      if (!candidate.frame_indices.empty() &&
          candidate.frame_indices.back() + 1 < active_frame_index_) {
        candidate.frame_indices.clear();
      }
      candidate.frame_indices.push_back(active_frame_index_);
    }
    if (candidate.frame_indices.size() >= ray_clear_confirm_frames_) {
      confirmed_clearances.push_back(key);
    }
  }

  for (const VoxelKey& key : confirmed_clearances) {
    voxels_.erase(key);
    ray_clear_candidates_.erase(key);
  }
}

bool LocalElevationPointAccumulator::insideWindow(
    const double x, const double y, const double z,
    const double origin_x, const double origin_y, const double yaw,
    const double reference_height,
    const LocalElevationGridConfig& window) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const double dx = x - origin_x;
  const double dy = y - origin_y;
  const double local_x = cos_yaw * dx + sin_yaw * dy;
  const double local_y = -sin_yaw * dx + cos_yaw * dy;
  const double relative_height = z - reference_height;
  return local_x >= window.minimum_x && local_x < window.maximum_x &&
         local_y >= window.minimum_y && local_y < window.maximum_y &&
         relative_height >= window.minimum_relative_height &&
         relative_height <= window.maximum_relative_height;
}

bool LocalElevationPointAccumulator::insertPoint(
    const double x, const double y, const double z,
    const double observation_time) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      !std::isfinite(observation_time) || observation_time < 0.0) {
    return false;
  }
  beginObservation(observation_time);
  const VoxelKey key{
      static_cast<std::int64_t>(std::floor(x / voxel_size_)),
      static_cast<std::int64_t>(std::floor(y / voxel_size_)),
      static_cast<std::int64_t>(std::floor(z / voxel_size_))};
  auto found = voxels_.find(key);
  if (found == voxels_.end()) {
    if (voxels_.size() >= maximum_voxels_) {
      return false;
    }
    found = voxels_.emplace(key, VoxelValue()).first;
  }

  VoxelValue& value = found->second;
  ++value.observation_count;
  const double count = static_cast<double>(value.observation_count);
  const double previous_mean_z = value.mean_z;
  value.mean_x += (x - value.mean_x) / count;
  value.mean_y += (y - value.mean_y) / count;
  value.mean_z += (z - value.mean_z) / count;
  value.height_squared_error_sum +=
      (z - previous_mean_z) * (z - value.mean_z);
  value.last_observation_time = observation_time;
  return true;
}

void LocalElevationPointAccumulator::retainWindow(
    const double origin_x, const double origin_y, const double yaw,
    const double reference_height,
    const LocalElevationGridConfig& window) {
  for (auto voxel = voxels_.begin(); voxel != voxels_.end();) {
    const VoxelValue& value = voxel->second;
    if (!insideWindow(value.mean_x, value.mean_y, value.mean_z,
                      origin_x, origin_y, yaw, reference_height, window)) {
      voxel = voxels_.erase(voxel);
    } else {
      ++voxel;
    }
  }
  for (auto candidate = ray_clear_candidates_.begin();
       candidate != ray_clear_candidates_.end();) {
    if (voxels_.find(candidate->first) == voxels_.end()) {
      candidate = ray_clear_candidates_.erase(candidate);
    } else {
      ++candidate;
    }
  }
}

void LocalElevationPointAccumulator::buildCells(
    const double origin_x, const double origin_y, const double yaw,
    const double reference_height, const double current_time,
    const LocalElevationGridConfig& window,
    std::vector<ElevationCell>* const output) const {
  if (output == nullptr) return;
  output->clear();
  output->reserve(voxels_.size());
  for (const auto& item : voxels_) {
    const VoxelValue& value = item.second;
    if (!insideWindow(value.mean_x, value.mean_y, value.mean_z,
                      origin_x, origin_y, yaw, reference_height, window)) {
      continue;
    }
    ElevationCell cell;
    cell.x = value.mean_x;
    cell.y = value.mean_y;
    cell.height = value.mean_z;
    cell.observation_count = value.observation_count;
    cell.roughness = value.observation_count > 0
                         ? std::sqrt(std::max(
                               0.0, value.height_squared_error_sum /
                                        static_cast<double>(
                                            value.observation_count)))
                         : 0.0;
    cell.age = std::max(0.0, current_time - value.last_observation_time);
    cell.source = cell.age <= 1e-9 ? ElevationSource::kCurrent
                                  : ElevationSource::kHistory;
    const double support = clampUnit(
        static_cast<double>(value.observation_count) /
        static_cast<double>(window.minimum_live_points));
    const double roughness_scale =
        std::max(0.02, 2.0 * window.height_bin_size);
    const double normalized_roughness = cell.roughness / roughness_scale;
    cell.confidence = support /
                      (1.0 + normalized_roughness * normalized_roughness);
    output->push_back(cell);
  }
}

void LocalElevationPointAccumulator::clear() {
  voxels_.clear();
  ray_clear_candidates_.clear();
  ray_cleared_voxels_this_frame_.clear();
  ground_replace_candidates_.clear();
  active_observation_time_ = 0.0;
  active_frame_index_ = 0;
  has_active_observation_ = false;
}

}  // namespace competition_slam
