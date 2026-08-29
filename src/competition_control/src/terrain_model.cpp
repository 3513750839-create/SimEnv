#include <competition_control/terrain_model.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace competition_control {
namespace {

constexpr double kIndexEpsilon = 1e-9;

bool finiteSample(const ElevationSample& sample) {
  return std::isfinite(sample.x) && std::isfinite(sample.y) &&
         std::isfinite(sample.height) && std::isfinite(sample.roughness) &&
         std::isfinite(sample.confidence) && std::isfinite(sample.age);
}

bool isRealtimeSource(const int source) {
  return source == 1 || source == 2;
}

double clamp01(const double value) {
  return std::max(0.0, std::min(1.0, value));
}

double median(std::vector<double> values) {
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  return values.size() % 2 == 0
             ? 0.5 * (values[middle - 1] + values[middle])
             : values[middle];
}

double medianAbsoluteDeviation(const std::vector<double>& values,
                               const double center) {
  std::vector<double> errors;
  errors.reserve(values.size());
  for (const double value : values) {
    errors.push_back(std::abs(value - center));
  }
  return median(std::move(errors));
}

struct GridKey {
  int x = 0;
  int y = 0;

  bool operator<(const GridKey& other) const {
    return x < other.x || (x == other.x && y < other.y);
  }
};

}  // namespace

struct TerrainModel::Cell {
  double x = 0.0;
  double y = 0.0;
  double height = 0.0;
  double roughness = 0.0;
  double confidence = 0.0;
  double age = 0.0;
  int source = 0;

  bool realtime() const { return isRealtimeSource(source); }
};

TerrainModel::TerrainModel(const TerrainModelConfig& config)
    : config_(config) {
  if (!(config_.resolution > 0.0) ||
      !(config_.maximum_detection_x > config_.minimum_detection_x) ||
      !(config_.maximum_detection_y > config_.minimum_detection_y) ||
      !(config_.maximum_step_height > config_.minimum_step_height) ||
      !(config_.minimum_platform_length > 0.0) ||
      !(config_.minimum_platform_width > 0.0) ||
      !(config_.maximum_realtime_age > 0.0) ||
      !(config_.maximum_map_age > 0.0) ||
      config_.confirmation_frames == 0 ||
      config_.maximum_lateral_gap_cells < 0) {
    throw std::invalid_argument("invalid terrain model configuration");
  }
}

TerrainModel::~TerrainModel() = default;

void TerrainModel::reset() {
  cells_.clear();
  pending_detection_ = TerrainDetection();
  latest_detection_ = TerrainDetection();
  confirmation_count_ = 0;
}

void TerrainModel::buildCells(
    const std::vector<ElevationSample>& samples) {
  std::map<GridKey, std::vector<ElevationSample>> buckets;
  for (const ElevationSample& sample : samples) {
    if (!finiteSample(sample) || sample.roughness < 0.0 || sample.age < 0.0 ||
        sample.confidence < config_.minimum_sample_confidence ||
        sample.roughness > config_.maximum_roughness ||
        (sample.source != 0 && !isRealtimeSource(sample.source))) {
      continue;
    }
    const double maximum_age = isRealtimeSource(sample.source)
                                   ? config_.maximum_realtime_age
                                   : config_.maximum_map_age;
    if (sample.age > maximum_age) {
      continue;
    }

    GridKey key;
    key.x = static_cast<int>(std::floor(sample.x / config_.resolution));
    key.y = static_cast<int>(std::floor(sample.y / config_.resolution));
    buckets[key].push_back(sample);
  }

  cells_.clear();
  cells_.reserve(buckets.size());
  for (const auto& item : buckets) {
    const std::vector<ElevationSample>& bucket = item.second;
    const bool has_realtime =
        std::any_of(bucket.begin(), bucket.end(), [](const ElevationSample& s) {
          return isRealtimeSource(s.source);
        });

    std::vector<const ElevationSample*> preferred;
    preferred.reserve(bucket.size());
    for (const ElevationSample& sample : bucket) {
      if (has_realtime == isRealtimeSource(sample.source)) {
        preferred.push_back(&sample);
      }
    }
    if (preferred.empty()) {
      continue;
    }

    std::vector<double> heights;
    heights.reserve(preferred.size());
    for (const ElevationSample* sample : preferred) {
      heights.push_back(sample->height);
    }
    const double center = median(heights);

    double weight_sum = 0.0;
    double x_sum = 0.0;
    double y_sum = 0.0;
    double height_sum = 0.0;
    double roughness_sum = 0.0;
    double confidence_sum = 0.0;
    double age_sum = 0.0;
    int selected_source = 0;
    for (const ElevationSample* sample : preferred) {
      if (std::abs(sample->height - center) >
          config_.height_outlier_tolerance) {
        continue;
      }
      const double recency =
          1.0 - 0.5 * clamp01(sample->age /
                              (isRealtimeSource(sample->source)
                                   ? config_.maximum_realtime_age
                                   : config_.maximum_map_age));
      const double weight = std::max(1e-6, sample->confidence * recency);
      weight_sum += weight;
      x_sum += weight * sample->x;
      y_sum += weight * sample->y;
      height_sum += weight * sample->height;
      roughness_sum += weight * sample->roughness;
      confidence_sum += weight * clamp01(sample->confidence);
      age_sum += weight * sample->age;
      selected_source = std::max(selected_source, sample->source);
    }
    if (weight_sum <= 0.0) {
      continue;
    }

    Cell cell;
    cell.x = x_sum / weight_sum;
    cell.y = y_sum / weight_sum;
    cell.height = height_sum / weight_sum;
    cell.roughness = roughness_sum / weight_sum;
    cell.confidence = confidence_sum / weight_sum;
    cell.age = age_sum / weight_sum;
    cell.source = selected_source;
    if (!has_realtime) {
      // 历史地图可以补洞，但其置信度不应压过实时层。
      cell.confidence *= 0.65;
    }
    cells_.push_back(cell);
  }
}

TerrainHeight TerrainModel::heightAt(const double x, const double y) const {
  TerrainHeight result;
  if (!std::isfinite(x) || !std::isfinite(y)) {
    return result;
  }

  const double radius_squared =
      config_.height_query_radius * config_.height_query_radius;
  bool nearby_realtime = false;
  for (const Cell& cell : cells_) {
    const double dx = cell.x - x;
    const double dy = cell.y - y;
    if (dx * dx + dy * dy <= radius_squared && cell.realtime()) {
      nearby_realtime = true;
      break;
    }
  }

  const Cell* best = nullptr;
  double best_score = -std::numeric_limits<double>::infinity();
  for (const Cell& cell : cells_) {
    const double dx = cell.x - x;
    const double dy = cell.y - y;
    const double distance_squared = dx * dx + dy * dy;
    if (distance_squared > radius_squared ||
        (nearby_realtime && !cell.realtime())) {
      continue;
    }
    const double normalized_distance =
        std::sqrt(distance_squared) /
        std::max(config_.height_query_radius, 1e-9);
    const double score = cell.confidence - 0.35 * normalized_distance;
    if (best == nullptr || score > best_score) {
      best = &cell;
      best_score = score;
    }
  }
  if (best == nullptr) {
    return result;
  }

  result.valid = true;
  result.height = best->height;
  result.confidence = clamp01(best->confidence);
  result.source = best->source;
  return result;
}

TerrainDetection TerrainModel::detectRaw(
    const double support_plane_height) const {
  TerrainDetection result;
  if (!std::isfinite(support_plane_height)) {
    return result;
  }

  const int column_count = static_cast<int>(std::ceil(
      (config_.maximum_detection_x - config_.minimum_detection_x) /
      config_.resolution));
  const int row_count = static_cast<int>(std::ceil(
      (config_.maximum_detection_y - config_.minimum_detection_y) /
      config_.resolution));
  if (column_count <= 0 || row_count <= 0) {
    return result;
  }

  struct Candidate {
    bool present = false;
    bool realtime = false;
    double height = 0.0;
    double roughness = 0.0;
    double confidence = 0.0;
  };
  std::vector<Candidate> grid(
      static_cast<std::size_t>(column_count * row_count));

  for (const Cell& cell : cells_) {
    if (cell.x < config_.minimum_detection_x ||
        cell.x >= config_.maximum_detection_x ||
        cell.y < config_.minimum_detection_y ||
        cell.y >= config_.maximum_detection_y) {
      continue;
    }
    const double relative_height = cell.height - support_plane_height;
    if (relative_height < config_.minimum_step_height ||
        relative_height > config_.maximum_step_height ||
        cell.roughness > config_.maximum_roughness ||
        cell.confidence < config_.minimum_sample_confidence) {
      continue;
    }

    const int column = static_cast<int>(std::floor(
        (cell.x - config_.minimum_detection_x + kIndexEpsilon) /
        config_.resolution));
    const int row = static_cast<int>(std::floor(
        (cell.y - config_.minimum_detection_y + kIndexEpsilon) /
        config_.resolution));
    if (column < 0 || column >= column_count || row < 0 || row >= row_count) {
      continue;
    }
    Candidate& candidate =
        grid[static_cast<std::size_t>(column * row_count + row)];
    if (!candidate.present ||
        (cell.realtime() && !candidate.realtime) ||
        (cell.realtime() == candidate.realtime &&
         cell.confidence > candidate.confidence)) {
      candidate.present = true;
      candidate.realtime = cell.realtime();
      candidate.height = relative_height;
      candidate.roughness = cell.roughness;
      candidate.confidence = cell.confidence;
    }
  }

  struct ColumnBand {
    bool valid = false;
    int first_row = 0;
    int last_row = -1;
    int present_count = 0;
    int realtime_count = 0;
    int realtime_first_row = 0;
    int realtime_last_row = -1;
    double width = 0.0;
  };
  std::vector<ColumnBand> bands(static_cast<std::size_t>(column_count));

  for (int column = 0; column < column_count; ++column) {
    ColumnBand best;
    for (int start = 0; start < row_count; ++start) {
      if (!grid[static_cast<std::size_t>(column * row_count + start)]
               .present) {
        continue;
      }
      int present = 0;
      int realtime = 0;
      int realtime_first = row_count;
      int realtime_last = -1;
      int gaps = 0;
      for (int end = start; end < row_count; ++end) {
        const Candidate& candidate =
            grid[static_cast<std::size_t>(column * row_count + end)];
        if (candidate.present) {
          ++present;
          if (candidate.realtime) {
            ++realtime;
            realtime_first = std::min(realtime_first, end);
            realtime_last = std::max(realtime_last, end);
          }
          gaps = 0;
        } else {
          ++gaps;
          if (gaps > config_.maximum_lateral_gap_cells) {
            break;
          }
        }

        const int effective_end = candidate.present ? end : end - gaps;
        if (effective_end < start) {
          continue;
        }
        const int span_cells = effective_end - start + 1;
        const double width = span_cells * config_.resolution;
        const double fill_fraction =
            static_cast<double>(present) / span_cells;
        // 用实时格子的横向跨度而不是数量估计相机覆盖宽度。点云稀疏时，
        // 两侧少量实时格子仍能覆盖整个平台；直接用数量会把有效台阶
        // 错误地判成没有实时观测。
        const double realtime_width =
            realtime_last >= realtime_first
                ? (realtime_last - realtime_first + 1) * config_.resolution
                : 0.0;
        const double realtime_fraction =
            present > 0 ? static_cast<double>(realtime) / present : 0.0;
        if (width >= config_.minimum_platform_width &&
            fill_fraction >= config_.minimum_lateral_fill_fraction &&
            realtime_width >= config_.minimum_realtime_width &&
            realtime_fraction >= config_.minimum_realtime_fraction &&
            (!best.valid || width > best.width)) {
          best.valid = true;
          best.first_row = start;
          best.last_row = effective_end;
          best.present_count = present;
          best.realtime_count = realtime;
          best.realtime_first_row = realtime_first;
          best.realtime_last_row = realtime_last;
          best.width = width;
        }
      }
    }
    bands[static_cast<std::size_t>(column)] = best;
  }

  struct Run {
    int first_column = 0;
    int last_column = -1;
    double minimum_width = 0.0;
    std::vector<double> heights;
    std::vector<double> roughnesses;
    std::vector<double> confidences;
    int realtime_count = 0;
    int present_count = 0;
  };
  std::vector<Run> runs;
  int column = 0;
  while (column < column_count) {
    if (!bands[static_cast<std::size_t>(column)].valid) {
      ++column;
      continue;
    }
    Run run;
    run.first_column = column;
    run.last_column = column;
    run.minimum_width =
        bands[static_cast<std::size_t>(column)].width;
    int previous_first_row =
        bands[static_cast<std::size_t>(column)].first_row;
    int previous_last_row =
        bands[static_cast<std::size_t>(column)].last_row;

    while (run.last_column < column_count) {
      const ColumnBand& band =
          bands[static_cast<std::size_t>(run.last_column)];
      if (!band.valid) {
        break;
      }
      if (run.last_column > run.first_column) {
        const int overlap =
            std::min(previous_last_row, band.last_row) -
            std::max(previous_first_row, band.first_row) + 1;
        if (overlap * config_.resolution <
            0.5 * config_.minimum_platform_width) {
          break;
        }
      }

      run.minimum_width = std::min(run.minimum_width, band.width);
      for (int row = band.first_row; row <= band.last_row; ++row) {
        const Candidate& candidate = grid[static_cast<std::size_t>(
            run.last_column * row_count + row)];
        if (!candidate.present) {
          continue;
        }
        run.heights.push_back(candidate.height);
        run.roughnesses.push_back(candidate.roughness);
        run.confidences.push_back(candidate.confidence);
        ++run.present_count;
        run.realtime_count += candidate.realtime ? 1 : 0;
      }
      previous_first_row = band.first_row;
      previous_last_row = band.last_row;
      ++run.last_column;
    }
    --run.last_column;
    if (run.last_column >= run.first_column) {
      runs.push_back(std::move(run));
      column = runs.back().last_column + 1;
    } else {
      ++column;
    }
  }

  bool found = false;
  double best_score = -1.0;
  for (const Run& run : runs) {
    const double length =
        (run.last_column - run.first_column + 1) * config_.resolution;
    if (length + kIndexEpsilon < config_.minimum_platform_length ||
        run.heights.empty() || run.present_count <= 0 ||
        run.realtime_count <= 0) {
      continue;
    }

    const double step_height = median(run.heights);
    const double height_mad =
        medianAbsoluteDeviation(run.heights, step_height);
    if (!std::isfinite(step_height) || !std::isfinite(height_mad) ||
        step_height < config_.minimum_step_height ||
        step_height > config_.maximum_step_height ||
        height_mad > config_.maximum_platform_height_mad) {
      continue;
    }

    const double sample_confidence = median(run.confidences);
    const double roughness = median(run.roughnesses);
    const double realtime_fraction =
        static_cast<double>(run.realtime_count) / run.present_count;
    const double height_score =
        1.0 - clamp01(height_mad /
                      std::max(config_.maximum_platform_height_mad, 1e-9));
    const double roughness_score =
        1.0 - clamp01(roughness /
                      std::max(config_.maximum_roughness, 1e-9));
    const double geometry_score =
        0.5 * clamp01(length /
                      std::max(2.0 * config_.minimum_platform_length, 1e-9)) +
        0.5 * clamp01(run.minimum_width /
                      std::max(1.5 * config_.minimum_platform_width, 1e-9));
    const double confidence = clamp01(
        0.35 * sample_confidence + 0.20 * realtime_fraction +
        0.20 * height_score + 0.15 * roughness_score +
        0.10 * geometry_score);
    const double edge_x =
        config_.minimum_detection_x +
        run.first_column * config_.resolution;
    // 运动控制首先处理最近的可跨越边缘；只有同一量化列中的候选才以
    // 置信度决胜，避免远处大平台掩盖脚边台阶。
    if (confidence < config_.minimum_detection_confidence ||
        (found && edge_x > result.edge_x + 0.5 * config_.resolution) ||
        (found && std::abs(edge_x - result.edge_x) <=
                      0.5 * config_.resolution &&
         confidence <= best_score)) {
      continue;
    }

    const double platform_end_x =
        config_.minimum_detection_x +
        (run.last_column + 1) * config_.resolution;
    result.valid = true;
    result.edge_x = edge_x;
    result.height = step_height;
    result.landing_x = std::min(
        edge_x + config_.landing_inset,
        platform_end_x - 0.5 * config_.resolution);
    result.landing_x =
        std::max(result.landing_x, edge_x + 0.5 * config_.resolution);
    result.width = run.minimum_width;
    result.confidence = confidence;
    best_score = confidence;
    found = true;
  }

  if (!found) {
    return TerrainDetection();
  }
  return result;
}

bool TerrainModel::temporallyMatches(const TerrainDetection& lhs,
                                     const TerrainDetection& rhs) const {
  return lhs.valid && rhs.valid &&
         std::abs(lhs.edge_x - rhs.edge_x) <=
             config_.temporal_edge_tolerance &&
         std::abs(lhs.height - rhs.height) <=
             config_.temporal_height_tolerance;
}

TerrainDetection TerrainModel::update(
    const std::vector<ElevationSample>& samples,
    const double support_plane_height) {
  buildCells(samples);
  TerrainDetection detection = detectRaw(support_plane_height);
  if (!detection.valid) {
    pending_detection_ = TerrainDetection();
    latest_detection_ = TerrainDetection();
    confirmation_count_ = 0;
    return latest_detection_;
  }

  if (confirmation_count_ == 0 ||
      !temporallyMatches(detection, pending_detection_)) {
    pending_detection_ = detection;
    confirmation_count_ = 1;
  } else {
    confirmation_count_ =
        std::min(confirmation_count_ + 1, config_.confirmation_frames);
    // 平滑确认期间的边缘和高度，避免一个格子的量化抖动传入落脚规划。
    const double alpha = 1.0 /
                         static_cast<double>(
                             std::min(confirmation_count_,
                                      config_.confirmation_frames));
    pending_detection_.edge_x =
        (1.0 - alpha) * pending_detection_.edge_x + alpha * detection.edge_x;
    pending_detection_.height =
        (1.0 - alpha) * pending_detection_.height + alpha * detection.height;
    pending_detection_.landing_x =
        (1.0 - alpha) * pending_detection_.landing_x +
        alpha * detection.landing_x;
    pending_detection_.width =
        (1.0 - alpha) * pending_detection_.width + alpha * detection.width;
    pending_detection_.confidence =
        (1.0 - alpha) * pending_detection_.confidence +
        alpha * detection.confidence;
  }

  latest_detection_ = pending_detection_;
  latest_detection_.valid =
      confirmation_count_ >= config_.confirmation_frames;
  if (!latest_detection_.valid) {
    latest_detection_.confidence *=
        static_cast<double>(confirmation_count_) /
        config_.confirmation_frames;
  }
  return latest_detection_;
}

}  // namespace competition_control
