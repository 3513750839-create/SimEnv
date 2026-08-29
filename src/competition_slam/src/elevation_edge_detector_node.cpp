#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Int32.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace competition_slam {
namespace {

constexpr int kDirections[8][2] = {
    {1, 0}, {1, 1}, {0, 1}, {-1, 1},
    {-1, 0}, {-1, -1}, {0, -1}, {1, -1}};

enum class GroundState : std::uint8_t {
  kUnknown = 0,
  kUncertain = 1,
  kGround = 2,
};

}  // namespace

class ElevationEdgeDetector {
 public:
  ElevationEdgeDetector()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_) {
    loadParameters();
    initializeMaps();

    active_floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2, &ElevationEdgeDetector::activeFloorCallback,
        this);
    floor_z_subscriber_ = node_handle_.subscribe(
        floor_z_topic_, 2, &ElevationEdgeDetector::floorZCallback, this);
    cloud_subscriber_ = node_handle_.subscribe(
        input_topic_, 2, &ElevationEdgeDetector::cloudCallback, this);

    for (std::size_t floor = 0; floor < edge_maps_.size(); ++floor) {
      publishMap(floor, ros::Time::now());
    }
    ROS_INFO(
        "V1高程边缘检测已启动：输入=%s，分辨率=%.3fm，地面历史=%d帧/%d次，"
        "边界长度=%.2fm，边界外深度=%.2fm，局部覆盖率下限=%.2f，"
        "连续确认=%d帧；一楼关闭，二楼/三楼开启。",
        input_topic_.c_str(), resolution_, ground_history_frames_,
        ground_confirm_hits_, min_edge_length_m_, unknown_depth_m_,
        min_ground_coverage_, edge_confirm_frames_);
  }

 private:
  void loadParameters() {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_,
        "/competition_slam/local_elevation/map");
    if (input_topic_.find("livox") != std::string::npos ||
        input_topic_.find("cloud_registered") != std::string::npos ||
        input_topic_.find("filtered_cloud") != std::string::npos) {
      throw std::invalid_argument(
          "边缘检测必须输入局部高程累积点云，不能直接输入原始雷达点云");
    }
    private_node_handle_.param<std::string>("target_frame", target_frame_,
                                            "map");
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    private_node_handle_.param<std::string>(
        "floor_z_topic", floor_z_topic_,
        "/competition_slam/current_floor_z_map");
    private_node_handle_.param("floor_count", floor_count_, 3);
    floor_count_ = std::max(1, std::min(3, floor_count_));

    private_node_handle_.param("minimum_x", minimum_x_, -15.0);
    private_node_handle_.param("maximum_x", maximum_x_, 15.0);
    private_node_handle_.param("minimum_y", minimum_y_, -4.0);
    private_node_handle_.param("maximum_y", maximum_y_, 36.5);
    private_node_handle_.param("resolution", resolution_, 0.03);
    private_node_handle_.param("ground_height_tolerance",
                               ground_height_tolerance_, 0.05);
    private_node_handle_.param("minimum_ground_confidence",
                               minimum_ground_confidence_, 0.40);
    private_node_handle_.param("minimum_ground_observations",
                               minimum_ground_observations_, 3);
    private_node_handle_.param("maximum_ground_roughness",
                               maximum_ground_roughness_, 0.06);

    private_node_handle_.param("ground_history_frames", ground_history_frames_,
                               5);
    private_node_handle_.param("ground_confirm_hits", ground_confirm_hits_, 3);
    private_node_handle_.param("min_edge_length", min_edge_length_m_, 0.30);
    private_node_handle_.param("unknown_depth", unknown_depth_m_, 0.30);
    private_node_handle_.param("density_window", density_window_m_, 0.30);
    private_node_handle_.param("min_ground_coverage", min_ground_coverage_,
                               0.55);
    private_node_handle_.param("map_border_ignore", map_border_ignore_m_,
                               0.20);
    private_node_handle_.param("edge_confirm_frames", edge_confirm_frames_, 3);
    private_node_handle_.param("edge_safety_margin", edge_safety_margin_m_,
                               0.30);

    private_node_handle_.param("local_minimum_x", local_minimum_x_, -1.5);
    private_node_handle_.param("local_maximum_x", local_maximum_x_, 1.5);
    private_node_handle_.param("local_minimum_y", local_minimum_y_, -1.5);
    private_node_handle_.param("local_maximum_y", local_maximum_y_, 1.5);
    private_node_handle_.param("local_boundary_margin",
                               local_boundary_margin_m_, 0.20);

    if (!(maximum_x_ > minimum_x_) || !(maximum_y_ > minimum_y_) ||
        !(resolution_ > 0.0) || !(ground_height_tolerance_ > 0.0) ||
        ground_history_frames_ < 1 || ground_confirm_hits_ < 1 ||
        ground_confirm_hits_ > ground_history_frames_ ||
        !(min_edge_length_m_ > 0.0) || !(unknown_depth_m_ > 0.0) ||
        !(density_window_m_ > 0.0) || min_ground_coverage_ <= 0.0 ||
        min_ground_coverage_ > 1.0 || !(map_border_ignore_m_ >= 0.0) ||
        edge_confirm_frames_ < 1 || !(edge_safety_margin_m_ >= 0.0) ||
        !(local_maximum_x_ > local_minimum_x_) ||
        !(local_maximum_y_ > local_minimum_y_) ||
        !(local_boundary_margin_m_ >= 0.0)) {
      throw std::invalid_argument("V1高程边缘检测参数无效");
    }

    width_ = static_cast<std::size_t>(
        std::ceil((maximum_x_ - minimum_x_) / resolution_));
    height_ = static_cast<std::size_t>(
        std::ceil((maximum_y_ - minimum_y_) / resolution_));
    map_border_cells_ = static_cast<int>(
        std::ceil(map_border_ignore_m_ / resolution_));
    min_edge_length_cells_ = std::max(
        1, static_cast<int>(std::ceil(min_edge_length_m_ / resolution_)));
    unknown_depth_cells_ = std::max(
        1, static_cast<int>(std::ceil(unknown_depth_m_ / resolution_)));
    density_window_cells_ = std::max(
        1, static_cast<int>(std::ceil(density_window_m_ / resolution_)));

    floor_z_.assign(static_cast<std::size_t>(floor_count_), 0.0);
    if (floor_count_ > 1) floor_z_[1] = 2.6;
    if (floor_count_ > 2) floor_z_[2] = 5.2;
    private_node_handle_.param("floor_0_z", floor_z_[0], floor_z_[0]);
    if (floor_count_ > 1) {
      private_node_handle_.param("floor_1_z", floor_z_[1], floor_z_[1]);
    }
    if (floor_count_ > 2) {
      private_node_handle_.param("floor_2_z", floor_z_[2], floor_z_[2]);
    }
  }

  void initializeMaps() {
    const std::size_t cell_count = width_ * height_;
    edge_maps_.resize(static_cast<std::size_t>(floor_count_));
    edge_confirmations_.resize(static_cast<std::size_t>(floor_count_));
    publishers_.reserve(static_cast<std::size_t>(floor_count_));
    for (int floor = 0; floor < floor_count_; ++floor) {
      edge_maps_[static_cast<std::size_t>(floor)] = makeEmptyMap(floor);
      edge_confirmations_[static_cast<std::size_t>(floor)].assign(cell_count,
                                                                    0U);
      std::string topic;
      if (floor == 0) {
        private_node_handle_.param<std::string>(
            "floor_0_output_topic", topic,
            "/competition_slam/floor_0/edge_layer");
      } else if (floor == 1) {
        private_node_handle_.param<std::string>(
            "floor_1_output_topic", topic,
            "/competition_slam/floor_1/edge_layer");
      } else {
        private_node_handle_.param<std::string>(
            "floor_2_output_topic", topic,
            "/competition_slam/floor_2/edge_layer");
      }
      publishers_.push_back(
          node_handle_.advertise<nav_msgs::OccupancyGrid>(topic, 1, true));
    }
    ground_history_sum_.assign(cell_count, 0U);
    for (int frame = 0; frame < ground_history_frames_; ++frame) {
      ground_history_.emplace_back(cell_count, 0U);
    }
  }

  nav_msgs::OccupancyGrid makeEmptyMap(const int floor) const {
    nav_msgs::OccupancyGrid map;
    map.header.frame_id = target_frame_;
    map.info.resolution = static_cast<float>(resolution_);
    map.info.width = static_cast<std::uint32_t>(width_);
    map.info.height = static_cast<std::uint32_t>(height_);
    map.info.origin.position.x = minimum_x_;
    map.info.origin.position.y = minimum_y_;
    map.info.origin.position.z = floor_z_[static_cast<std::size_t>(floor)];
    map.info.origin.orientation.w = 1.0;
    map.data.assign(width_ * height_, -1);
    return map;
  }

  bool lookupTransform(const std::string& target, const std::string& source,
                       const ros::Time& stamp,
                       tf2::Transform* const transform) const {
    if (transform == nullptr || target.empty() || source.empty()) return false;
    if (target == source) {
      transform->setIdentity();
      return true;
    }
    try {
      geometry_msgs::TransformStamped message;
      try {
        message = transform_buffer_.lookupTransform(
            target, source, stamp, ros::Duration(0.05));
      } catch (const tf2::TransformException&) {
        message = transform_buffer_.lookupTransform(
            target, source, ros::Time(0), ros::Duration(0.05));
      }
      tf2::fromMsg(message.transform, *transform);
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0, "边缘检测无法变换 %s <- %s：%s", target.c_str(),
                        source.c_str(), exception.what());
      return false;
    }
  }

  bool worldToCell(const double x, const double y, int* const column,
                   int* const row) const {
    if (column == nullptr || row == nullptr || !std::isfinite(x) ||
        !std::isfinite(y) || x < minimum_x_ || x >= maximum_x_ ||
        y < minimum_y_ || y >= maximum_y_) {
      return false;
    }
    *column = static_cast<int>((x - minimum_x_) / resolution_);
    *row = static_cast<int>((y - minimum_y_) / resolution_);
    return *column >= 0 && *row >= 0 &&
           *column < static_cast<int>(width_) &&
           *row < static_cast<int>(height_);
  }

  std::size_t indexOf(const int column, const int row) const {
    return static_cast<std::size_t>(row) * width_ +
           static_cast<std::size_t>(column);
  }

  bool cellInBounds(const int column, const int row) const {
    return column >= 0 && row >= 0 &&
           column < static_cast<int>(width_) &&
           row < static_cast<int>(height_);
  }

  bool isGround(const std::vector<std::uint8_t>& history, const int column,
                const int row) const {
    return cellInBounds(column, row) &&
           history[indexOf(column, row)] >=
               static_cast<std::uint8_t>(ground_confirm_hits_);
  }

  GroundState stateOf(const int column, const int row) const {
    if (!cellInBounds(column, row)) return GroundState::kUnknown;
    const std::uint8_t hits = ground_history_sum_[indexOf(column, row)];
    if (hits >= static_cast<std::uint8_t>(ground_confirm_hits_)) {
      return GroundState::kGround;
    }
    if (hits > 0U) return GroundState::kUncertain;
    return GroundState::kUnknown;
  }

  bool insideLocalInterior(const tf2::Transform& base_from_map,
                           const double x, const double y,
                           const double ground_z) const {
    const tf2::Vector3 local =
        base_from_map * tf2::Vector3(x, y, ground_z);
    return local.x() >= local_minimum_x_ + local_boundary_margin_m_ &&
           local.x() <= local_maximum_x_ - local_boundary_margin_m_ &&
           local.y() >= local_minimum_y_ + local_boundary_margin_m_ &&
           local.y() <= local_maximum_y_ - local_boundary_margin_m_;
  }

  bool densityOnGroundSide(const std::vector<std::uint8_t>& ground_mask,
                           const int column, const int row) const {
    const int left = density_window_cells_ / 2;
    const int right = density_window_cells_ - left - 1;
    int total = 0;
    int ground = 0;
    for (int dy = -left; dy <= right; ++dy) {
      for (int dx = -left; dx <= right; ++dx) {
        const int c = column + dx;
        const int r = row + dy;
        if (!cellInBounds(c, r)) continue;
        ++total;
        if (ground_mask[indexOf(c, r)] != 0U) ++ground;
      }
    }
    return total > 0 && static_cast<double>(ground) / total >=
                            min_ground_coverage_;
  }

  bool boundaryDirectionIsValid(
      const int column, const int row, const int dx, const int dy,
      const std::vector<std::uint8_t>& ground_mask,
      const tf2::Transform& base_from_map, const double floor_z) const {
    // 安全地面一侧要有连续支撑，避免一个孤立地面点成为边缘。
    const int support_cells = std::max(3, min_edge_length_cells_ / 3);
    for (int step = 1; step <= support_cells; ++step) {
      if (!isGround(ground_history_sum_, column - dx * step,
                    row - dy * step)) {
        return false;
      }
    }

    if (!densityOnGroundSide(ground_mask, column - dx * support_cells,
                             row - dy * support_cells)) {
      return false;
    }

    // 边界外侧必须是最近 5 帧内始终没有可靠地面的连续区域。
    for (int step = 1; step <= unknown_depth_cells_; ++step) {
      const int c = column + dx * step;
      const int r = row + dy * step;
      if (!cellInBounds(c, r) || stateOf(c, r) != GroundState::kUnknown) {
        return false;
      }
      const double x = minimum_x_ + (static_cast<double>(c) + 0.5) * resolution_;
      const double y = minimum_y_ + (static_cast<double>(r) + 0.5) * resolution_;
      if (!insideLocalInterior(base_from_map, x, y, floor_z)) return false;
    }
    return true;
  }

  bool hasLongContinuousBoundary(
      const std::vector<std::uint8_t>& directional_candidates,
      const int column, const int row, const int dx, const int dy) const {
    const int px = -dy;
    const int py = dx;
    int continuous = 1;
    for (const int sign : {-1, 1}) {
      for (int step = 1; step < min_edge_length_cells_; ++step) {
        const int c = column + sign * px * step;
        const int r = row + sign * py * step;
        if (!cellInBounds(c, r) ||
            directional_candidates[indexOf(c, r)] == 0U) {
          break;
        }
        ++continuous;
      }
    }
    return continuous >= min_edge_length_cells_;
  }

  void floorZCallback(const std_msgs::Float64::ConstPtr& message) {
    if (message == nullptr || !std::isfinite(message->data) ||
        active_floor_ >= floor_z_.size()) {
      return;
    }
    floor_z_[active_floor_] = message->data;
    edge_maps_[active_floor_].info.origin.position.z = message->data;
  }

  void activeFloorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr || message->data < 0 ||
        message->data >= floor_count_) {
      return;
    }
    active_floor_ = static_cast<std::size_t>(message->data);
    if (active_floor_ == 0U) {
      ROS_INFO("当前为一楼：V1镂空边缘检测关闭。");
      return;
    }
    ROS_INFO("当前到达第%zu层：V1镂空边缘检测开启。", active_floor_ + 1U);
    publishMap(active_floor_, ros::Time::now());
  }

  void publishMap(const std::size_t floor, const ros::Time& stamp) {
    if (floor >= edge_maps_.size()) return;
    edge_maps_[floor].header.stamp = stamp;
    publishers_[floor].publish(edge_maps_[floor]);
  }

  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (message == nullptr || message->header.stamp.isZero() ||
        active_floor_ == 0U || active_floor_ >= edge_maps_.size()) {
      return;
    }

    tf2::Transform map_from_cloud;
    tf2::Transform map_from_base;
    if (!lookupTransform(target_frame_, message->header.frame_id,
                         message->header.stamp, &map_from_cloud) ||
        !lookupTransform(target_frame_, base_frame_, message->header.stamp,
                         &map_from_base)) {
      return;
    }
    const tf2::Transform base_from_map = map_from_base.inverse();
    const double floor_z = floor_z_[active_floor_];

    std::vector<std::uint8_t> current_ground(width_ * height_, 0U);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      sensor_msgs::PointCloud2ConstIterator<float> roughness(*message,
                                                              "roughness");
      sensor_msgs::PointCloud2ConstIterator<float> observations(
          *message, "observation_count");
      sensor_msgs::PointCloud2ConstIterator<float> confidence(*message,
                                                              "confidence");
      for (; x != x.end(); ++x, ++y, ++z, ++roughness, ++observations,
             ++confidence) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
            !std::isfinite(*roughness) || !std::isfinite(*observations) ||
            !std::isfinite(*confidence)) {
          continue;
        }
        const tf2::Vector3 point = map_from_cloud * tf2::Vector3(*x, *y, *z);
        int column = 0;
        int row = 0;
        if (!worldToCell(point.x(), point.y(), &column, &row)) continue;
        if (std::abs(point.z() - floor_z) <= ground_height_tolerance_ &&
            *confidence >= minimum_ground_confidence_ &&
            *observations >= minimum_ground_observations_ &&
            *roughness <= maximum_ground_roughness_) {
          current_ground[indexOf(column, row)] = 1U;
        }
      }
    } catch (const std::runtime_error& exception) {
      ROS_WARN_THROTTLE(2.0, "局部高程图字段不完整，无法检测边缘：%s",
                        exception.what());
      return;
    }

    // 只在当前局部地图内部推进历史，避免局部窗口外的未观测区域被当成
    // UNKNOWN；窗口外的历史计数仍会自然衰减。
    std::vector<std::uint8_t> visible_ground(width_ * height_, 0U);
    for (std::size_t index = 0; index < visible_ground.size(); ++index) {
      const int row = static_cast<int>(index / width_);
      const int column = static_cast<int>(index % width_);
      const double x = minimum_x_ + (static_cast<double>(column) + 0.5) * resolution_;
      const double y = minimum_y_ + (static_cast<double>(row) + 0.5) * resolution_;
      if (insideLocalInterior(base_from_map, x, y, floor_z)) {
        visible_ground[index] = current_ground[index];
      }
    }
    if (ground_history_.size() != static_cast<std::size_t>(ground_history_frames_)) {
      ground_history_.clear();
      for (int frame = 0; frame < ground_history_frames_; ++frame) {
        ground_history_.emplace_back(width_ * height_, 0U);
      }
      std::fill(ground_history_sum_.begin(), ground_history_sum_.end(), 0U);
    }
    const std::vector<std::uint8_t>& oldest = ground_history_.front();
    for (std::size_t index = 0; index < ground_history_sum_.size(); ++index) {
      ground_history_sum_[index] = static_cast<std::uint8_t>(
          ground_history_sum_[index] - oldest[index] + visible_ground[index]);
    }
    ground_history_.pop_front();
    ground_history_.push_back(std::move(visible_ground));

    std::array<std::vector<std::uint8_t>, 8> directional_candidates;
    for (auto& mask : directional_candidates) mask.assign(width_ * height_, 0U);
    std::vector<std::uint8_t> ground_mask(width_ * height_, 0U);
    for (std::size_t index = 0; index < ground_mask.size(); ++index) {
      ground_mask[index] = stateOf(static_cast<int>(index % width_),
                                   static_cast<int>(index / width_)) ==
                                   GroundState::kGround
                               ? 1U
                               : 0U;
    }

    for (std::size_t index = 0; index < ground_mask.size(); ++index) {
      if (ground_mask[index] == 0U) continue;
      const int row = static_cast<int>(index / width_);
      const int column = static_cast<int>(index % width_);
      if (column < map_border_cells_ || row < map_border_cells_ ||
          column >= static_cast<int>(width_) - map_border_cells_ ||
          row >= static_cast<int>(height_) - map_border_cells_) {
        continue;
      }
      const double candidate_x =
          minimum_x_ + (static_cast<double>(column) + 0.5) * resolution_;
      const double candidate_y =
          minimum_y_ + (static_cast<double>(row) + 0.5) * resolution_;
      if (!insideLocalInterior(base_from_map, candidate_x, candidate_y,
                               floor_z)) {
        continue;
      }
      for (std::size_t direction = 0; direction < 8; ++direction) {
        const int dx = kDirections[direction][0];
        const int dy = kDirections[direction][1];
        if (boundaryDirectionIsValid(column, row, dx, dy, ground_mask,
                                     base_from_map, floor_z)) {
          directional_candidates[direction][index] = 1U;
        }
      }
    }

    std::vector<std::uint8_t> candidates(width_ * height_, 0U);
    for (std::size_t direction = 0; direction < 8; ++direction) {
      const int dx = kDirections[direction][0];
      const int dy = kDirections[direction][1];
      for (std::size_t index = 0; index < ground_mask.size(); ++index) {
        if (directional_candidates[direction][index] == 0U) continue;
        const int row = static_cast<int>(index / width_);
        const int column = static_cast<int>(index % width_);
        if (hasLongContinuousBoundary(directional_candidates[direction],
                                      column, row, dx, dy)) {
          candidates[index] = 1U;
        }
      }
    }

    std::vector<std::uint8_t>& confirmation = edge_confirmations_[active_floor_];
    // 候选边界会随着点云栅格化在相邻单元之间轻微移动，不能把“本帧
    // 不是候选”的所有单元立即清零，否则同一条边永远无法完成多帧确认。
    // 采用带衰减的确认计数：候选单元（及其 3x3 邻域）累加，其他单元
    // 每帧只减 1。这样既允许边界抖动，又不会让旧候选无限保留。
    std::vector<std::uint8_t> next_confirmation = confirmation;
    for (auto& value : next_confirmation) {
      if (value > 0U) --value;
    }
    std::size_t raw_count = 0;
    std::size_t candidate_count = 0;
    std::size_t newly_confirmed = 0;
    for (const auto value : ground_mask) {
      if (value != 0U) ++raw_count;
    }
    for (std::size_t index = 0; index < candidates.size(); ++index) {
      if (candidates[index] == 0U) continue;
      ++candidate_count;
      const int row = static_cast<int>(index / width_);
      const int column = static_cast<int>(index % width_);
      std::uint8_t previous = 0U;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int c = column + dx;
          const int r = row + dy;
          if (cellInBounds(c, r)) {
            previous = std::max(previous, confirmation[indexOf(c, r)]);
          }
        }
      }
      next_confirmation[index] = static_cast<std::uint8_t>(std::min(
          edge_confirm_frames_, static_cast<int>(previous) + 1));
      if (next_confirmation[index] >= edge_confirm_frames_ &&
          edge_maps_[active_floor_].data[index] < 100) {
        edge_maps_[active_floor_].data[index] = 100;
        ++newly_confirmed;
      }
    }
    confirmation.swap(next_confirmation);
    if (newly_confirmed > 0U) publishMap(active_floor_, message->header.stamp);

    ROS_INFO_THROTTLE(
        2.0,
        "V1边缘检测(第%zu层)：Ground=%zu，候选边界=%zu，新增确认=%zu，"
        "历史窗口=%d帧/%d次，边界=%d格，空深=%d格，密度阈值=%.2f。",
        active_floor_ + 1U, raw_count, candidate_count, newly_confirmed,
        ground_history_frames_, ground_confirm_hits_, min_edge_length_cells_,
        unknown_depth_cells_, min_ground_coverage_);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber active_floor_subscriber_;
  ros::Subscriber floor_z_subscriber_;
  std::vector<ros::Publisher> publishers_;
  std::vector<nav_msgs::OccupancyGrid> edge_maps_;
  std::vector<std::vector<std::uint8_t>> edge_confirmations_;
  std::deque<std::vector<std::uint8_t>> ground_history_;
  std::vector<std::uint8_t> ground_history_sum_;
  std::vector<double> floor_z_;

  std::string input_topic_;
  std::string target_frame_;
  std::string base_frame_;
  std::string active_floor_topic_;
  std::string floor_z_topic_;
  int floor_count_ = 3;
  std::size_t active_floor_ = 0;
  std::size_t width_ = 0;
  std::size_t height_ = 0;

  double minimum_x_ = -15.0;
  double maximum_x_ = 15.0;
  double minimum_y_ = -4.0;
  double maximum_y_ = 36.5;
  double resolution_ = 0.03;
  double ground_height_tolerance_ = 0.05;
  double minimum_ground_confidence_ = 0.40;
  int minimum_ground_observations_ = 3;
  double maximum_ground_roughness_ = 0.06;
  int ground_history_frames_ = 5;
  int ground_confirm_hits_ = 3;
  double min_edge_length_m_ = 0.30;
  double unknown_depth_m_ = 0.30;
  double density_window_m_ = 0.30;
  double min_ground_coverage_ = 0.55;
  double map_border_ignore_m_ = 0.20;
  int edge_confirm_frames_ = 3;
  double edge_safety_margin_m_ = 0.30;
  double local_minimum_x_ = -1.5;
  double local_maximum_x_ = 1.5;
  double local_minimum_y_ = -1.5;
  double local_maximum_y_ = 1.5;
  double local_boundary_margin_m_ = 0.20;
  int map_border_cells_ = 7;
  int min_edge_length_cells_ = 10;
  int unknown_depth_cells_ = 10;
  int density_window_cells_ = 10;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "elevation_edge_detector");
  try {
    competition_slam::ElevationEdgeDetector node;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("V1高程边缘检测启动失败：%s", exception.what());
    return 1;
  }
  return 0;
}
