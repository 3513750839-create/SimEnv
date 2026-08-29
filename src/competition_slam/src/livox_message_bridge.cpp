#include <competition_slam/livox_message_bridge.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace competition_slam {

livox_ros_driver::CustomMsg LivoxMessageBridge::filterAndConvert(
    const unitree_guide::CustomMsg& input, const float minimum_range,
    const float maximum_range) {
  livox_ros_driver::CustomMsg output;
  output.header = input.header;
  output.timebase = input.timebase;
  output.lidar_id = input.lidar_id;
  output.rsvd = input.rsvd;
  output.points.reserve(input.points.size());

  const float minimum_range_squared = minimum_range * minimum_range;
  const float maximum_range_squared = maximum_range * maximum_range;
  for (const auto& source : input.points) {
    const float range_squared =
        source.x * source.x + source.y * source.y + source.z * source.z;
    if (!std::isfinite(range_squared) ||
        range_squared < minimum_range_squared ||
        range_squared > maximum_range_squared) {
      continue;
    }

    livox_ros_driver::CustomPoint destination;
    destination.offset_time = source.offset_time;
    destination.x = source.x;
    destination.y = source.y;
    destination.z = source.z;
    destination.reflectivity = source.reflectivity;
    destination.tag = source.tag;
    destination.line = source.line;
    output.points.push_back(destination);
  }

  output.point_num = static_cast<uint32_t>(output.points.size());
  return output;
}

sensor_msgs::PointCloud2 LivoxMessageBridge::toPointCloud2(
    const livox_ros_driver::CustomMsg& input) {
  sensor_msgs::PointCloud2 output;
  output.header = input.header;
  output.height = 1U;
  output.is_dense = true;

  sensor_msgs::PointCloud2Modifier modifier(output);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
      sensor_msgs::PointField::FLOAT32, "z", 1,
      sensor_msgs::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::PointField::FLOAT32);
  modifier.resize(input.points.size());

  sensor_msgs::PointCloud2Iterator<float> x(output, "x");
  sensor_msgs::PointCloud2Iterator<float> y(output, "y");
  sensor_msgs::PointCloud2Iterator<float> z(output, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(output, "intensity");
  for (const auto& point : input.points) {
    *x = point.x;
    *y = point.y;
    *z = point.z;
    *intensity = static_cast<float>(point.reflectivity);
    ++x;
    ++y;
    ++z;
    ++intensity;
  }
  return output;
}

livox_ros_driver::CustomMsg LivoxMessageBridge::combineFrames(
    const std::vector<livox_ros_driver::CustomMsg>& frames) {
  livox_ros_driver::CustomMsg output;
  if (frames.empty()) {
    return output;
  }

  output.header = frames.front().header;
  if (output.header.frame_id.empty()) {
    output.header.frame_id = frames.back().header.frame_id;
  }
  output.timebase = frames.front().header.stamp.toNSec();
  output.lidar_id = frames.back().lidar_id;
  output.rsvd = frames.back().rsvd;
  std::size_t total_points = 0U;
  for (const auto& frame : frames) {
    total_points += frame.points.size();
  }
  output.points.reserve(total_points);
  for (const auto& frame : frames) {
    const uint64_t frame_offset =
        frame.header.stamp.toNSec() - frames.front().header.stamp.toNSec();
    for (auto point : frame.points) {
      const uint64_t point_offset = frame_offset + point.offset_time;
      point.offset_time = static_cast<uint32_t>(std::min<uint64_t>(
          point_offset, std::numeric_limits<uint32_t>::max()));
      output.points.push_back(point);
    }
  }
  output.point_num = static_cast<uint32_t>(output.points.size());
  return output;
}

bool LivoxMessageBridge::accumulateCompleteWindow(
    const livox_ros_driver::CustomMsg& frame, const std::size_t required_frames,
    std::vector<livox_ros_driver::CustomMsg>* const pending_frames,
    livox_ros_driver::CustomMsg* const completed_window) {
  if (required_frames == 0U || pending_frames == nullptr ||
      completed_window == nullptr) {
    return false;
  }

  if (!pending_frames->empty() &&
      frame.header.stamp <= pending_frames->back().header.stamp) {
    pending_frames->clear();
  }
  pending_frames->push_back(frame);
  if (pending_frames->size() < required_frames) {
    return false;
  }

  *completed_window = combineFrames(*pending_frames);
  pending_frames->clear();
  return true;
}

}  // namespace competition_slam
