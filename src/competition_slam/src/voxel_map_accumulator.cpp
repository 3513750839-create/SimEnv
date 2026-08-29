#include <competition_slam/voxel_map_accumulator.h>

#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

namespace competition_slam {

VoxelMapAccumulator::VoxelMapAccumulator(const double voxel_size,
                                         const std::size_t maximum_voxels,
                                         const std::uint32_t
                                             minimum_keyframe_observations)
    : voxel_size_(voxel_size),
      maximum_voxels_(maximum_voxels),
      minimum_keyframe_observations_(minimum_keyframe_observations) {
  if (!std::isfinite(voxel_size_) || voxel_size_ <= 0.0) {
    throw std::invalid_argument("voxel_size must be finite and positive");
  }
  if (maximum_voxels_ == 0) {
    throw std::invalid_argument("maximum_voxels must be positive");
  }
  if (minimum_keyframe_observations_ == 0) {
    throw std::invalid_argument(
        "minimum_keyframe_observations must be positive");
  }
}

std::size_t VoxelMapAccumulator::VoxelKeyHash::operator()(
    const VoxelKey& key) const {
  const auto x = std::hash<std::int64_t>{}(key.x);
  const auto y = std::hash<std::int64_t>{}(key.y);
  const auto z = std::hash<std::int64_t>{}(key.z);
  return x ^ (y + 0x9e3779b9U + (x << 6U) + (x >> 2U)) ^
         (z + 0x9e3779b9U + (y << 6U) + (y >> 2U));
}

bool VoxelMapAccumulator::addCloud(
    const sensor_msgs::PointCloud2& cloud,
    const geometry_msgs::Transform& output_from_cloud_message) {
  tf2::Transform output_from_cloud;
  tf2::fromMsg(output_from_cloud_message, output_from_cloud);
  const tf2::Quaternion rotation = output_from_cloud.getRotation();
  if (!std::isfinite(rotation.length2()) || rotation.length2() < 1e-8) {
    return false;
  }

  try {
    std::unordered_map<VoxelKey, KeyframeVoxelValue, VoxelKeyHash>
        keyframe_voxels;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    sensor_msgs::PointCloud2ConstIterator<float> intensity(cloud,
                                                           "intensity");
    const std::size_t point_count =
        static_cast<std::size_t>(cloud.width) * cloud.height;
    for (std::size_t index = 0; index < point_count;
         ++index, ++x, ++y, ++z, ++intensity) {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
        continue;
      }
      const tf2::Vector3 point =
          output_from_cloud * tf2::Vector3(*x, *y, *z);
      if (!std::isfinite(point.x()) || !std::isfinite(point.y()) ||
          !std::isfinite(point.z())) {
        continue;
      }
      const VoxelKey key{
          static_cast<std::int64_t>(std::floor(point.x() / voxel_size_)),
          static_cast<std::int64_t>(std::floor(point.y() / voxel_size_)),
          static_cast<std::int64_t>(std::floor(point.z() / voxel_size_))};
      KeyframeVoxelValue& value = keyframe_voxels[key];
      if (value.point_count == std::numeric_limits<std::uint32_t>::max()) {
        continue;
      }
      ++value.point_count;
      const double weight = 1.0 / value.point_count;
      value.mean_x += (point.x() - value.mean_x) * weight;
      value.mean_y += (point.y() - value.mean_y) * weight;
      value.mean_z += (point.z() - value.mean_z) * weight;
      const double finite_intensity = std::isfinite(*intensity) ? *intensity : 0.0;
      value.mean_intensity +=
          (finite_intensity - value.mean_intensity) * weight;
    }

    if (keyframe_voxels.empty()) {
      return false;
    }
    std::size_t merged_voxels = 0;
    for (const auto& item : keyframe_voxels) {
      auto found = voxels_.find(item.first);
      if (found == voxels_.end()) {
        if (voxels_.size() >= maximum_voxels_) {
          continue;
        }
        found = voxels_.emplace(item.first, VoxelValue()).first;
      }
      VoxelValue& value = found->second;
      if (value.keyframe_observation_count ==
          std::numeric_limits<std::uint32_t>::max()) {
        continue;
      }
      ++value.keyframe_observation_count;
      const double weight = 1.0 / value.keyframe_observation_count;
      const KeyframeVoxelValue& observation = item.second;
      value.mean_x += (observation.mean_x - value.mean_x) * weight;
      value.mean_y += (observation.mean_y - value.mean_y) * weight;
      value.mean_z += (observation.mean_z - value.mean_z) * weight;
      value.mean_intensity +=
          (observation.mean_intensity - value.mean_intensity) * weight;
      ++merged_voxels;
    }
    return merged_voxels > 0;
  } catch (const std::runtime_error&) {
    return false;
  }
}

sensor_msgs::PointCloud2 VoxelMapAccumulator::buildCloud(
    const ros::Time& stamp, const std::string& frame_id) const {
  sensor_msgs::PointCloud2 output;
  output.header.stamp = stamp;
  output.header.frame_id = frame_id;
  sensor_msgs::PointCloud2Modifier modifier(output);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
      sensor_msgs::PointField::FLOAT32, "z", 1,
      sensor_msgs::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::PointField::FLOAT32);
  modifier.resize(confirmedVoxelCount());
  sensor_msgs::PointCloud2Iterator<float> x(output, "x");
  sensor_msgs::PointCloud2Iterator<float> y(output, "y");
  sensor_msgs::PointCloud2Iterator<float> z(output, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(output, "intensity");
  for (const auto& item : voxels_) {
    if (item.second.keyframe_observation_count <
        minimum_keyframe_observations_) {
      continue;
    }
    *x = static_cast<float>(item.second.mean_x);
    *y = static_cast<float>(item.second.mean_y);
    *z = static_cast<float>(item.second.mean_z);
    *intensity = static_cast<float>(item.second.mean_intensity);
    ++x;
    ++y;
    ++z;
    ++intensity;
  }
  output.is_dense = true;
  return output;
}

void VoxelMapAccumulator::clear() { voxels_.clear(); }

std::size_t VoxelMapAccumulator::voxelCount() const { return voxels_.size(); }

std::size_t VoxelMapAccumulator::confirmedVoxelCount() const {
  return static_cast<std::size_t>(std::count_if(
      voxels_.begin(), voxels_.end(), [this](const auto& item) {
        return item.second.keyframe_observation_count >=
               minimum_keyframe_observations_;
      }));
}

}  // namespace competition_slam
