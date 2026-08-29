#include <competition_slam/gazebo_truth_pose_mapping.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace competition_slam {
namespace {

bool finiteTransform(const Eigen::Isometry3d& transform) {
  return transform.matrix().array().isFinite().all();
}

}  // namespace

bool validAxisAlignedBox(const AxisAlignedBox& box) {
  return std::isfinite(box.minimum_x) && std::isfinite(box.maximum_x) &&
         std::isfinite(box.minimum_y) && std::isfinite(box.maximum_y) &&
         std::isfinite(box.minimum_z) && std::isfinite(box.maximum_z) &&
         box.minimum_x < box.maximum_x &&
         box.minimum_y < box.maximum_y && box.minimum_z < box.maximum_z;
}

bool pointInsideAxisAlignedBox(const Eigen::Vector3d& point,
                               const AxisAlignedBox& box) {
  return point.array().isFinite().all() && validAxisAlignedBox(box) &&
         point.x() >= box.minimum_x && point.x() <= box.maximum_x &&
         point.y() >= box.minimum_y && point.y() <= box.maximum_y &&
         point.z() >= box.minimum_z && point.z() <= box.maximum_z;
}

bool rebasePoseToInitialBase(
    const Eigen::Isometry3d& map_from_initial_base,
    const Eigen::Isometry3d& map_from_base,
    Eigen::Isometry3d* const odom_from_base) {
  if (odom_from_base == nullptr ||
      !finiteTransform(map_from_initial_base) ||
      !finiteTransform(map_from_base) ||
      std::abs(map_from_initial_base.linear().determinant()) < 1e-9) {
    return false;
  }
  *odom_from_base = map_from_initial_base.inverse() * map_from_base;
  return finiteTransform(*odom_from_base);
}

bool composeTruthFromFastLio(
    const Eigen::Isometry3d& truth_odom_from_base,
    const Eigen::Isometry3d& fast_world_from_imu,
    const Eigen::Isometry3d& imu_from_base,
    Eigen::Isometry3d* const truth_from_fast_world) {
  if (truth_from_fast_world == nullptr ||
      !finiteTransform(truth_odom_from_base) ||
      !finiteTransform(fast_world_from_imu) || !finiteTransform(imu_from_base)) {
    return false;
  }

  const Eigen::Isometry3d fast_world_from_base =
      fast_world_from_imu * imu_from_base;
  if (!finiteTransform(fast_world_from_base) ||
      std::abs(fast_world_from_base.linear().determinant()) < 1e-9) {
    return false;
  }
  *truth_from_fast_world =
      truth_odom_from_base * fast_world_from_base.inverse();
  return finiteTransform(*truth_from_fast_world);
}

bool chooseNearestPose(const std::deque<PoseSample>& samples,
                       const ros::Time& stamp, const double max_age,
                       PoseSample* const result) {
  if (result == nullptr || samples.empty() || stamp.isZero() ||
      !std::isfinite(max_age) || max_age < 0.0) {
    return false;
  }

  const PoseSample* nearest = nullptr;
  double nearest_age = std::numeric_limits<double>::infinity();
  for (const auto& sample : samples) {
    if (sample.stamp.isZero() || !finiteTransform(sample.pose)) continue;
    const double age = std::abs((sample.stamp - stamp).toSec());
    if (std::isfinite(age) && age < nearest_age) {
      nearest = &sample;
      nearest_age = age;
    }
  }
  if (nearest == nullptr || nearest_age > max_age) return false;
  *result = *nearest;
  return true;
}

std::size_t TruthVoxelMap::VoxelKeyHash::operator()(
    const VoxelKey& key) const {
  const auto hash_coordinate = [](const std::int64_t value) {
    return std::hash<std::int64_t>{}(value);
  };
  std::size_t seed = hash_coordinate(key.x);
  seed ^= hash_coordinate(key.y) + static_cast<std::size_t>(0x9e3779b9) +
          (seed << 6U) + (seed >> 2U);
  seed ^= hash_coordinate(key.z) + static_cast<std::size_t>(0x9e3779b9) +
          (seed << 6U) + (seed >> 2U);
  return seed;
}

void TruthVoxelMap::clear() { voxels_.clear(); }

void TruthVoxelMap::insert(const std::vector<Eigen::Vector4f>& points,
                           const double voxel_size,
                           const std::size_t max_voxels) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0 || max_voxels == 0U) {
    return;
  }
  const double inverse_size = 1.0 / voxel_size;
  for (const auto& point : points) {
    if (!point.array().isFinite().all()) continue;
    const VoxelKey key{
        static_cast<std::int64_t>(std::floor(point.x() * inverse_size)),
        static_cast<std::int64_t>(std::floor(point.y() * inverse_size)),
        static_cast<std::int64_t>(std::floor(point.z() * inverse_size))};
    if (voxels_.find(key) != voxels_.end()) continue;
    if (voxels_.size() >= max_voxels) break;
    voxels_.emplace(key, point);
  }
}

std::vector<Eigen::Vector4f> TruthVoxelMap::snapshot() const {
  std::vector<Eigen::Vector4f> points;
  points.reserve(voxels_.size());
  for (const auto& entry : voxels_) points.push_back(entry.second);
  return points;
}

}  // namespace competition_slam
