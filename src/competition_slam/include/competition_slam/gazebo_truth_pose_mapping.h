#pragma once

#include <ros/time.h>

#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

namespace competition_slam {

struct PoseSample {
  ros::Time stamp;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
};

struct AxisAlignedBox {
  // 覆盖 A1 机身、腿和脚下支撑面的局部 footprint；盒外点云不受影响。
  double minimum_x = -0.60;
  double maximum_x = 1.00;
  double minimum_y = -0.80;
  double maximum_y = 0.80;
  double minimum_z = -0.65;
  double maximum_z = 0.20;
};

bool validAxisAlignedBox(const AxisAlignedBox& box);
bool pointInsideAxisAlignedBox(const Eigen::Vector3d& point,
                               const AxisAlignedBox& box);

// 将 Gazebo/map 中的绝对位姿转换为以出生 base 为原点、方向也与出生
// base 一致的 odom 位姿。
bool rebasePoseToInitialBase(const Eigen::Isometry3d& map_from_initial_base,
                             const Eigen::Isometry3d& map_from_base,
                             Eigen::Isometry3d* odom_from_base);

bool composeTruthFromFastLio(const Eigen::Isometry3d& truth_odom_from_base,
                             const Eigen::Isometry3d& fast_world_from_imu,
                             const Eigen::Isometry3d& imu_from_base,
                             Eigen::Isometry3d* truth_from_fast_world);

bool chooseNearestPose(const std::deque<PoseSample>& samples,
                       const ros::Time& stamp, double max_age,
                       PoseSample* result);

class TruthVoxelMap {
 public:
  void clear();

  void insert(const std::vector<Eigen::Vector4f>& points, double voxel_size,
              std::size_t max_voxels);

  std::vector<Eigen::Vector4f> snapshot() const;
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

  std::unordered_map<VoxelKey, Eigen::Vector4f, VoxelKeyHash> voxels_;
};

}  // namespace competition_slam
