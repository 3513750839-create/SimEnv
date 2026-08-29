#pragma once

#include <geometry_msgs/Transform.h>
#include <ros/time.h>
#include <sensor_msgs/PointCloud2.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>

namespace competition_slam {

class VoxelMapAccumulator {
 public:
  VoxelMapAccumulator(double voxel_size, std::size_t maximum_voxels,
                      std::uint32_t minimum_keyframe_observations);

  bool addCloud(const sensor_msgs::PointCloud2& cloud,
                const geometry_msgs::Transform& output_from_cloud);
  sensor_msgs::PointCloud2 buildCloud(const ros::Time& stamp,
                                      const std::string& frame_id) const;
  void clear();
  std::size_t voxelCount() const;
  std::size_t confirmedVoxelCount() const;

 private:
  struct VoxelKey {
    std::int64_t x;
    std::int64_t y;
    std::int64_t z;

    bool operator==(const VoxelKey& other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& key) const;
  };

  struct VoxelValue {
    double mean_x = 0.0;
    double mean_y = 0.0;
    double mean_z = 0.0;
    double mean_intensity = 0.0;
    std::uint32_t keyframe_observation_count = 0;
  };

  struct KeyframeVoxelValue {
    double mean_x = 0.0;
    double mean_y = 0.0;
    double mean_z = 0.0;
    double mean_intensity = 0.0;
    std::uint32_t point_count = 0;
  };

  double voxel_size_;
  std::size_t maximum_voxels_;
  std::uint32_t minimum_keyframe_observations_;
  std::unordered_map<VoxelKey, VoxelValue, VoxelKeyHash> voxels_;
};

}  // namespace competition_slam
