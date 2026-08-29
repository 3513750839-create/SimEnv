#pragma once

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/Vector3.h>

#include <string>
#include <vector>

namespace competition_slam {

class OdometryFrameAdapter {
 public:
  static geometry_msgs::Pose composeBasePose(
      const geometry_msgs::Pose& fast_world_from_imu,
      const geometry_msgs::Transform& odom_from_fast_world,
      const geometry_msgs::Transform& imu_from_base);

  static geometry_msgs::Transform calculateInitialAlignment(
      const geometry_msgs::Pose& fast_world_from_imu,
      const geometry_msgs::Transform& imu_from_base);

  static geometry_msgs::Transform calculateAlignmentForBasePose(
      const geometry_msgs::Pose& fast_world_from_imu,
      const geometry_msgs::Transform& imu_from_base,
      const geometry_msgs::Pose& odom_from_base);

  static bool calculateGravityAlignedInitialBasePose(
      const geometry_msgs::Vector3& linear_acceleration_in_imu,
      const geometry_msgs::Transform& imu_from_base,
      geometry_msgs::Pose* odom_from_base);

  static bool calculateAbsoluteInitialBasePose(
      const geometry_msgs::Quaternion& world_from_imu_orientation,
      const geometry_msgs::Transform& imu_from_base,
      geometry_msgs::Pose* world_from_base);

  static bool jointsInFixedStand(const std::vector<std::string>& names,
                                 const std::vector<double>& positions,
                                 double tolerance);

  static bool jointsAreStationary(const std::vector<double>& velocities,
                                  double maximum_joint_speed);

  static bool imuIsStationary(
      const geometry_msgs::Vector3& angular_velocity,
      const geometry_msgs::Vector3& linear_acceleration,
      double maximum_angular_speed, double gravity,
      double acceleration_tolerance);
};

// Fast-LIO 在完全静止、几何约束退化的场景中仍可能产生厘米级平移抖动。
// 该稳定器只冻结对外发布的机器人基座位姿，不修改 Fast-LIO 世界坐标系，
// 因而不会改变已经累计的三维地图坐标。
class StationaryPoseStabilizer {
 public:
  geometry_msgs::Pose update(const geometry_msgs::Pose& input,
                             bool stationary);
  void reset();
  bool locked() const { return locked_; }

 private:
  bool locked_ = false;
  geometry_msgs::Pose held_pose_;
};

}  // namespace competition_slam
