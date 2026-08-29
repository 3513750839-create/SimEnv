#include <competition_slam/odometry_frame_adapter.h>

#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cmath>
#include <map>

namespace competition_slam {

geometry_msgs::Pose OdometryFrameAdapter::composeBasePose(
    const geometry_msgs::Pose& fast_world_from_imu_message,
    const geometry_msgs::Transform& odom_from_fast_world_message,
    const geometry_msgs::Transform& imu_from_base_message) {
  tf2::Transform fast_world_from_imu;
  tf2::Transform odom_from_fast_world;
  tf2::Transform imu_from_base;
  tf2::fromMsg(fast_world_from_imu_message, fast_world_from_imu);
  tf2::fromMsg(odom_from_fast_world_message, odom_from_fast_world);
  tf2::fromMsg(imu_from_base_message, imu_from_base);

  geometry_msgs::Pose output;
  tf2::toMsg(odom_from_fast_world * fast_world_from_imu * imu_from_base,
             output);
  return output;
}

geometry_msgs::Transform OdometryFrameAdapter::calculateInitialAlignment(
    const geometry_msgs::Pose& fast_world_from_imu_message,
    const geometry_msgs::Transform& imu_from_base_message) {
  tf2::Transform fast_world_from_imu;
  tf2::Transform imu_from_base;
  tf2::fromMsg(fast_world_from_imu_message, fast_world_from_imu);
  tf2::fromMsg(imu_from_base_message, imu_from_base);

  return tf2::toMsg((fast_world_from_imu * imu_from_base).inverse());
}

geometry_msgs::Transform OdometryFrameAdapter::calculateAlignmentForBasePose(
    const geometry_msgs::Pose& fast_world_from_imu_message,
    const geometry_msgs::Transform& imu_from_base_message,
    const geometry_msgs::Pose& odom_from_base_message) {
  tf2::Transform fast_world_from_imu;
  tf2::Transform imu_from_base;
  tf2::Transform odom_from_base;
  tf2::fromMsg(fast_world_from_imu_message, fast_world_from_imu);
  tf2::fromMsg(imu_from_base_message, imu_from_base);
  tf2::fromMsg(odom_from_base_message, odom_from_base);
  return tf2::toMsg(odom_from_base *
                    (fast_world_from_imu * imu_from_base).inverse());
}

bool OdometryFrameAdapter::calculateGravityAlignedInitialBasePose(
    const geometry_msgs::Vector3& linear_acceleration_in_imu,
    const geometry_msgs::Transform& imu_from_base_message,
    geometry_msgs::Pose* const odom_from_base) {
  if (odom_from_base == nullptr) {
    return false;
  }

  const tf2::Vector3 acceleration_in_imu(
      linear_acceleration_in_imu.x, linear_acceleration_in_imu.y,
      linear_acceleration_in_imu.z);
  tf2::Transform imu_from_base;
  tf2::fromMsg(imu_from_base_message, imu_from_base);
  const tf2::Quaternion rotation = imu_from_base.getRotation();
  if (!std::isfinite(acceleration_in_imu.length2()) ||
      acceleration_in_imu.length2() < 1e-8 ||
      !std::isfinite(rotation.length2()) || rotation.length2() < 1e-8) {
    return false;
  }

  tf2::Vector3 world_up_in_base =
      imu_from_base.getBasis().transpose() * acceleration_in_imu;
  world_up_in_base.normalize();

  const tf2::Vector3 base_forward(1.0, 0.0, 0.0);
  tf2::Vector3 world_x_in_base =
      base_forward - world_up_in_base *
                         base_forward.dot(world_up_in_base);
  if (!std::isfinite(world_x_in_base.length2()) ||
      world_x_in_base.length2() < 1e-8) {
    return false;
  }
  world_x_in_base.normalize();
  tf2::Vector3 world_y_in_base =
      world_up_in_base.cross(world_x_in_base);
  world_y_in_base.normalize();

  const tf2::Matrix3x3 odom_from_base_rotation(
      world_x_in_base.x(), world_x_in_base.y(), world_x_in_base.z(),
      world_y_in_base.x(), world_y_in_base.y(), world_y_in_base.z(),
      world_up_in_base.x(), world_up_in_base.y(), world_up_in_base.z());
  tf2::Quaternion quaternion;
  odom_from_base_rotation.getRotation(quaternion);
  quaternion.normalize();
  if (quaternion.w() < 0.0) {
    quaternion = tf2::Quaternion(-quaternion.x(), -quaternion.y(),
                                 -quaternion.z(), -quaternion.w());
  }

  *odom_from_base = geometry_msgs::Pose();
  odom_from_base->orientation = tf2::toMsg(quaternion);
  return true;
}

bool OdometryFrameAdapter::calculateAbsoluteInitialBasePose(
    const geometry_msgs::Quaternion& world_from_imu_orientation,
    const geometry_msgs::Transform& imu_from_base_message,
    geometry_msgs::Pose* const world_from_base) {
  if (world_from_base == nullptr) {
    return false;
  }

  tf2::Quaternion world_from_imu;
  tf2::fromMsg(world_from_imu_orientation, world_from_imu);
  tf2::Transform imu_from_base;
  tf2::fromMsg(imu_from_base_message, imu_from_base);
  tf2::Quaternion imu_from_base_rotation = imu_from_base.getRotation();
  if (!std::isfinite(world_from_imu.length2()) ||
      world_from_imu.length2() < 1e-8 ||
      !std::isfinite(imu_from_base_rotation.length2()) ||
      imu_from_base_rotation.length2() < 1e-8) {
    return false;
  }

  world_from_imu.normalize();
  imu_from_base_rotation.normalize();
  tf2::Quaternion world_from_base_rotation =
      world_from_imu * imu_from_base_rotation;
  world_from_base_rotation.normalize();
  if (world_from_base_rotation.w() < 0.0) {
    world_from_base_rotation = tf2::Quaternion(
        -world_from_base_rotation.x(), -world_from_base_rotation.y(),
        -world_from_base_rotation.z(), -world_from_base_rotation.w());
  }

  *world_from_base = geometry_msgs::Pose();
  world_from_base->orientation = tf2::toMsg(world_from_base_rotation);
  return true;
}

bool OdometryFrameAdapter::jointsInFixedStand(
    const std::vector<std::string>& names,
    const std::vector<double>& positions, const double tolerance) {
  if (names.size() != positions.size()) {
    return false;
  }
  static const std::map<std::string, double> targets = {
      {"FR_hip_joint", 0.0}, {"FR_thigh_joint", 0.9},
      {"FR_calf_joint", -1.8}, {"FL_hip_joint", 0.0},
      {"FL_thigh_joint", 0.9}, {"FL_calf_joint", -1.8},
      {"RR_hip_joint", 0.0}, {"RR_thigh_joint", 0.9},
      {"RR_calf_joint", -1.8}, {"RL_hip_joint", 0.0},
      {"RL_thigh_joint", 0.9}, {"RL_calf_joint", -1.8}};
  std::map<std::string, double> measured;
  for (std::size_t index = 0; index < names.size(); ++index) {
    measured[names[index]] = positions[index];
  }
  for (const auto& target : targets) {
    const auto found = measured.find(target.first);
    if (found == measured.end() || !std::isfinite(found->second) ||
        std::abs(found->second - target.second) > tolerance) {
      return false;
    }
  }
  return true;
}

bool OdometryFrameAdapter::jointsAreStationary(
    const std::vector<double>& velocities, const double maximum_joint_speed) {
  if (velocities.empty()) {
    return false;
  }
  for (const double velocity : velocities) {
    if (!std::isfinite(velocity) ||
        std::abs(velocity) > maximum_joint_speed) {
      return false;
    }
  }
  return true;
}

bool OdometryFrameAdapter::imuIsStationary(
    const geometry_msgs::Vector3& angular_velocity,
    const geometry_msgs::Vector3& linear_acceleration,
    const double maximum_angular_speed, const double gravity,
    const double acceleration_tolerance) {
  const double angular_speed = std::sqrt(
      angular_velocity.x * angular_velocity.x +
      angular_velocity.y * angular_velocity.y +
      angular_velocity.z * angular_velocity.z);
  const double acceleration_norm = std::sqrt(
      linear_acceleration.x * linear_acceleration.x +
      linear_acceleration.y * linear_acceleration.y +
      linear_acceleration.z * linear_acceleration.z);
  return std::isfinite(angular_speed) && std::isfinite(acceleration_norm) &&
         angular_speed <= maximum_angular_speed &&
         std::abs(acceleration_norm - gravity) <= acceleration_tolerance;
}

geometry_msgs::Pose StationaryPoseStabilizer::update(
    const geometry_msgs::Pose& input, const bool stationary) {
  if (!stationary) {
    locked_ = false;
    return input;
  }
  if (!locked_) {
    held_pose_ = input;
    locked_ = true;
  }
  return held_pose_;
}

void StationaryPoseStabilizer::reset() {
  locked_ = false;
  held_pose_ = geometry_msgs::Pose();
}

}  // namespace competition_slam
