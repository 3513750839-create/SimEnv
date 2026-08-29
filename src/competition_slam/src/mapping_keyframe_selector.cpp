#include <competition_slam/mapping_keyframe_selector.h>

#include <cmath>
#include <stdexcept>

namespace competition_slam {
namespace {

bool isPoseValid(const geometry_msgs::Pose& pose) {
  const auto& q = pose.orientation;
  const double length_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(pose.position.x) &&
         std::isfinite(pose.position.y) &&
         std::isfinite(pose.position.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) &&
         std::isfinite(q.z) && std::isfinite(q.w) &&
         std::isfinite(length_squared) && length_squared > 1e-8;
}

double yawFromPose(const geometry_msgs::Pose& pose) {
  const auto& q = pose.orientation;
  const double length = std::sqrt(q.x * q.x + q.y * q.y +
                                  q.z * q.z + q.w * q.w);
  const double x = q.x / length;
  const double y = q.y / length;
  const double z = q.z / length;
  const double w = q.w / length;
  return std::atan2(2.0 * (w * z + x * y),
                    1.0 - 2.0 * (y * y + z * z));
}

double shortestAngularDistance(const double from, const double to) {
  const double difference = to - from;
  return std::atan2(std::sin(difference), std::cos(difference));
}

}  // namespace

MappingKeyframeSelector::MappingKeyframeSelector(
    const int bootstrap_keyframes, const double minimum_translation,
    const double minimum_yaw_radians,
    const double maximum_angular_speed_rms)
    : bootstrap_keyframes_(bootstrap_keyframes),
      minimum_translation_(minimum_translation),
      minimum_yaw_radians_(minimum_yaw_radians),
      maximum_angular_speed_rms_(maximum_angular_speed_rms) {
  if (bootstrap_keyframes_ < 0 ||
      !std::isfinite(minimum_translation_) || minimum_translation_ < 0.0 ||
      !std::isfinite(minimum_yaw_radians_) || minimum_yaw_radians_ < 0.0 ||
      !std::isfinite(maximum_angular_speed_rms_) ||
      maximum_angular_speed_rms_ < 0.0) {
    throw std::invalid_argument("invalid mapping keyframe parameters");
  }
}

bool MappingKeyframeSelector::isCandidate(
    const geometry_msgs::Pose& pose,
    const double angular_speed_rms) const {
  if (!isPoseValid(pose) || !std::isfinite(angular_speed_rms) ||
      angular_speed_rms > maximum_angular_speed_rms_) {
    return false;
  }
  if (!has_last_accepted_pose_ ||
      accepted_keyframe_count_ < bootstrap_keyframes_) {
    return true;
  }

  const double dx = pose.position.x - last_accepted_pose_.position.x;
  const double dy = pose.position.y - last_accepted_pose_.position.y;
  const double translation = std::hypot(dx, dy);
  const double yaw_difference = std::abs(shortestAngularDistance(
      yawFromPose(last_accepted_pose_), yawFromPose(pose)));
  return translation >= minimum_translation_ ||
         yaw_difference >= minimum_yaw_radians_;
}

bool MappingKeyframeSelector::isStationaryRefreshCandidate(
    const geometry_msgs::Pose& pose, const double angular_speed_rms) const {
  if (!isPoseValid(pose) || !std::isfinite(angular_speed_rms) ||
      angular_speed_rms > maximum_angular_speed_rms_ ||
      !has_last_accepted_pose_ ||
      accepted_keyframe_count_ < bootstrap_keyframes_) {
    return false;
  }

  const double dx = pose.position.x - last_accepted_pose_.position.x;
  const double dy = pose.position.y - last_accepted_pose_.position.y;
  const double translation = std::hypot(dx, dy);
  const double yaw_difference = std::abs(shortestAngularDistance(
      yawFromPose(last_accepted_pose_), yawFromPose(pose)));
  // 使用运动关键帧阈值的一半作为静止判据，避免慢速行走时被误判为补帧。
  return translation <= 0.5 * minimum_translation_ &&
         yaw_difference <= 0.5 * minimum_yaw_radians_;
}

bool MappingKeyframeSelector::commitAccepted(
    const geometry_msgs::Pose& pose) {
  if (!isPoseValid(pose)) {
    return false;
  }
  last_accepted_pose_ = pose;
  has_last_accepted_pose_ = true;
  ++accepted_keyframe_count_;
  return true;
}

bool MappingKeyframeSelector::shouldAccept(const geometry_msgs::Pose& pose,
                                           const double angular_speed_rms) {
  return isCandidate(pose, angular_speed_rms) && commitAccepted(pose);
}

void MappingKeyframeSelector::clear() {
  has_last_accepted_pose_ = false;
  last_accepted_pose_ = geometry_msgs::Pose();
  accepted_keyframe_count_ = 0;
}

int MappingKeyframeSelector::acceptedKeyframeCount() const {
  return accepted_keyframe_count_;
}

}  // namespace competition_slam
