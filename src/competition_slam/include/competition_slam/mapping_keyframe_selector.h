#pragma once

#include <geometry_msgs/Pose.h>

namespace competition_slam {

class MappingKeyframeSelector {
 public:
  MappingKeyframeSelector(int bootstrap_keyframes,
                          double minimum_translation,
                          double minimum_yaw_radians,
                          double maximum_angular_speed_rms);

  bool isCandidate(const geometry_msgs::Pose& pose,
                   double angular_speed_rms) const;
  // 静止补帧只允许很小的位姿抖动，并且不改变运动关键帧锚点。
  bool isStationaryRefreshCandidate(const geometry_msgs::Pose& pose,
                                    double angular_speed_rms) const;
  bool commitAccepted(const geometry_msgs::Pose& pose);
  bool shouldAccept(const geometry_msgs::Pose& pose,
                    double angular_speed_rms);
  void clear();
  int acceptedKeyframeCount() const;

 private:
  int bootstrap_keyframes_;
  double minimum_translation_;
  double minimum_yaw_radians_;
  double maximum_angular_speed_rms_;
  bool has_last_accepted_pose_ = false;
  geometry_msgs::Pose last_accepted_pose_;
  int accepted_keyframe_count_ = 0;
};

}  // namespace competition_slam
