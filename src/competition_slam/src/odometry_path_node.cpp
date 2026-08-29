#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace competition_slam {

class OdometryPathNode {
 public:
  OdometryPathNode() : private_node_handle_("~") {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_,
        "/competition_slam/fastlio/odometry");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_,
        "/competition_slam/fastlio/corrected_path");
    private_node_handle_.param<std::string>("target_frame", target_frame_,
                                            "odom");
    private_node_handle_.param("minimum_interval", minimum_interval_, 0.1);
    private_node_handle_.param("minimum_translation", minimum_translation_,
                               0.01);
    private_node_handle_.param("minimum_rotation_degrees",
                               minimum_rotation_degrees_, 0.5);
    private_node_handle_.param("maximum_poses", maximum_poses_, 5000);

    if (!std::isfinite(minimum_interval_) || minimum_interval_ < 0.0) {
      minimum_interval_ = 0.1;
    }
    if (!std::isfinite(minimum_translation_) ||
        minimum_translation_ < 0.0) {
      minimum_translation_ = 0.01;
    }
    if (!std::isfinite(minimum_rotation_degrees_) ||
        minimum_rotation_degrees_ < 0.0) {
      minimum_rotation_degrees_ = 0.5;
    }
    if (maximum_poses_ < 2) maximum_poses_ = 2;
    minimum_rotation_radians_ =
        minimum_rotation_degrees_ * std::acos(-1.0) / 180.0;

    publisher_ =
        node_handle_.advertise<nav_msgs::Path>(output_topic_, 1, true);
    subscriber_ = node_handle_.subscribe(
        input_topic_, 20, &OdometryPathNode::odometryCallback, this);
    path_.header.frame_id = target_frame_;

    ROS_INFO(
        "校正轨迹节点已启动：%s -> %s，坐标系=%s，最多保留%d个位姿。",
        input_topic_.c_str(), output_topic_.c_str(), target_frame_.c_str(),
        maximum_poses_);
  }

 private:
  static bool validQuaternion(const geometry_msgs::Quaternion& message) {
    const double norm_squared =
        message.x * message.x + message.y * message.y +
        message.z * message.z + message.w * message.w;
    return std::isfinite(norm_squared) && norm_squared > 1e-12;
  }

  bool movedEnough(const geometry_msgs::Pose& current) const {
    if (!has_last_pose_) return true;
    const double dx = current.position.x - last_pose_.position.x;
    const double dy = current.position.y - last_pose_.position.y;
    const double dz = current.position.z - last_pose_.position.z;
    const double translation = std::sqrt(dx * dx + dy * dy + dz * dz);

    tf2::Quaternion previous;
    tf2::Quaternion next;
    tf2::fromMsg(last_pose_.orientation, previous);
    tf2::fromMsg(current.orientation, next);
    previous.normalize();
    next.normalize();
    const double dot = std::abs(previous.dot(next));
    const double rotation =
        2.0 * std::acos(std::max(0.0, std::min(1.0, dot)));
    return translation >= minimum_translation_ ||
           rotation >= minimum_rotation_radians_;
  }

  void clearPath() {
    path_.poses.clear();
    path_.header.stamp = ros::Time(0);
    last_stamp_ = ros::Time(0);
    has_last_pose_ = false;
    origin_seeded_ = false;
  }

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (message == nullptr || message->header.stamp.isZero() ||
        message->header.frame_id != target_frame_ ||
        !std::isfinite(message->pose.pose.position.x) ||
        !std::isfinite(message->pose.pose.position.y) ||
        !std::isfinite(message->pose.pose.position.z) ||
        !validQuaternion(message->pose.pose.orientation)) {
      ROS_WARN_THROTTLE(
          3.0, "校正轨迹等待%s坐标系且带有效仿真时间戳的里程计。",
          target_frame_.c_str());
      return;
    }

    if (!last_stamp_.isZero() &&
        message->header.stamp + ros::Duration(0.5) < last_stamp_) {
      clearPath();
      ROS_WARN("检测到仿真时间回退，已清空校正轨迹。");
    }
    if (!last_stamp_.isZero() && message->header.stamp <= last_stamp_) return;
    if (!last_stamp_.isZero() &&
        (message->header.stamp - last_stamp_).toSec() < minimum_interval_) {
      return;
    }

    // Path 的第一点显式固定为 odom 原点。第一帧里程计通常发生在
    // 机器狗已经站立之后，因此不能把它误当成坐标系原点。
    if (!origin_seeded_) {
      geometry_msgs::PoseStamped origin;
      origin.header.stamp = message->header.stamp;
      origin.header.frame_id = target_frame_;
      origin.pose.orientation.w = 1.0;
      path_.poses.push_back(origin);
      origin_seeded_ = true;
    }
    if (!movedEnough(message->pose.pose)) return;

    geometry_msgs::PoseStamped pose;
    pose.header.stamp = message->header.stamp;
    pose.header.frame_id = target_frame_;
    pose.pose = message->pose.pose;
    path_.poses.push_back(pose);
    if (static_cast<int>(path_.poses.size()) > maximum_poses_) {
      // 保留显式 odom 原点，只淘汰最早的实际运动位姿。
      const auto erase_position =
          path_.poses.begin() + (origin_seeded_ ? 1 : 0);
      path_.poses.erase(erase_position);
    }
    path_.header.stamp = message->header.stamp;
    path_.header.frame_id = target_frame_;
    last_stamp_ = message->header.stamp;
    last_pose_ = message->pose.pose;
    has_last_pose_ = true;
    publisher_.publish(path_);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber subscriber_;
  ros::Publisher publisher_;
  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  double minimum_interval_ = 0.1;
  double minimum_translation_ = 0.01;
  double minimum_rotation_degrees_ = 0.5;
  double minimum_rotation_radians_ = 0.0;
  int maximum_poses_ = 5000;
  nav_msgs::Path path_;
  ros::Time last_stamp_;
  geometry_msgs::Pose last_pose_;
  bool has_last_pose_ = false;
  bool origin_seeded_ = false;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "odometry_path");
  competition_slam::OdometryPathNode node;
  ros::spin();
  return 0;
}
