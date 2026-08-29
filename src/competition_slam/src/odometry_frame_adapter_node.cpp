#include <competition_slam/odometry_frame_adapter.h>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Bool.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <string>

namespace competition_slam {

class OdometryFrameAdapterNode {
 public:
  OdometryFrameAdapterNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_,
        "/competition_slam/fastlio/raw_odometry");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_, "/competition_slam/fastlio/odometry");
    private_node_handle_.param<std::string>("imu_frame", imu_frame_,
                                            "livox_imu_link");
    private_node_handle_.param<std::string>("odom_frame", odom_frame_,
                                            "odom");
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param("stationary_joint_tolerance",
                               stationary_joint_tolerance_, 0.15);
    private_node_handle_.param("stationary_maximum_joint_speed",
                               stationary_maximum_joint_speed_, 0.5);
    private_node_handle_.param("stationary_maximum_angular_speed",
                               stationary_maximum_angular_speed_, 0.05);
    private_node_handle_.param("stationary_acceleration_tolerance",
                               stationary_acceleration_tolerance_, 1.0);
    private_node_handle_.param("stationary_maximum_message_age",
                               stationary_maximum_message_age_, 0.25);
    private_node_handle_.param("required_stationary_imu_samples",
                               required_stationary_imu_samples_, 100);
    private_node_handle_.param("stationary_pose_hold_enabled",
                               stationary_pose_hold_enabled_, true);
    private_node_handle_.param<std::string>(
        "leveling_ready_topic", leveling_ready_topic_,
        "/competition_slam/fastlio/leveling_ready");
    if (required_stationary_imu_samples_ < 1) {
      ROS_WARN("required_stationary_imu_samples 必须大于 0，改用 1。");
      required_stationary_imu_samples_ = 1;
    }

    publisher_ = node_handle_.advertise<nav_msgs::Odometry>(output_topic_, 20);
    leveling_ready_publisher_ =
        node_handle_.advertise<std_msgs::Bool>(leveling_ready_topic_, 1, true);
    publishLevelingReady(false);
    subscriber_ = node_handle_.subscribe(
        input_topic_, 20, &OdometryFrameAdapterNode::odometryCallback, this);
    joint_subscriber_ = node_handle_.subscribe(
        "/a1_gazebo/joint_states", 5,
        &OdometryFrameAdapterNode::jointCallback, this);
    imu_subscriber_ = node_handle_.subscribe(
        "/livox/imu", 20, &OdometryFrameAdapterNode::imuCallback, this);
  }

 private:
  void jointCallback(const sensor_msgs::JointState::ConstPtr& message) {
    joint_fixed_stand_ = OdometryFrameAdapter::jointsInFixedStand(
        message->name, message->position, stationary_joint_tolerance_);
    joint_stationary_ = OdometryFrameAdapter::jointsAreStationary(
        message->velocity, stationary_maximum_joint_speed_);
    joint_stamp_ = message->header.stamp;
  }

  void imuCallback(const sensor_msgs::Imu::ConstPtr& message) {
    if (!last_imu_stamp_.isZero() && message->header.stamp < last_imu_stamp_) {
      resetLeveling("检测到仿真时间回退，重新累计稳定 IMU 样本。");
    }
    last_imu_stamp_ = message->header.stamp;
    imu_stationary_ = OdometryFrameAdapter::imuIsStationary(
        message->angular_velocity, message->linear_acceleration,
        stationary_maximum_angular_speed_, 9.81,
        stationary_acceleration_tolerance_);
    imu_stamp_ = message->header.stamp;

    const bool joint_sample_fresh =
        !joint_stamp_.isZero() && message->header.stamp >= joint_stamp_ &&
        (message->header.stamp - joint_stamp_).toSec() <=
            stationary_maximum_message_age_;
    if (!alignment_ready_ && joint_fixed_stand_ && joint_stationary_ &&
        joint_sample_fresh && imu_stationary_) {
      tf2::Quaternion orientation;
      tf2::fromMsg(message->orientation, orientation);
      if (!std::isfinite(orientation.length2()) ||
          orientation.length2() < 1e-8) {
        clearGravitySamples();
        ROS_WARN_THROTTLE(
            2.0, "雷达 IMU 未提供有效绝对姿态，无法对齐 Gazebo 世界航向。");
        return;
      }
      orientation.normalize();
      if (stationary_imu_sample_count_ == 0) {
        reference_orientation_ = orientation;
      } else if (orientation.dot(reference_orientation_) < 0.0) {
        orientation = tf2::Quaternion(-orientation.x(), -orientation.y(),
                                      -orientation.z(), -orientation.w());
      }
      accumulated_acceleration_.x += message->linear_acceleration.x;
      accumulated_acceleration_.y += message->linear_acceleration.y;
      accumulated_acceleration_.z += message->linear_acceleration.z;
      accumulated_orientation_.setX(accumulated_orientation_.x() +
                                    orientation.x());
      accumulated_orientation_.setY(accumulated_orientation_.y() +
                                    orientation.y());
      accumulated_orientation_.setZ(accumulated_orientation_.z() +
                                    orientation.z());
      accumulated_orientation_.setW(accumulated_orientation_.w() +
                                    orientation.w());
      ++stationary_imu_sample_count_;
      if (!gravity_samples_ready_ &&
          stationary_imu_sample_count_ >= required_stationary_imu_samples_) {
        averaged_acceleration_.x =
            accumulated_acceleration_.x / stationary_imu_sample_count_;
        averaged_acceleration_.y =
            accumulated_acceleration_.y / stationary_imu_sample_count_;
        averaged_acceleration_.z =
            accumulated_acceleration_.z / stationary_imu_sample_count_;
        if (!std::isfinite(accumulated_orientation_.length2()) ||
            accumulated_orientation_.length2() < 1e-8) {
          clearGravitySamples();
          return;
        }
        accumulated_orientation_.normalize();
        averaged_imu_orientation_ = tf2::toMsg(accumulated_orientation_);
        gravity_samples_ready_ = true;
        ROS_INFO("已累计 %d 个稳定雷达 IMU 样本，绝对姿态与重力输入已就绪。",
                 stationary_imu_sample_count_);
      }
    } else if (!alignment_ready_) {
      gravity_samples_ready_ = false;
      clearGravitySamples();
    }
  }

  void clearGravitySamples() {
    stationary_imu_sample_count_ = 0;
    accumulated_acceleration_ = geometry_msgs::Vector3();
    averaged_acceleration_ = geometry_msgs::Vector3();
    accumulated_orientation_ = tf2::Quaternion(0.0, 0.0, 0.0, 0.0);
    reference_orientation_ = tf2::Quaternion(0.0, 0.0, 0.0, 1.0);
    averaged_imu_orientation_ = geometry_msgs::Quaternion();
  }

  void publishLevelingReady(const bool ready) {
    std_msgs::Bool message;
    message.data = ready;
    leveling_ready_publisher_.publish(message);
  }

  void resetLeveling(const char* const reason) {
    alignment_ready_ = false;
    gravity_samples_ready_ = false;
    fast_world_frame_.clear();
    clearGravitySamples();
    pose_stabilizer_.reset();
    publishLevelingReady(false);
    ROS_WARN("%s", reason);
  }

  bool robotIsStationary(const ros::Time& stamp) const {
    return joint_stationary_ && imu_stationary_ && !joint_stamp_.isZero() &&
           !imu_stamp_.isZero() &&
           std::abs((stamp - joint_stamp_).toSec()) <=
               stationary_maximum_message_age_ &&
           std::abs((stamp - imu_stamp_).toSec()) <=
               stationary_maximum_message_age_;
  }

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& input) {
    geometry_msgs::TransformStamped imu_from_base;
    try {
      imu_from_base = transform_buffer_.lookupTransform(
          imu_frame_, base_frame_, input->header.stamp, ros::Duration(0.05));
    } catch (const tf2::TransformException& exception) {
      ROS_ERROR_THROTTLE(
          2.0,
          "无法查询 %s <- %s 外参，暂不发布 Fast-LIO 基座位姿: %s",
          imu_frame_.c_str(), base_frame_.c_str(), exception.what());
      return;
    }

    if (!alignment_ready_) {
      if (!gravity_samples_ready_) {
        ROS_WARN_THROTTLE(
            2.0,
            "正在等待 %d 个连续稳定雷达 IMU 样本，暂不建立水平 odom。",
            required_stationary_imu_samples_);
        return;
      }
      if (!joint_fixed_stand_ || !robotIsStationary(input->header.stamp)) {
        ROS_WARN_THROTTLE(
            2.0, "稳定姿态样本已就绪，但机器人当前不再稳定站立，暂不建立对齐。");
        return;
      }
      if (input->header.frame_id.empty()) {
        ROS_ERROR_THROTTLE(2.0,
                           "Fast-LIO 原始里程计缺少世界坐标系，无法建立水平对齐。");
        return;
      }
      fast_world_frame_ = input->header.frame_id;
      geometry_msgs::Pose initial_base_pose;
      if (!OdometryFrameAdapter::calculateAbsoluteInitialBasePose(
              averaged_imu_orientation_, imu_from_base.transform,
              &initial_base_pose)) {
        gravity_samples_ready_ = false;
        clearGravitySamples();
        ROS_ERROR_THROTTLE(
            2.0, "稳定 IMU 绝对姿态退化，已清空样本并重新等待对齐。");
        return;
      }
      odom_from_fast_world_ =
          OdometryFrameAdapter::calculateAlignmentForBasePose(
              input->pose.pose, imu_from_base.transform, initial_base_pose);

      alignment_ready_ = true;
      publishLevelingReady(true);
      ROS_INFO("已根据稳定 IMU 绝对姿态建立 Gazebo 世界轴对齐：%s -> %s。",
               odom_frame_.c_str(), fast_world_frame_.c_str());
    } else if (input->header.frame_id != fast_world_frame_) {
      ROS_ERROR_THROTTLE(
          2.0, "Fast-LIO 世界坐标系从 %s 变为 %s，拒绝发布不连续里程计。",
          fast_world_frame_.c_str(), input->header.frame_id.c_str());
      return;
    }

    // odom -> fastlio_odom 只能在初始化时建立一次。累计地图中的
    // 历史点已经固定在 odom 中，运行期重新锚定该变换会使新旧
    // 关键帧使用不同坐标基准，从而生成双墙和重影。

    geometry_msgs::TransformStamped alignment;
    alignment.header.stamp = input->header.stamp;
    alignment.header.frame_id = odom_frame_;
    alignment.child_frame_id = fast_world_frame_;
    alignment.transform = odom_from_fast_world_;
    transform_broadcaster_.sendTransform(alignment);

    nav_msgs::Odometry output = *input;
    output.header.frame_id = odom_frame_;
    output.child_frame_id = base_frame_;
    const geometry_msgs::Pose measured_base_pose =
        OdometryFrameAdapter::composeBasePose(
        input->pose.pose, odom_from_fast_world_, imu_from_base.transform);
    const bool hold_stationary_pose =
        stationary_pose_hold_enabled_ && robotIsStationary(input->header.stamp);
    const bool was_locked = pose_stabilizer_.locked();
    output.pose.pose = pose_stabilizer_.update(measured_base_pose,
                                               hold_stationary_pose);
    if (!was_locked && pose_stabilizer_.locked()) {
      ROS_INFO("机器人已确认静止，锁定对外基座位姿以抑制 Fast-LIO 平移抖动。");
    } else if (was_locked && !pose_stabilizer_.locked()) {
      ROS_INFO("检测到机器人运动，解除静止位姿锁定。");
    }
    if (pose_stabilizer_.locked()) {
      output.twist.twist = geometry_msgs::Twist();
    }
    publisher_.publish(output);

    // Fast-LIO 三维建图直接使用完整姿态；本适配器独占发布 odom -> base，
    // 同时保留 odom -> fastlio_odom 供 Fast-LIO 三维输出接入 TF 树。
    geometry_msgs::TransformStamped odom_from_base = alignment;
    odom_from_base.child_frame_id = base_frame_;
    odom_from_base.transform.translation.x = output.pose.pose.position.x;
    odom_from_base.transform.translation.y = output.pose.pose.position.y;
    odom_from_base.transform.translation.z = output.pose.pose.position.z;
    odom_from_base.transform.rotation = output.pose.pose.orientation;
    transform_broadcaster_.sendTransform(odom_from_base);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber subscriber_;
  ros::Subscriber joint_subscriber_;
  ros::Subscriber imu_subscriber_;
  ros::Publisher publisher_;
  ros::Publisher leveling_ready_publisher_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  tf2_ros::TransformBroadcaster transform_broadcaster_;
  geometry_msgs::Transform odom_from_fast_world_;
  StationaryPoseStabilizer pose_stabilizer_;
  geometry_msgs::Vector3 accumulated_acceleration_;
  geometry_msgs::Vector3 averaged_acceleration_;
  geometry_msgs::Quaternion averaged_imu_orientation_;
  tf2::Quaternion accumulated_orientation_{0.0, 0.0, 0.0, 0.0};
  tf2::Quaternion reference_orientation_{0.0, 0.0, 0.0, 1.0};
  bool alignment_ready_ = false;
  bool gravity_samples_ready_ = false;
  bool joint_fixed_stand_ = false;
  bool joint_stationary_ = false;
  bool imu_stationary_ = false;
  bool stationary_pose_hold_enabled_ = true;
  ros::Time joint_stamp_;
  ros::Time imu_stamp_;
  ros::Time last_imu_stamp_;
  double stationary_joint_tolerance_ = 0.15;
  double stationary_maximum_joint_speed_ = 0.5;
  double stationary_maximum_angular_speed_ = 0.05;
  double stationary_acceleration_tolerance_ = 1.0;
  double stationary_maximum_message_age_ = 0.25;
  int required_stationary_imu_samples_ = 100;
  int stationary_imu_sample_count_ = 0;
  std::string fast_world_frame_;
  std::string input_topic_;
  std::string output_topic_;
  std::string imu_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string leveling_ready_topic_;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "odometry_frame_adapter");
  competition_slam::OdometryFrameAdapterNode node;
  ros::spin();
  return 0;
}
