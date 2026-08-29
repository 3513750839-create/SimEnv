#include <competition_slam/imu_angular_speed_window.h>
#include <competition_slam/mapping_keyframe_selector.h>
#include <competition_slam/voxel_map_accumulator.h>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Transform.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace competition_slam {

class VoxelMapAccumulatorNode {
 public:
  VoxelMapAccumulatorNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_,
        "/competition_slam/fastlio/cloud_registered");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_, "/competition_slam/fastlio/map");
    private_node_handle_.param<std::string>(
        "leveling_ready_topic", leveling_ready_topic_,
        "/competition_slam/fastlio/leveling_ready");
    private_node_handle_.param<std::string>("output_frame", output_frame_,
                                            "odom");
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param<std::string>("imu_topic", imu_topic_,
                                            "/livox/imu");
    private_node_handle_.param("voxel_size", voxel_size_, 0.05);
    private_node_handle_.param("publish_period", publish_period_, 1.0);
    private_node_handle_.param("scan_duration", scan_duration_, 0.2);
    private_node_handle_.param("minimum_keyframe_translation",
                               minimum_keyframe_translation_, 0.15);
    private_node_handle_.param("minimum_keyframe_yaw_degrees",
                               minimum_keyframe_yaw_degrees_, 3.0);
    private_node_handle_.param("maximum_angular_speed_rms",
                               maximum_angular_speed_rms_, 0.5);
    private_node_handle_.param("stationary_refresh_enabled",
                               stationary_refresh_enabled_, true);
    private_node_handle_.param("stationary_refresh_period",
                               stationary_refresh_period_, 0.5);
    private_node_handle_.param("stationary_refresh_max_count",
                               stationary_refresh_max_count_, 8);
    int maximum_voxels = 750000;
    int minimum_keyframe_observations = 2;
    private_node_handle_.param("maximum_voxels", maximum_voxels, 750000);
    private_node_handle_.param("bootstrap_keyframes", bootstrap_keyframes_, 2);
    private_node_handle_.param("minimum_keyframe_observations",
                               minimum_keyframe_observations, 2);
    if (maximum_voxels < 1) {
      ROS_WARN("maximum_voxels 必须大于 0，改用 1。");
      maximum_voxels = 1;
    }
    if (minimum_keyframe_observations < 1) {
      ROS_WARN("minimum_keyframe_observations 必须大于 0，改用 1。");
      minimum_keyframe_observations = 1;
    }
    if (publish_period_ <= 0.0) {
      ROS_WARN("publish_period 必须大于 0，改用 1.0 秒仿真时间。");
      publish_period_ = 1.0;
    }
    if (scan_duration_ <= 0.0) {
      ROS_WARN("scan_duration 必须大于 0，改用 0.2 秒仿真时间。");
      scan_duration_ = 0.2;
    }
    if (stationary_refresh_period_ <= 0.0) {
      ROS_WARN("stationary_refresh_period 必须大于 0，改用 0.5 秒仿真时间。");
      stationary_refresh_period_ = 0.5;
    }
    if (stationary_refresh_max_count_ < 0) {
      ROS_WARN("stationary_refresh_max_count 不能小于 0，改用 0（禁用静止补帧）。");
      stationary_refresh_max_count_ = 0;
    }
    try {
      accumulator_.reset(new VoxelMapAccumulator(
          voxel_size_, static_cast<std::size_t>(maximum_voxels),
          static_cast<std::uint32_t>(minimum_keyframe_observations)));
      keyframe_selector_.reset(new MappingKeyframeSelector(
          bootstrap_keyframes_, minimum_keyframe_translation_,
          minimum_keyframe_yaw_degrees_ * 3.14159265358979323846 / 180.0,
          maximum_angular_speed_rms_));
      imu_window_.reset(new ImuAngularSpeedWindow(2.0, 0.05));
    } catch (const std::invalid_argument& exception) {
      ROS_FATAL("累计地图参数无效: %s", exception.what());
      throw;
    }

    publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
        output_topic_, 1, true);
    cloud_subscriber_ = node_handle_.subscribe(
        input_topic_, 2, &VoxelMapAccumulatorNode::cloudCallback, this);
    imu_subscriber_ = node_handle_.subscribe(
        imu_topic_, 50, &VoxelMapAccumulatorNode::imuCallback, this);
    leveling_subscriber_ = node_handle_.subscribe(
        leveling_ready_topic_, 1,
        &VoxelMapAccumulatorNode::levelingCallback, this);
  }

 private:
  void clearMap(const char* reason) {
    accumulator_->clear();
    keyframe_selector_->clear();
    imu_window_->clear();
    publisher_.publish(
        accumulator_->buildCloud(last_input_stamp_, output_frame_));
    last_input_stamp_ = ros::Time();
    last_publish_stamp_ = ros::Time();
    last_stationary_refresh_stamp_ = ros::Time();
    stationary_refresh_count_ = 0;
    published_nonempty_map_ = false;
    ROS_WARN("%s，已清空累计三维地图。", reason);
  }

  void imuCallback(const sensor_msgs::Imu::ConstPtr& message) {
    const ImuSampleResult result = imu_window_->addSample(
        message->header.stamp, message->angular_velocity);
    if (result == ImuSampleResult::kTimeRollback) {
      leveling_ready_ = false;
      clearMap("IMU 检测到仿真时间回退，等待重新对齐");
    } else if (result == ImuSampleResult::kInvalid) {
      ROS_WARN_THROTTLE(2.0, "雷达 IMU 时间戳或角速度无效，已忽略该样本。");
    }
  }

  void levelingCallback(const std_msgs::Bool::ConstPtr& message) {
    if (!message->data) {
      if (leveling_ready_ || accumulator_->voxelCount() > 0) {
        clearMap("Fast-LIO 对齐状态失效");
      } else {
        keyframe_selector_->clear();
        imu_window_->clear();
        last_input_stamp_ = ros::Time();
        last_publish_stamp_ = ros::Time();
        published_nonempty_map_ = false;
      }
      leveling_ready_ = false;
      return;
    }
    leveling_ready_ = true;
  }

  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud) {
    if (!leveling_ready_ || cloud->header.stamp.isZero() ||
        cloud->header.frame_id.empty()) {
      return;
    }
    if (!last_input_stamp_.isZero() &&
        cloud->header.stamp < last_input_stamp_) {
      leveling_ready_ = false;
      clearMap("检测到仿真时间回退，等待重新对齐");
      return;
    }
    last_input_stamp_ = cloud->header.stamp;

    double angular_speed_rms = 0.0;
    if (!imu_window_->calculateRms(cloud->header.stamp, scan_duration_,
                                   &angular_speed_rms)) {
      ROS_WARN_THROTTLE(
          2.0, "点云时间 %.3f 缺少匹配的雷达 IMU 仿真时间窗，暂不写入地图。",
          cloud->header.stamp.toSec());
      return;
    }

    geometry_msgs::Transform output_from_cloud;
    if (cloud->header.frame_id == output_frame_) {
      output_from_cloud.rotation.w = 1.0;
    } else {
      try {
        output_from_cloud = transform_buffer_
                                .lookupTransform(output_frame_,
                                                 cloud->header.frame_id,
                                                 cloud->header.stamp,
                                                 ros::Duration(0.05))
                                .transform;
      } catch (const tf2::TransformException& exception) {
        ROS_WARN_THROTTLE(
            2.0, "无法把注册点云从 %s 变换到 %s，暂不累计: %s",
            cloud->header.frame_id.c_str(), output_frame_.c_str(),
            exception.what());
        return;
      }
    }

    geometry_msgs::TransformStamped output_from_base;
    try {
      output_from_base = transform_buffer_.lookupTransform(
          output_frame_, base_frame_, cloud->header.stamp,
          ros::Duration(0.05));
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(
          2.0, "无法查询点云时刻的 %s <- %s 基座位姿，暂不累计: %s",
          output_frame_.c_str(), base_frame_.c_str(), exception.what());
      return;
    }

    geometry_msgs::Pose base_pose;
    base_pose.position.x = output_from_base.transform.translation.x;
    base_pose.position.y = output_from_base.transform.translation.y;
    base_pose.position.z = output_from_base.transform.translation.z;
    base_pose.orientation = output_from_base.transform.rotation;
    const bool motion_candidate =
        keyframe_selector_->isCandidate(base_pose, angular_speed_rms);
    bool stationary_refresh = false;
    if (!motion_candidate && stationary_refresh_enabled_ &&
        stationary_refresh_count_ < stationary_refresh_max_count_ &&
        keyframe_selector_->isStationaryRefreshCandidate(
            base_pose, angular_speed_rms) &&
        (last_stationary_refresh_stamp_.isZero() ||
         (cloud->header.stamp - last_stationary_refresh_stamp_).toSec() >=
             stationary_refresh_period_)) {
      stationary_refresh = true;
    }
    if (!motion_candidate && !stationary_refresh) {
      if (angular_speed_rms > maximum_angular_speed_rms_) {
        ROS_WARN_THROTTLE(
            2.0,
            "扫描窗口角速度 RMS %.3f rad/s 超过 %.3f，跳过该地图帧。",
            angular_speed_rms, maximum_angular_speed_rms_);
      }
      return;
    }

    if (!accumulator_->addCloud(*cloud, output_from_cloud)) {
      ROS_ERROR_THROTTLE(2.0,
                         "注册点云字段或坐标变换无效，暂不累计该帧。");
      return;
    }
    if (motion_candidate) {
      if (!keyframe_selector_->commitAccepted(base_pose)) {
        ROS_ERROR_THROTTLE(2.0,
                           "关键帧位姿提交失败，已忽略该地图帧。");
        return;
      }
      // 机器人重新运动后，下一次停稳允许重新进行有限次数补帧。
      stationary_refresh_count_ = 0;
      last_stationary_refresh_stamp_ = ros::Time();
    } else {
      ++stationary_refresh_count_;
      last_stationary_refresh_stamp_ = cloud->header.stamp;
    }

    const std::size_t confirmed_voxels =
        accumulator_->confirmedVoxelCount();
    const bool first_confirmed_map =
        !published_nonempty_map_ && confirmed_voxels > 0;
    if (first_confirmed_map || last_publish_stamp_.isZero() ||
        (cloud->header.stamp - last_publish_stamp_).toSec() >=
            publish_period_) {
      publisher_.publish(
          accumulator_->buildCloud(cloud->header.stamp, output_frame_));
      last_publish_stamp_ = cloud->header.stamp;
      published_nonempty_map_ = published_nonempty_map_ ||
                                confirmed_voxels > 0;
      ROS_INFO("已接收第 %d 个%s帧（RMS %.3f rad/s）；地图包含 "
               "%zu 个确认体素、%zu 个候选体素。",
               keyframe_selector_->acceptedKeyframeCount(),
               stationary_refresh ? "静止补" : "运动关键",
               angular_speed_rms, confirmed_voxels,
               accumulator_->voxelCount());
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Publisher publisher_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber imu_subscriber_;
  ros::Subscriber leveling_subscriber_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  std::unique_ptr<VoxelMapAccumulator> accumulator_;
  std::unique_ptr<MappingKeyframeSelector> keyframe_selector_;
  std::unique_ptr<ImuAngularSpeedWindow> imu_window_;
  ros::Time last_input_stamp_;
  ros::Time last_publish_stamp_;
  ros::Time last_stationary_refresh_stamp_;
  bool leveling_ready_ = false;
  bool published_nonempty_map_ = false;
  bool stationary_refresh_enabled_ = true;
  int bootstrap_keyframes_ = 2;
  int stationary_refresh_max_count_ = 8;
  int stationary_refresh_count_ = 0;
  double voxel_size_ = 0.05;
  double publish_period_ = 1.0;
  double scan_duration_ = 0.2;
  double minimum_keyframe_translation_ = 0.15;
  double minimum_keyframe_yaw_degrees_ = 3.0;
  double maximum_angular_speed_rms_ = 0.5;
  double stationary_refresh_period_ = 0.5;
  std::string input_topic_;
  std::string output_topic_;
  std::string leveling_ready_topic_;
  std::string output_frame_;
  std::string base_frame_;
  std::string imu_topic_;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "voxel_map_accumulator");
  competition_slam::VoxelMapAccumulatorNode node;
  ros::spin();
  return 0;
}
