#include <competition_slam/gazebo_truth_pose_mapping.h>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

namespace competition_slam {
namespace {

bool messagePoseToEigen(const geometry_msgs::Pose& message,
                        Eigen::Isometry3d* const result) {
  if (result == nullptr) return false;
  const Eigen::Quaterniond quaternion(
      message.orientation.w, message.orientation.x, message.orientation.y,
      message.orientation.z);
  if (!quaternion.coeffs().array().isFinite().all() ||
      quaternion.squaredNorm() < 1e-12 ||
      !std::isfinite(message.position.x) || !std::isfinite(message.position.y) ||
      !std::isfinite(message.position.z)) {
    return false;
  }
  *result = Eigen::Isometry3d::Identity();
  result->linear() = quaternion.normalized().toRotationMatrix();
  result->translation() = Eigen::Vector3d(
      message.position.x, message.position.y, message.position.z);
  return result->matrix().array().isFinite().all();
}

void eigenPoseToMessage(const Eigen::Isometry3d& pose,
                        geometry_msgs::Pose* const message) {
  if (message == nullptr) return;
  const Eigen::Quaterniond quaternion(pose.linear());
  message->position.x = pose.translation().x();
  message->position.y = pose.translation().y();
  message->position.z = pose.translation().z();
  message->orientation.x = quaternion.x();
  message->orientation.y = quaternion.y();
  message->orientation.z = quaternion.z();
  message->orientation.w = quaternion.w();
}

Eigen::Isometry3d transformMessageToEigen(
    const geometry_msgs::Transform& message) {
  const Eigen::Quaterniond quaternion(
      message.rotation.w, message.rotation.x, message.rotation.y,
      message.rotation.z);
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  if (quaternion.squaredNorm() < 1e-12 ||
      !quaternion.coeffs().array().isFinite().all()) {
    return Eigen::Isometry3d::Identity();
  }
  result.linear() = quaternion.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(
      message.translation.x, message.translation.y, message.translation.z);
  return result;
}

bool hasFloatField(const sensor_msgs::PointCloud2& cloud,
                  const std::string& name) {
  return std::any_of(cloud.fields.begin(), cloud.fields.end(),
                     [&name](const sensor_msgs::PointField& field) {
                       // PointCloud2ConstIterator<float> 只接受 FLOAT32。
                       // 某些 Fast-LIO/PCL 版本会省略 intensity，或以其它
                       // 类型发布该字段；仅检查字段名仍会在迭代器构造时抛异常。
                       return field.name == name &&
                              field.datatype == sensor_msgs::PointField::FLOAT32 &&
                              field.count >= 1;
                     });
}

}  // namespace

class GazeboTruthPoseMappingNode {
 public:
  GazeboTruthPoseMappingNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>(
        "truth_odom_topic", truth_odom_topic_, "/Odometry_gazebo");
    private_node_handle_.param<std::string>(
        "fastlio_odometry_topic", fastlio_odometry_topic_,
        "/competition_slam/fastlio/raw_odometry");
    private_node_handle_.param<std::string>(
        "cloud_topic", cloud_topic_,
        "/competition_slam/fastlio/cloud_registered");
    private_node_handle_.param<std::string>(
        "corrected_cloud_topic", corrected_cloud_topic_,
        "/competition_slam/fastlio/filtered_cloud");
    private_node_handle_.param<std::string>(
        "output_odometry_topic", output_odometry_topic_,
        "/competition_slam/truth/odometry");
    private_node_handle_.param<std::string>(
        "output_map_topic", output_map_topic_,
        "/competition_slam/truth/map");
    private_node_handle_.param<std::string>(
        "override_odometry_topic", override_odometry_topic_, "");
    private_node_handle_.param<std::string>("override_map_topic",
                                            override_map_topic_, "");
    private_node_handle_.param<std::string>("truth_frame", truth_frame_, "odom");
    private_node_handle_.param<std::string>("base_frame", base_frame_, "base");
    private_node_handle_.param<std::string>("imu_frame", imu_frame_,
                                            "livox_imu_link");
    private_node_handle_.param<std::string>(
        "leveling_ready_topic", leveling_ready_topic_,
        "/competition_slam/fastlio/leveling_ready");
    private_node_handle_.param("maximum_message_age", maximum_message_age_,
                               0.05);
    private_node_handle_.param("minimum_range", minimum_range_, 0.1);
    private_node_handle_.param("voxel_size", voxel_size_, 0.05);
    private_node_handle_.param("maximum_voxels", maximum_voxels_, 750000);
    private_node_handle_.param("publish_period", publish_period_, 1.0);
    private_node_handle_.param("publish_map", publish_map_, false);
    private_node_handle_.param("publish_alignment_tf", publish_alignment_tf_,
                               true);
    private_node_handle_.param("rebase_truth_to_initial_base",
                               rebase_truth_to_initial_base_, true);
    private_node_handle_.param("initial_base_x", initial_base_x_, 0.0);
    private_node_handle_.param("initial_base_y", initial_base_y_, -3.2);
    private_node_handle_.param("initial_base_z", initial_base_z_, 0.6);
    private_node_handle_.param("initial_base_roll", initial_base_roll_, 0.0);
    private_node_handle_.param("initial_base_pitch", initial_base_pitch_, 0.0);
    private_node_handle_.param("initial_base_yaw", initial_base_yaw_, 1.5708);
    private_node_handle_.param("cache_size", cache_size_, 100);
    private_node_handle_.param("pending_cloud_limit", pending_cloud_limit_,
                               20);
    private_node_handle_.param("self_filter_enabled", self_filter_enabled_,
                               true);
    private_node_handle_.param("self_filter_minimum_x",
                               self_filter_box_.minimum_x, -0.60);
    private_node_handle_.param("self_filter_maximum_x",
                               self_filter_box_.maximum_x, 1.00);
    private_node_handle_.param("self_filter_minimum_y",
                               self_filter_box_.minimum_y, -0.80);
    private_node_handle_.param("self_filter_maximum_y",
                               self_filter_box_.maximum_y, 0.80);
    private_node_handle_.param("self_filter_minimum_z",
                               self_filter_box_.minimum_z, -0.65);
    private_node_handle_.param("self_filter_maximum_z",
                               self_filter_box_.maximum_z, 0.20);
    if (!std::isfinite(maximum_message_age_) || maximum_message_age_ < 0.0) {
      maximum_message_age_ = 0.05;
    }
    if (!std::isfinite(minimum_range_) || minimum_range_ < 0.0) {
      minimum_range_ = 0.1;
    }
    if (cache_size_ < 2) cache_size_ = 2;
    if (pending_cloud_limit_ < 2) pending_cloud_limit_ = 2;
    if (!validAxisAlignedBox(self_filter_box_)) {
      ROS_WARN("自体点云过滤范围无效，改用 A1 默认包围盒。");
      self_filter_box_ = AxisAlignedBox{};
    }
    const bool valid_initial_pose =
        std::isfinite(initial_base_x_) && std::isfinite(initial_base_y_) &&
        std::isfinite(initial_base_z_) && std::isfinite(initial_base_roll_) &&
        std::isfinite(initial_base_pitch_) && std::isfinite(initial_base_yaw_);
    if (!valid_initial_pose) {
      throw std::invalid_argument("出生 base 位姿参数无效");
    }
    const Eigen::Quaterniond map_from_odom_rotation =
        Eigen::AngleAxisd(initial_base_yaw_, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(initial_base_pitch_, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(initial_base_roll_, Eigen::Vector3d::UnitX());
    map_from_odom_ = Eigen::Isometry3d::Identity();
    map_from_odom_.linear() =
        map_from_odom_rotation.normalized().toRotationMatrix();
    map_from_odom_.translation() =
        Eigen::Vector3d(initial_base_x_, initial_base_y_, initial_base_z_);

    truth_odometry_publisher_ = node_handle_.advertise<nav_msgs::Odometry>(
        output_odometry_topic_, 10, true);
    if (publish_map_ && !output_map_topic_.empty()) {
      map_publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
          output_map_topic_, 1, true);
    }
    leveling_ready_publisher_ = node_handle_.advertise<std_msgs::Bool>(
        leveling_ready_topic_, 1, true);
    if (!override_odometry_topic_.empty() &&
        override_odometry_topic_ != output_odometry_topic_) {
      override_odometry_publisher_ = node_handle_.advertise<nav_msgs::Odometry>(
          override_odometry_topic_, 10, true);
    }
    if (publish_map_ && !override_map_topic_.empty() &&
        override_map_topic_ != output_map_topic_) {
      override_map_publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
          override_map_topic_, 1, true);
    }
    if (!corrected_cloud_topic_.empty()) {
      corrected_cloud_publisher_ =
          node_handle_.advertise<sensor_msgs::PointCloud2>(
              corrected_cloud_topic_, 2, false);
    }
    truth_subscriber_ = node_handle_.subscribe(
        truth_odom_topic_, 20, &GazeboTruthPoseMappingNode::truthCallback,
        this);
    fastlio_subscriber_ = node_handle_.subscribe(
        fastlio_odometry_topic_, 20,
        &GazeboTruthPoseMappingNode::fastLioCallback, this);
    if ((publish_map_ || publish_alignment_tf_ ||
         corrected_cloud_publisher_) &&
        !cloud_topic_.empty()) {
      cloud_subscriber_ = node_handle_.subscribe(
          cloud_topic_, 20, &GazeboTruthPoseMappingNode::cloudCallback, this);
    }
    publishLevelingReady(false);
    timer_ = node_handle_.createTimer(
        ros::Duration(std::max(0.05, publish_period_)),
        &GazeboTruthPoseMappingNode::publishTimerCallback, this);
    ROS_INFO(
        "Gazebo 真值位姿建图已启动：truth=%s fastlio=%s cloud=%s "
        "filtered=%s output=%s，odom 原点=%s。",
        truth_odom_topic_.c_str(), fastlio_odometry_topic_.c_str(),
        cloud_topic_.c_str(), corrected_cloud_topic_.c_str(),
        output_map_topic_.c_str(),
        rebase_truth_to_initial_base_ ? "出生 base" : "Gazebo world");
  }

 private:
  void resetOnTimeRollback(const ros::Time& stamp, ros::Time* last_stamp) {
    if (last_stamp != nullptr && !last_stamp->isZero() &&
        stamp + ros::Duration(0.5) < *last_stamp) {
      truth_samples_.clear();
      fastlio_samples_.clear();
      pending_clouds_.clear();
      truth_map_.clear();
      map_dirty_ = true;
      ROS_WARN("检测到仿真时间回退，已清空真值地图和位姿缓存。 ");
    }
    if (last_stamp != nullptr) *last_stamp = stamp;
  }

  void trimCache(std::deque<PoseSample>* const samples) {
    if (samples == nullptr) return;
    while (static_cast<int>(samples->size()) > cache_size_) samples->pop_front();
  }

  void truthCallback(const nav_msgs::Odometry::ConstPtr& message) {
    Eigen::Isometry3d map_from_base;
    if (message == nullptr || message->header.stamp.isZero() ||
        !messagePoseToEigen(message->pose.pose, &map_from_base)) {
      ROS_WARN_THROTTLE(5.0, "Gazebo 真值位姿无效，跳过当前消息。 ");
      return;
    }
    Eigen::Isometry3d truth_from_base = map_from_base;
    if (rebase_truth_to_initial_base_ &&
        !rebasePoseToInitialBase(map_from_odom_, map_from_base,
                                 &truth_from_base)) {
      ROS_WARN_THROTTLE(5.0, "Gazebo 真值位姿无法转换到出生 odom。");
      return;
    }
    resetOnTimeRollback(message->header.stamp, &last_truth_stamp_);
    truth_samples_.push_back({message->header.stamp, truth_from_base});
    trimCache(&truth_samples_);

    nav_msgs::Odometry output = *message;
    output.header.frame_id = truth_frame_;
    output.child_frame_id = base_frame_;
    eigenPoseToMessage(truth_from_base, &output.pose.pose);
    if (rebase_truth_to_initial_base_) {
      const Eigen::Matrix3d odom_from_map = map_from_odom_.linear().transpose();
      const Eigen::Vector3d linear_map(
          message->twist.twist.linear.x, message->twist.twist.linear.y,
          message->twist.twist.linear.z);
      const Eigen::Vector3d angular_map(
          message->twist.twist.angular.x, message->twist.twist.angular.y,
          message->twist.twist.angular.z);
      const Eigen::Vector3d linear_odom = odom_from_map * linear_map;
      const Eigen::Vector3d angular_odom = odom_from_map * angular_map;
      output.twist.twist.linear.x = linear_odom.x();
      output.twist.twist.linear.y = linear_odom.y();
      output.twist.twist.linear.z = linear_odom.z();
      output.twist.twist.angular.x = angular_odom.x();
      output.twist.twist.angular.y = angular_odom.y();
      output.twist.twist.angular.z = angular_odom.z();
    }
    truth_odometry_publisher_.publish(output);
    if (override_odometry_publisher_) {
      override_odometry_publisher_.publish(output);
    }
    processPendingClouds();
  }

  void publishLevelingReady(const bool ready) {
    std_msgs::Bool message;
    message.data = ready;
    leveling_ready_publisher_.publish(message);
  }

  void fastLioCallback(const nav_msgs::Odometry::ConstPtr& message) {
    Eigen::Isometry3d pose;
    if (message == nullptr || message->header.stamp.isZero() ||
        !messagePoseToEigen(message->pose.pose, &pose)) {
      ROS_WARN_THROTTLE(5.0, "Fast-LIO 原始位姿无效，跳过当前消息。 ");
      return;
    }
    resetOnTimeRollback(message->header.stamp, &last_fastlio_stamp_);
    if (message->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(5.0,
                        "Fast-LIO 原始位姿缺少世界坐标系，跳过当前消息。 ");
      return;
    }
    if (fast_world_frame_.empty()) {
      fast_world_frame_ = message->header.frame_id;
    } else if (message->header.frame_id != fast_world_frame_) {
      ROS_ERROR_THROTTLE(
          5.0, "Fast-LIO 世界坐标系从 %s 变为 %s，拒绝发布跳变的真值对齐。",
          fast_world_frame_.c_str(), message->header.frame_id.c_str());
      return;
    }
    fastlio_samples_.push_back({message->header.stamp, pose});
    trimCache(&fastlio_samples_);
    if (!leveling_ready_) {
      PoseSample truth_sample;
      if (chooseNearestPose(truth_samples_, message->header.stamp,
                            maximum_message_age_, &truth_sample)) {
        leveling_ready_ = true;
        publishLevelingReady(true);
        ROS_INFO("Gazebo 真值位姿与 Fast-LIO 时间对齐，局部高程图位姿链路就绪。 ");
      }
    }
    processPendingClouds();
  }

  bool lookupImuFromBase(const ros::Time& stamp,
                         Eigen::Isometry3d* const result) {
    if (result == nullptr) return false;
    try {
      const geometry_msgs::TransformStamped transform =
          transform_buffer_.lookupTransform(imu_frame_, base_frame_, stamp,
                                            ros::Duration(0.03));
      *result = transformMessageToEigen(transform.transform);
      return result->matrix().array().isFinite().all();
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(5.0, "等待 %s <- %s 外参失败：%s", imu_frame_.c_str(),
                        base_frame_.c_str(), exception.what());
      return false;
    }
  }

  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (message == nullptr || message->header.stamp.isZero()) return;
    if (message->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(5.0,
                        "Fast-LIO 注册点云缺少坐标系，跳过当前帧。");
      return;
    }
    if (!last_input_cloud_stamp_.isZero() &&
        message->header.stamp + ros::Duration(0.5) <
            last_input_cloud_stamp_) {
      pending_clouds_.clear();
      ROS_WARN("检测到点云仿真时间回退，已清空待同步点云。");
    }
    last_input_cloud_stamp_ = message->header.stamp;
    pending_clouds_.push_back(message);
    while (static_cast<int>(pending_clouds_.size()) > pending_cloud_limit_) {
      pending_clouds_.pop_front();
      ROS_WARN_THROTTLE(2.0,
                        "待同步点云队列已满，丢弃最旧点云。");
    }
    processPendingClouds();
  }

  void processPendingClouds() {
    while (!pending_clouds_.empty()) {
      const sensor_msgs::PointCloud2::ConstPtr message =
          pending_clouds_.front();
      if (fast_world_frame_.empty()) return;
      if (message->header.frame_id != fast_world_frame_) {
        ROS_WARN_THROTTLE(
            5.0,
            "Fast-LIO 注册点云坐标系与原始里程计不一致，丢弃当前帧。");
        pending_clouds_.pop_front();
        continue;
      }

      PoseSample truth_sample;
      PoseSample fast_sample;
      const bool truth_ready = chooseNearestPose(
          truth_samples_, message->header.stamp, maximum_message_age_,
          &truth_sample);
      const bool fast_ready = chooseNearestPose(
          fastlio_samples_, message->header.stamp, maximum_message_age_,
          &fast_sample);
      if (truth_ready && fast_ready) {
        pending_clouds_.pop_front();
        processSynchronizedCloud(message, truth_sample, fast_sample);
        continue;
      }

      // Fast-LIO 虽然先 publish 里程计再 publish 点云，但两个 TCPROS
      // 连接的回调顺序没有保证。点云先到时必须等待同时间戳里程计。
      const ros::Time expiry =
          message->header.stamp + ros::Duration(maximum_message_age_);
      const bool truth_expired =
          !truth_ready && !last_truth_stamp_.isZero() &&
          last_truth_stamp_ > expiry;
      const bool fast_expired =
          !fast_ready && !last_fastlio_stamp_.isZero() &&
          last_fastlio_stamp_ > expiry;
      if (!truth_expired && !fast_expired) return;

      ROS_WARN_THROTTLE(
          2.0,
          "真值/Fast-LIO 位姿已越过点云时间窗，丢弃该待同步帧。");
      pending_clouds_.pop_front();
    }
  }

  void processSynchronizedCloud(
      const sensor_msgs::PointCloud2::ConstPtr& message,
      const PoseSample& truth_sample, const PoseSample& fast_sample) {
    if (message == nullptr) return;

    Eigen::Isometry3d imu_from_base;
    if (!lookupImuFromBase(fast_sample.stamp, &imu_from_base)) return;
    Eigen::Isometry3d truth_from_fast_world;
    if (!composeTruthFromFastLio(truth_sample.pose, fast_sample.pose,
                                 imu_from_base, &truth_from_fast_world)) {
      ROS_WARN_THROTTLE(5.0, "真值与 Fast-LIO 位姿组合失败，跳过当前帧。 ");
      return;
    }
    if (publish_alignment_tf_) {
      Eigen::Quaterniond rotation(truth_from_fast_world.linear());
      rotation.normalize();
      geometry_msgs::TransformStamped alignment;
      alignment.header.stamp = message->header.stamp;
      alignment.header.frame_id = truth_frame_;
      alignment.child_frame_id = fast_world_frame_;
      alignment.transform.translation.x = truth_from_fast_world.translation().x();
      alignment.transform.translation.y = truth_from_fast_world.translation().y();
      alignment.transform.translation.z = truth_from_fast_world.translation().z();
      alignment.transform.rotation.x = rotation.x();
      alignment.transform.rotation.y = rotation.y();
      alignment.transform.rotation.z = rotation.z();
      alignment.transform.rotation.w = rotation.w();
      transform_broadcaster_.sendTransform(alignment);
    }
    if (!leveling_ready_) {
      leveling_ready_ = true;
      publishLevelingReady(true);
      ROS_INFO("Gazebo 真值位姿和 Fast-LIO 点云已完成对齐，真值建图就绪。 ");
    }

    // 高度滤波改用直接校正到 odom 的点云，不再依赖跳变的
    // odom -> fastlio_odom 在缺帧时进行 TF 插值。
    if (!corrected_cloud_publisher_ && !publish_map_) return;

    if (!hasFloatField(*message, "x") || !hasFloatField(*message, "y") ||
        !hasFloatField(*message, "z")) {
      ROS_WARN_THROTTLE(
          5.0,
          "Fast-LIO 点云缺少 FLOAT32 x/y/z 字段，跳过当前帧（不会终止建图节点）。");
      return;
    }

    std::vector<Eigen::Vector4f> transformed_points;
    transformed_points.reserve(message->width * message->height);
    const Eigen::Isometry3d fast_world_from_base =
        fast_sample.pose * imu_from_base;
    const Eigen::Isometry3d base_from_fast_world =
        fast_world_from_base.inverse();
    const bool intensity_available = hasFloatField(*message, "intensity");
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      if (intensity_available) {
        sensor_msgs::PointCloud2ConstIterator<float> intensity(*message,
                                                                "intensity");
        for (; x != x.end(); ++x, ++y, ++z, ++intensity) {
          appendTransformedPoint(
              *x, *y, *z, *intensity, message->header.frame_id,
              truth_from_fast_world, base_from_fast_world,
              &transformed_points);
        }
      } else {
        for (; x != x.end(); ++x, ++y, ++z) {
          appendTransformedPoint(*x, *y, *z, 0.0F, message->header.frame_id,
                                 truth_from_fast_world,
                                 base_from_fast_world, &transformed_points);
        }
      }
    } catch (const std::runtime_error& error) {
      ROS_WARN_THROTTLE(5.0,
                        "Fast-LIO 点云字段格式不兼容，跳过当前帧：%s",
                        error.what());
      return;
    }
    last_cloud_stamp_ = message->header.stamp;
    if (corrected_cloud_publisher_) {
      corrected_cloud_publisher_.publish(buildPointCloud(
          transformed_points, message->header.stamp, truth_frame_));
    }
    if (publish_map_) {
      truth_map_.insert(transformed_points, voxel_size_, maximum_voxels_);
      map_dirty_ = true;
    }
  }

  void appendTransformedPoint(
      const float x, const float y, const float z, const float intensity,
      const std::string& cloud_frame,
      const Eigen::Isometry3d& truth_from_fast_world,
      const Eigen::Isometry3d& base_from_fast_world,
      std::vector<Eigen::Vector4f>* const output) const {
    if (output == nullptr || !std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(z) || !std::isfinite(intensity)) {
      return;
    }
    // cloud_registered 已经由 Livox 桥接器按 0.1 m 盲区过滤；只有当输入
    // 明确仍在传感器/机体坐标系时，才再次按传感器距离过滤，避免把世界原点
    // 附近的合法地图点误删。
    if ((cloud_frame.find("imu") != std::string::npos ||
         cloud_frame.find("base") != std::string::npos) &&
        std::sqrt(x * x + y * y + z * z) < minimum_range_) {
      return;
    }
    const Eigen::Vector3d point_in_fast_world(x, y, z);
    const Eigen::Vector3d point_in_base =
        base_from_fast_world * point_in_fast_world;
    if (self_filter_enabled_ &&
        pointInsideAxisAlignedBox(point_in_base, self_filter_box_)) {
      return;
    }
    const Eigen::Vector3d transformed =
        truth_from_fast_world * point_in_fast_world;
    if (!transformed.array().isFinite().all()) return;
    output->emplace_back(static_cast<float>(transformed.x()),
                         static_cast<float>(transformed.y()),
                         static_cast<float>(transformed.z()), intensity);
  }

  sensor_msgs::PointCloud2 buildPointCloud(
      const std::vector<Eigen::Vector4f>& points, const ros::Time& stamp,
      const std::string& frame_id) const {
    sensor_msgs::PointCloud2 output;
    output.header.stamp = stamp;
    output.header.frame_id = frame_id;
    output.height = 1;
    output.width = points.size();
    sensor_msgs::PointCloud2Modifier modifier(output);
    // setPointCloud2FieldsByString 只支持 xyz/rgb/rgba，不支持 intensity。
    modifier.setPointCloud2Fields(
        4, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
        sensor_msgs::PointField::FLOAT32, "z", 1,
        sensor_msgs::PointField::FLOAT32, "intensity", 1,
        sensor_msgs::PointField::FLOAT32);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> z(output, "z");
    sensor_msgs::PointCloud2Iterator<float> intensity(output, "intensity");
    for (const auto& point : points) {
      *x = point.x();
      *y = point.y();
      *z = point.z();
      *intensity = point.w();
      ++x;
      ++y;
      ++z;
      ++intensity;
    }
    return output;
  }

  void publishTimerCallback(const ros::TimerEvent&) {
    if (!publish_map_) return;
    const ros::Time stamp = ros::Time::now();
    if (stamp.isZero() || !map_dirty_) return;
    const std::vector<Eigen::Vector4f> points = truth_map_.snapshot();
    sensor_msgs::PointCloud2 output = buildPointCloud(
        points, last_cloud_stamp_.isZero() ? stamp : last_cloud_stamp_,
        truth_frame_);
    map_publisher_.publish(output);
    if (override_map_publisher_) override_map_publisher_.publish(output);
    map_dirty_ = false;
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber truth_subscriber_;
  ros::Subscriber fastlio_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Publisher truth_odometry_publisher_;
  ros::Publisher map_publisher_;
  ros::Publisher leveling_ready_publisher_;
  ros::Publisher override_odometry_publisher_;
  ros::Publisher override_map_publisher_;
  ros::Publisher corrected_cloud_publisher_;
  ros::Timer timer_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  tf2_ros::TransformBroadcaster transform_broadcaster_;

  std::string truth_odom_topic_;
  std::string fastlio_odometry_topic_;
  std::string cloud_topic_;
  std::string corrected_cloud_topic_;
  std::string output_odometry_topic_;
  std::string output_map_topic_;
  std::string override_odometry_topic_;
  std::string override_map_topic_;
  std::string truth_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  std::string leveling_ready_topic_;
  std::string fast_world_frame_;
  double maximum_message_age_ = 0.05;
  double minimum_range_ = 0.1;
  double voxel_size_ = 0.05;
  int maximum_voxels_ = 750000;
  double publish_period_ = 1.0;
  bool publish_map_ = false;
  bool publish_alignment_tf_ = true;
  bool rebase_truth_to_initial_base_ = true;
  double initial_base_x_ = 0.0;
  double initial_base_y_ = -3.2;
  double initial_base_z_ = 0.6;
  double initial_base_roll_ = 0.0;
  double initial_base_pitch_ = 0.0;
  double initial_base_yaw_ = 1.5708;
  Eigen::Isometry3d map_from_odom_ = Eigen::Isometry3d::Identity();
  int cache_size_ = 100;
  int pending_cloud_limit_ = 20;
  bool self_filter_enabled_ = true;
  AxisAlignedBox self_filter_box_;
  std::deque<PoseSample> truth_samples_;
  std::deque<PoseSample> fastlio_samples_;
  std::deque<sensor_msgs::PointCloud2::ConstPtr> pending_clouds_;
  ros::Time last_truth_stamp_;
  ros::Time last_fastlio_stamp_;
  ros::Time last_cloud_stamp_;
  ros::Time last_input_cloud_stamp_;
  TruthVoxelMap truth_map_;
  bool map_dirty_ = false;
  bool leveling_ready_ = false;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "gazebo_truth_pose_mapping");
  competition_slam::GazeboTruthPoseMappingNode node;
  ros::spin();
  return 0;
}
