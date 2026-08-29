#include <competition_slam/local_elevation_grid.h>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace competition_slam {
namespace {

tf2::Transform poseToTransform(const geometry_msgs::Pose& pose) {
  tf2::Transform transform;
  tf2::fromMsg(pose, transform);
  return transform;
}

}  // namespace

class LocalElevationMapNode {
 public:
  LocalElevationMapNode()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_),
        grid_config_(loadGridConfig()) {
    private_node_handle_.param<std::string>(
        "lidar_topic", lidar_topic_, "/competition_slam/livox_points");
    private_node_handle_.param<std::string>("map_topic", map_topic_, "");
    private_node_handle_.param<std::string>(
        "odometry_topic", odometry_topic_,
        "/competition_slam/fastlio/odometry");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_,
        "/competition_slam/local_elevation/map");
    private_node_handle_.param<std::string>("odom_frame", odom_frame_,
                                            "odom");
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param("minimum_sensor_range", minimum_sensor_range_,
                               0.1);
    private_node_handle_.param("maximum_sensor_range", maximum_sensor_range_,
                               5.0);
    private_node_handle_.param("maximum_odometry_age", maximum_odometry_age_,
                               0.25);
    private_node_handle_.param("accumulation_voxel_size",
                               accumulation_voxel_size_, 0.05);
    private_node_handle_.param("maximum_accumulated_voxels",
                               maximum_accumulated_voxels_, 250000);
    private_node_handle_.param("ray_clear_confirm_frames",
                               ray_clear_confirm_frames_, 3);
    private_node_handle_.param("ray_clear_enabled", ray_clear_enabled_, true);
    private_node_handle_.param("ray_clear_window_frames",
                               ray_clear_window_frames_, 5);
    private_node_handle_.param("ray_clear_min_relative_height",
                               ray_clear_min_relative_height_, 0.08);
    private_node_handle_.param("ray_clear_max_relative_height",
                               ray_clear_max_relative_height_, 10.0);
    private_node_handle_.param("ray_clear_range_margin",
                               ray_clear_range_margin_, 0.10);
    private_node_handle_.param("ray_clear_angular_tolerance_degrees",
                               ray_clear_angular_tolerance_degrees_, 3.0);
    private_node_handle_.param("ray_clear_floor_band_height",
                               ray_clear_floor_band_height_, 0.30);
    private_node_handle_.param("ray_clear_floor_point_tolerance",
                               ray_clear_floor_point_tolerance_, 0.08);
    private_node_handle_.param("ray_clear_floor_assisted_min_height",
                               ray_clear_floor_assisted_min_height_, 0.08);
    private_node_handle_.param("ray_clear_z_margin", ray_clear_z_margin_,
                               0.05);
    private_node_handle_.param("ground_replace_confirm_frames",
                               ground_replace_confirm_frames_, 2);
    private_node_handle_.param<std::string>(
        "ray_clear_floor_frame", ray_clear_floor_frame_,
        "competition_floor_scan");
    private_node_handle_.param("publish_period", publish_period_, 0.08);

    maximum_accumulated_voxels_ =
        std::max(1, maximum_accumulated_voxels_);
    accumulator_.reset(new LocalElevationPointAccumulator(
        accumulation_voxel_size_,
        static_cast<std::size_t>(maximum_accumulated_voxels_),
        static_cast<std::size_t>(std::max(1, ray_clear_confirm_frames_)),
        static_cast<std::size_t>(std::max(1, ray_clear_window_frames_)),
        ray_clear_min_relative_height_, ray_clear_max_relative_height_,
        ray_clear_range_margin_,
        ray_clear_angular_tolerance_degrees_, ray_clear_floor_band_height_,
        ray_clear_floor_point_tolerance_, ray_clear_floor_assisted_min_height_,
        ray_clear_z_margin_,
        static_cast<std::size_t>(std::max(1, ground_replace_confirm_frames_))));

    publisher_ =
        node_handle_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1);
    odometry_subscriber_ = node_handle_.subscribe(
        odometry_topic_, 20, &LocalElevationMapNode::odometryCallback, this);
    // 局部点云严格只使用 Livox。即使误配置 map_topic，也不订阅全局
    // 三维地图或深度相机，避免不同来源的点重复累积。
    if (!map_topic_.empty()) {
      ROS_WARN("局部累计高程点云忽略 map_topic=%s，只使用 Livox。",
               map_topic_.c_str());
    }
    lidar_subscriber_ = node_handle_.subscribe(
        lidar_topic_, 1, &LocalElevationMapNode::lidarCallback, this);

    ROS_INFO(
        "局部累计高程点云已启动：范围 %.2f x %.2f m，三维体素 %.3f m，"
        "射线清除为最近 %d 帧中确认 %d 帧，输入=%s。",
        grid_config_.maximum_x - grid_config_.minimum_x,
        grid_config_.maximum_y - grid_config_.minimum_y,
        accumulation_voxel_size_, ray_clear_window_frames_,
        ray_clear_confirm_frames_, lidar_topic_.c_str());
  }

 private:
  LocalElevationGridConfig loadGridConfig() {
    LocalElevationGridConfig config;
    private_node_handle_.param("minimum_x", config.minimum_x, -1.5);
    private_node_handle_.param("maximum_x", config.maximum_x, 1.5);
    private_node_handle_.param("minimum_y", config.minimum_y, -1.5);
    private_node_handle_.param("maximum_y", config.maximum_y, 1.5);
    private_node_handle_.param("resolution", config.resolution, 0.03);
    private_node_handle_.param("minimum_relative_height",
                               config.minimum_relative_height, -0.7);
    private_node_handle_.param("maximum_relative_height",
                               config.maximum_relative_height, 0.55);
    private_node_handle_.param("height_bin_size", config.height_bin_size,
                               0.02);
    private_node_handle_.param(
        "maximum_map_neighbor_height_difference",
        config.maximum_map_neighbor_height_difference, 0.04);
    int minimum_live_points = 3;
    int minimum_history_points = 3;
    int minimum_map_points = 1;
    int minimum_map_neighbor_cells = 3;
    int map_neighbor_radius_cells = 2;
    private_node_handle_.param("minimum_live_points", minimum_live_points, 3);
    private_node_handle_.param("minimum_history_points",
                               minimum_history_points, 3);
    private_node_handle_.param("minimum_map_points", minimum_map_points, 1);
    private_node_handle_.param("minimum_map_neighbor_cells",
                               minimum_map_neighbor_cells, 3);
    private_node_handle_.param("map_neighbor_radius_cells",
                               map_neighbor_radius_cells, 2);
    config.minimum_live_points =
        static_cast<std::size_t>(std::max(1, minimum_live_points));
    config.minimum_history_points =
        static_cast<std::size_t>(std::max(1, minimum_history_points));
    config.minimum_map_points =
        static_cast<std::size_t>(std::max(1, minimum_map_points));
    config.minimum_map_neighbor_cells =
        static_cast<std::size_t>(std::max(1, minimum_map_neighbor_cells));
    config.map_neighbor_radius_cells =
        static_cast<std::size_t>(std::max(0, map_neighbor_radius_cells));
    return config;
  }

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (message->header.frame_id != odom_frame_) {
      ROS_WARN_THROTTLE(2.0, "局部高程图期望里程计坐标系 %s，但收到 %s。",
                        odom_frame_.c_str(),
                        message->header.frame_id.c_str());
      return;
    }
    odom_from_base_ = poseToTransform(message->pose.pose);
    odometry_stamp_ = message->header.stamp;
    has_odometry_ = true;
    if (!message->header.stamp.isZero()) {
      odometry_history_.emplace_back(message->header.stamp, odom_from_base_);
      while (odometry_history_.size() > 200U) {
        odometry_history_.pop_front();
      }
    }
  }

  bool currentRobotPose(const ros::Time& stamp, double* const x,
                        double* const y, double* const z,
                        double* const yaw) {
    if (!has_odometry_ || x == nullptr || y == nullptr || z == nullptr ||
        yaw == nullptr) {
      return false;
    }

    tf2::Transform pose = odom_from_base_;
    bool has_pose_at_stamp = stamp.isZero();
    if (!stamp.isZero()) {
      if (!odometry_history_.empty()) {
        const auto nearest = std::min_element(
            odometry_history_.begin(), odometry_history_.end(),
            [&stamp](const TimedPose& left, const TimedPose& right) {
              return std::abs((left.first - stamp).toSec()) <
                     std::abs((right.first - stamp).toSec());
            });
        const double age = std::abs((nearest->first - stamp).toSec());
        if (std::isfinite(age) && age <= maximum_odometry_age_) {
          pose = nearest->second;
          has_pose_at_stamp = true;
        }
      }
      // 已经有时间戳历史但没有匹配样本时，宁可跳过这一帧，也不使用
      // 可能滞后的动态 TF。
      if (!has_pose_at_stamp && !odometry_history_.empty()) {
        return false;
      }
      if (!has_pose_at_stamp) {
        try {
          geometry_msgs::TransformStamped message =
              transform_buffer_.lookupTransform(odom_frame_, base_frame_,
                                                stamp, ros::Duration(0.05));
          tf2::fromMsg(message.transform, pose);
          has_pose_at_stamp = true;
        } catch (const tf2::TransformException&) {
          has_pose_at_stamp = false;
        }
      }
    }
    if (!has_pose_at_stamp && !stamp.isZero() && !odometry_stamp_.isZero() &&
        std::abs((stamp - odometry_stamp_).toSec()) > maximum_odometry_age_) {
      ROS_WARN_THROTTLE(
          2.0, "激光雷达点云与机器人里程计时间未对齐，暂不更新高程图。");
      return false;
    }

    *x = pose.getOrigin().x();
    *y = pose.getOrigin().y();
    *z = pose.getOrigin().z();
    double roll = 0.0;
    double pitch = 0.0;
    tf2::Matrix3x3(pose.getRotation()).getRPY(roll, pitch, *yaw);
    return std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z) &&
           std::isfinite(*yaw);
  }

  bool transformToOdom(const std::string& source_frame,
                       const ros::Time& stamp,
                       tf2::Transform* const transform) {
    if (transform == nullptr) {
      return false;
    }
    if (source_frame == odom_frame_) {
      transform->setIdentity();
      return true;
    }
    // 优先使用与点云同一仿真时刻的 odometry，再叠加固定外参。
    // 这样不依赖 state_from_gazebo 回调时刻发布的动态 TF，转弯时
    // 不会把一帧点云投到上一周期的机身姿态。
    if (!stamp.isZero() && !odometry_history_.empty()) {
      const auto nearest = std::min_element(
          odometry_history_.begin(), odometry_history_.end(),
          [&stamp](const TimedPose& left, const TimedPose& right) {
            return std::abs((left.first - stamp).toSec()) <
                   std::abs((right.first - stamp).toSec());
          });
      const double age = std::abs((nearest->first - stamp).toSec());
      if (std::isfinite(age) && age <= maximum_odometry_age_) {
        try {
          geometry_msgs::TransformStamped base_from_source_message =
              transform_buffer_.lookupTransform(
                  base_frame_, source_frame, ros::Time(0),
                  ros::Duration(0.05));
          tf2::Transform base_from_source;
          tf2::fromMsg(base_from_source_message.transform, base_from_source);
          *transform = nearest->second * base_from_source;
          return true;
        } catch (const tf2::TransformException&) {
          // 固定外参尚未就绪时，继续走下面的 TF 查询路径。
        }
      }
    }
    if (!stamp.isZero() && !odometry_history_.empty()) {
      return false;
    }
    try {
      geometry_msgs::TransformStamped message =
          transform_buffer_.lookupTransform(odom_frame_, source_frame, stamp,
                                            ros::Duration(0.05));
      tf2::fromMsg(message.transform, *transform);
      return true;
    } catch (const tf2::TransformException&) {
      // 初始化短暂缺少历史 TF 时，只有时间差仍在允许范围内才回退到
      // 最近里程计，防止把旧点云错误地投到当前机身附近。
      if (!has_odometry_ ||
          (!stamp.isZero() && !odometry_stamp_.isZero() &&
           std::abs((stamp - odometry_stamp_).toSec()) >
               maximum_odometry_age_)) {
        return false;
      }
      try {
        geometry_msgs::TransformStamped base_from_source =
            transform_buffer_.lookupTransform(base_frame_, source_frame,
                                              ros::Time(0),
                                              ros::Duration(0.05));
        tf2::Transform transform_base_from_source;
        tf2::fromMsg(base_from_source.transform, transform_base_from_source);
        *transform = odom_from_base_ * transform_base_from_source;
        return true;
      } catch (const tf2::TransformException& exception) {
        ROS_WARN_THROTTLE(2.0, "无法将 %s 点云变换到 %s：%s",
                          source_frame.c_str(), odom_frame_.c_str(),
                          exception.what());
        return false;
      }
    }
  }

  void lidarCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!has_odometry_) {
      ROS_WARN_THROTTLE(2.0, "局部高程图正在等待 Fast-LIO 机器人位姿。");
      return;
    }
    tf2::Transform odom_from_sensor;
    if (!transformToOdom(message->header.frame_id, message->header.stamp,
                         &odom_from_sensor)) {
      return;
    }
    publishGrid(message->header.stamp, message.get(), odom_from_sensor);
  }

  void resetHistoryOnTimeJump(const ros::Time& stamp) {
    if (!last_sensor_stamp_.isZero() && stamp < last_sensor_stamp_) {
      ROS_WARN("检测到仿真时间回退，清空局部累计高程点云。");
      accumulator_->clear();
      odometry_history_.clear();
      last_publish_stamp_ = ros::Time(0);
    }
    last_sensor_stamp_ = stamp;
  }

  void publishGrid(const ros::Time& stamp,
                   const sensor_msgs::PointCloud2* const live_cloud,
                   const tf2::Transform& odom_from_sensor) {
    resetHistoryOnTimeJump(stamp);

    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_z = 0.0;
    double robot_yaw = 0.0;
    if (!currentRobotPose(stamp, &robot_x, &robot_y, &robot_z, &robot_yaw)) {
      return;
    }
    accumulator_->retainWindow(robot_x, robot_y, robot_yaw, robot_z,
                               grid_config_);
    accumulator_->beginObservation(stamp.toSec());

    std::size_t accepted_points = 0;
    std::size_t rejected_points = 0;
    std::vector<ElevationPoint3d> transformed_points;
    // Fast-LIO 真值建图模式输入的 filtered_cloud 已经是在 odom 中的
    // 注册点云，x/y/z 是全局坐标，不能再把它们到 odom 原点的距离当作
    // 雷达量程。原始 Livox 点云仍需执行 0.1~5 m 的传感器量程过滤。
    const bool cloud_already_in_odom =
        live_cloud != nullptr && live_cloud->header.frame_id == odom_frame_;
    const tf2::Vector3 sensor_origin =
        odom_from_sensor * tf2::Vector3(0.0, 0.0, 0.0);
    if (live_cloud != nullptr) {
      try {
        transformed_points.reserve(static_cast<std::size_t>(
            live_cloud->width) * static_cast<std::size_t>(live_cloud->height));
        sensor_msgs::PointCloud2ConstIterator<float> x(*live_cloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> y(*live_cloud, "y");
        sensor_msgs::PointCloud2ConstIterator<float> z(*live_cloud, "z");
        for (; x != x.end(); ++x, ++y, ++z) {
          if (!std::isfinite(*x) || !std::isfinite(*y) ||
              !std::isfinite(*z)) {
            continue;
          }
          const tf2::Vector3 point =
              odom_from_sensor * tf2::Vector3(*x, *y, *z);
          if (!cloud_already_in_odom) {
            const tf2::Vector3 delta = point - sensor_origin;
            const double range = delta.length();
            if (range < minimum_sensor_range_ ||
                range > maximum_sensor_range_) {
              continue;
            }
          }
          transformed_points.push_back(
              ElevationPoint3d{point.x(), point.y(), point.z()});
        }
      } catch (const std::runtime_error& exception) {
        ROS_WARN_THROTTLE(2.0, "激光雷达点云缺少 XYZ 字段：%s",
                          exception.what());
        return;
      }
    }

    // 清除高度以当前楼层地面为参考，而不是以 base_link 为参考。
    // floor_scan_frame 会发布 competition_floor_scan，其 z 就是当前
    // 楼层地面在 odom 中的高度。没有地面 TF 时暂不清除，避免误用机身高度。
    double ray_clear_reference_height = 0.0;
    bool has_floor_reference = false;
    try {
      const geometry_msgs::TransformStamped floor_transform =
          transform_buffer_.lookupTransform(
              odom_frame_, ray_clear_floor_frame_, stamp,
              ros::Duration(0.02));
      ray_clear_reference_height =
          floor_transform.transform.translation.z;
      has_floor_reference = std::isfinite(ray_clear_reference_height);
    } catch (const tf2::TransformException& stamped_exception) {
      // 点云与 floor_scan_frame 的发布时间可能相差一个仿真周期，
      // 精确时间戳查询会失败。清除逻辑本身已经要求同方向、远回波和
      // 多帧确认，因此这里安全地回退到最新 TF，避免整个清除流程被
      // 单次时间戳错位关闭。
      try {
        const geometry_msgs::TransformStamped latest_floor_transform =
            transform_buffer_.lookupTransform(
                odom_frame_, ray_clear_floor_frame_, ros::Time(0),
                ros::Duration(0.02));
        ray_clear_reference_height =
            latest_floor_transform.transform.translation.z;
        has_floor_reference = std::isfinite(ray_clear_reference_height);
        ROS_WARN_THROTTLE(
            5.0,
            "点云时间戳 TF %s 不可用，历史点云清除改用最新 TF。",
            ray_clear_floor_frame_.c_str());
      } catch (const tf2::TransformException& latest_exception) {
        ROS_WARN_THROTTLE(
            2.0,
            "等待当前楼层地面 TF %s，暂不执行历史点云清除。\n"
            "时间戳查询：%s；最新 TF 查询：%s",
            ray_clear_floor_frame_.c_str(), stamped_exception.what(),
            latest_exception.what());
      }
    }
    if (ray_clear_enabled_ && has_floor_reference) {
      // 射线清除高度固定以楼层地面为零点，由
      // ray_clear_min_relative_height/ray_clear_max_relative_height 控制；
      // 不再根据机身高度动态扩大清除范围，避免误删墙体。
      accumulator_->updateRayClearing(
          ElevationPoint3d{sensor_origin.x(), sensor_origin.y(),
                           sensor_origin.z()},
          transformed_points, ray_clear_reference_height);
    }

    const double cos_yaw = std::cos(robot_yaw);
    const double sin_yaw = std::sin(robot_yaw);
    for (const ElevationPoint3d& point : transformed_points) {
      const double dx = point.x - robot_x;
      const double dy = point.y - robot_y;
      const double local_x = cos_yaw * dx + sin_yaw * dy;
      const double local_y = -sin_yaw * dx + cos_yaw * dy;
      const double relative_height = point.z - robot_z;
      const bool in_local_window =
          local_x >= grid_config_.minimum_x &&
          local_x < grid_config_.maximum_x &&
          local_y >= grid_config_.minimum_y &&
          local_y < grid_config_.maximum_y;
      if (!in_local_window ||
          relative_height < grid_config_.minimum_relative_height ||
          relative_height > grid_config_.maximum_relative_height) {
        continue;
      }
      if (accumulator_->insertPoint(point.x, point.y, point.z,
                                    stamp.toSec())) {
        ++accepted_points;
      } else {
        ++rejected_points;
      }
    }

    // 每帧都参与累计，但按 publish_period 限制 ROS 发布负载。
    if (!last_publish_stamp_.isZero() && stamp >= last_publish_stamp_ &&
        (stamp - last_publish_stamp_).toSec() < publish_period_) {
      return;
    }

    accumulator_->buildCells(robot_x, robot_y, robot_yaw, robot_z,
                             stamp.toSec(), grid_config_, &output_cells_);
    sensor_msgs::PointCloud2 output;
    output.header.stamp = stamp;
    output.header.frame_id = odom_frame_;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2Fields(
        9, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
        sensor_msgs::PointField::FLOAT32, "z", 1,
        sensor_msgs::PointField::FLOAT32, "intensity", 1,
        sensor_msgs::PointField::FLOAT32, "roughness", 1,
        sensor_msgs::PointField::FLOAT32, "observation_count", 1,
        sensor_msgs::PointField::FLOAT32, "confidence", 1,
        sensor_msgs::PointField::FLOAT32, "age", 1,
        sensor_msgs::PointField::FLOAT32, "source", 1,
        sensor_msgs::PointField::FLOAT32);
    modifier.resize(output_cells_.size());
    sensor_msgs::PointCloud2Iterator<float> out_x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(output, "z");
    sensor_msgs::PointCloud2Iterator<float> intensity(output, "intensity");
    sensor_msgs::PointCloud2Iterator<float> roughness(output, "roughness");
    sensor_msgs::PointCloud2Iterator<float> observation_count(
        output, "observation_count");
    sensor_msgs::PointCloud2Iterator<float> confidence(output, "confidence");
    sensor_msgs::PointCloud2Iterator<float> age(output, "age");
    sensor_msgs::PointCloud2Iterator<float> source(output, "source");

    std::size_t current_count = 0;
    std::size_t history_count = 0;
    for (const ElevationCell& cell : output_cells_) {
      *out_x = static_cast<float>(cell.x);
      *out_y = static_cast<float>(cell.y);
      *out_z = static_cast<float>(cell.height);
      *intensity = static_cast<float>(cell.height - robot_z);
      *roughness = static_cast<float>(cell.roughness);
      *observation_count = static_cast<float>(cell.observation_count);
      *confidence = static_cast<float>(cell.confidence);
      *age = static_cast<float>(cell.age);
      *source = static_cast<float>(static_cast<std::uint8_t>(cell.source));
      if (cell.source == ElevationSource::kCurrent) {
        ++current_count;
      } else if (cell.source == ElevationSource::kHistory) {
        ++history_count;
      }
      ++out_x;
      ++out_y;
      ++out_z;
      ++intensity;
      ++roughness;
      ++observation_count;
      ++confidence;
      ++age;
      ++source;
    }
    output.is_dense = true;
    publisher_.publish(output);

    last_publish_stamp_ = stamp;
    ROS_INFO_THROTTLE(
        5.0,
        "局部累计高程点云：体素=%zu（本帧点=%zu，当前体素=%zu，"
        "历史体素=%zu，容量拒绝=%zu）。",
        accumulator_->size(), accepted_points, current_count,
        history_count, rejected_points);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  LocalElevationGridConfig grid_config_;
  std::unique_ptr<LocalElevationPointAccumulator> accumulator_;
  ros::Publisher publisher_;
  ros::Subscriber lidar_subscriber_;
  ros::Subscriber odometry_subscriber_;
  std::string lidar_topic_;
  std::string map_topic_;
  std::string odometry_topic_;
  std::string output_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  double minimum_sensor_range_ = 0.1;
  double maximum_sensor_range_ = 5.0;
  double maximum_odometry_age_ = 0.25;
  double accumulation_voxel_size_ = 0.05;
  int maximum_accumulated_voxels_ = 250000;
  int ray_clear_confirm_frames_ = 3;
  int ray_clear_window_frames_ = 5;
  bool ray_clear_enabled_ = true;
  double ray_clear_min_relative_height_ = 0.08;
  double ray_clear_max_relative_height_ = 10.0;
  double ray_clear_range_margin_ = 0.10;
  double ray_clear_angular_tolerance_degrees_ = 3.0;
  double ray_clear_floor_band_height_ = 0.30;
  double ray_clear_floor_point_tolerance_ = 0.08;
  double ray_clear_floor_assisted_min_height_ = 0.08;
  double ray_clear_z_margin_ = 0.05;
  int ground_replace_confirm_frames_ = 2;
  std::string ray_clear_floor_frame_ = "competition_floor_scan";
  double publish_period_ = 0.08;
  bool has_odometry_ = false;
  tf2::Transform odom_from_base_;
  ros::Time odometry_stamp_;
  using TimedPose = std::pair<ros::Time, tf2::Transform>;
  std::deque<TimedPose> odometry_history_;
  ros::Time last_sensor_stamp_;
  ros::Time last_publish_stamp_;
  std::vector<ElevationCell> output_cells_;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "local_elevation_map");
  try {
    competition_slam::LocalElevationMapNode node;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("局部高程图启动失败：%s", exception.what());
    return 1;
  }
  return 0;
}
