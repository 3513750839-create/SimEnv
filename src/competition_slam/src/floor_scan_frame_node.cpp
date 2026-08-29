#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <string>

namespace competition_slam {

class FloorScanFrameNode {
 public:
  FloorScanFrameNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>(
        "odometry_topic", odometry_topic_,
        "/competition_slam/fastlio/odometry");
    private_node_handle_.param<std::string>("odom_frame", odom_frame_,
                                            "odom");
    private_node_handle_.param<std::string>("sensor_frame", sensor_frame_,
                                            "laser_livox");
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param<std::string>(
        "output_frame", output_frame_, "competition_floor_scan");
    private_node_handle_.param("floor_z", floor_z_, 0.0);
    private_node_handle_.param<std::string>(
        "floor_z_map_topic", floor_z_map_topic_,
        "/competition_slam/current_floor_z_map");
    private_node_handle_.param<std::string>("floor_z_map_frame",
                                            floor_z_map_frame_, "map");
    private_node_handle_.param("initial_floor_z_map", floor_z_map_, 0.0);
    if (!std::isfinite(floor_z_)) {
      ROS_WARN("floor_z 无效，改用一楼地面 0.0 m。");
      floor_z_ = 0.0;
    }

    subscriber_ = node_handle_.subscribe(
        odometry_topic_, 20, &FloorScanFrameNode::odometryCallback, this);
    floor_z_subscriber_ = node_handle_.subscribe(
        floor_z_map_topic_, 2, &FloorScanFrameNode::floorZCallback, this);
    ROS_INFO(
        "楼层高度滤波坐标系已启动：%s，初始 %s 楼层 z=%.3f m，雷达=%s。",
        output_frame_.c_str(), floor_z_map_frame_.c_str(), floor_z_map_,
        sensor_frame_.c_str());
  }

 private:
  void floorZCallback(const std_msgs::Float64::ConstPtr& message) {
    if (message == nullptr || !std::isfinite(message->data)) return;
    floor_z_map_ = message->data;
    ROS_INFO("楼层状态机切换高度滤波基准：%s z=%.3f m。",
             floor_z_map_frame_.c_str(), floor_z_map_);
  }

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (message == nullptr || message->header.stamp.isZero() ||
        message->header.frame_id != odom_frame_) {
      ROS_WARN_THROTTLE(2.0,
                        "楼层投影坐标系等待 %s 坐标系的有效里程计。",
                        odom_frame_.c_str());
      return;
    }

    geometry_msgs::TransformStamped base_from_sensor_message;
    try {
      // 这里只读取机器人模型中的固定外参，不依赖某个运行时 TF 时刻。
      base_from_sensor_message = transform_buffer_.lookupTransform(
          base_frame_, sensor_frame_, ros::Time(0), ros::Duration(0.05));
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(
          2.0, "等待机器人模型固定外参 %s <- %s：%s",
          base_frame_.c_str(), sensor_frame_.c_str(), exception.what());
      return;
    }

    tf2::Transform odom_from_base;
    tf2::Transform base_from_sensor;
    tf2::fromMsg(message->pose.pose, odom_from_base);
    tf2::fromMsg(base_from_sensor_message.transform, base_from_sensor);
    const tf2::Transform odom_from_sensor =
        odom_from_base * base_from_sensor;
    double floor_z_in_odom = floor_z_;
    try {
      // 状态机发布的是建筑 map 坐标的楼层高度；转换到 odom 后再
      // 放置投影坐标系，不能直接把 0/2.6/5.2 当成 odom 高度。
      geometry_msgs::TransformStamped map_to_odom;
      try {
        map_to_odom = transform_buffer_.lookupTransform(
            odom_frame_, floor_z_map_frame_, message->header.stamp,
            ros::Duration(0.05));
      } catch (const tf2::TransformException&) {
        // state_from_gazebo 的 map->odom 是常值，只是按仿真时钟重复
        // 广播；时间戳偶尔错开时使用最新值仍比回退到错误楼层安全。
        map_to_odom = transform_buffer_.lookupTransform(
            odom_frame_, floor_z_map_frame_, ros::Time(0),
            ros::Duration(0.05));
      }
      tf2::Transform odom_from_map;
      tf2::fromMsg(map_to_odom.transform, odom_from_map);
      floor_z_in_odom =
          (odom_from_map * tf2::Vector3(0.0, 0.0, floor_z_map_)).z();
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(
          2.0, "无法将 %s 楼层高度转换到 %s，使用备用 odom z=%.3f：%s",
          floor_z_map_frame_.c_str(), odom_frame_.c_str(), floor_z_,
          exception.what());
    }
    const tf2::Quaternion sensor_rotation = odom_from_sensor.getRotation();
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(sensor_rotation).getRPY(roll, pitch, yaw);
    if (!std::isfinite(yaw)) return;

    tf2::Quaternion level_rotation;
    level_rotation.setRPY(0.0, 0.0, yaw);
    level_rotation.normalize();

    geometry_msgs::TransformStamped floor_frame;
    floor_frame.header.stamp = message->header.stamp;
    floor_frame.header.frame_id = odom_frame_;
    floor_frame.child_frame_id = output_frame_;
    floor_frame.transform.translation.x =
        odom_from_sensor.getOrigin().x();
    floor_frame.transform.translation.y =
        odom_from_sensor.getOrigin().y();
    floor_frame.transform.translation.z = floor_z_in_odom;
    floor_frame.transform.rotation = tf2::toMsg(level_rotation);
    transform_broadcaster_.sendTransform(floor_frame);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber subscriber_;
  ros::Subscriber floor_z_subscriber_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  tf2_ros::TransformBroadcaster transform_broadcaster_;
  std::string odometry_topic_;
  std::string odom_frame_;
  std::string sensor_frame_;
  std::string base_frame_;
  std::string output_frame_;
  std::string floor_z_map_topic_;
  std::string floor_z_map_frame_;
  double floor_z_ = 0.0;
  double floor_z_map_ = 0.0;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "floor_scan_frame");
  competition_slam::FloorScanFrameNode node;
  ros::spin();
  return 0;
}
