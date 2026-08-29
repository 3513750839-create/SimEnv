#include <geometry_msgs/TransformStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <boost/bind.hpp>
#include <cmath>
#include <memory>
#include <string>

namespace competition_navigation {

class ScanSensorAdapter {
 public:
  ScanSensorAdapter()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>(
        "cloud_topic", cloud_topic_,
        "/competition_slam/fastlio/self_filtered_cloud");
    private_node_handle_.param<std::string>(
        "odometry_topic", odometry_topic_,
        "/competition_slam/truth/odometry");
    private_node_handle_.param<std::string>(
        "output_cloud_topic", output_cloud_topic_,
        "/competition_navigation/scan/cloud");
    private_node_handle_.param<std::string>(
        "output_body_pose_topic", output_body_pose_topic_,
        "/competition_navigation/scan/body_pose");
    private_node_handle_.param<std::string>(
        "output_sensor_pose_topic", output_sensor_pose_topic_,
        "/competition_navigation/scan/sensor_pose");
    private_node_handle_.param<std::string>("world_frame", world_frame_,
                                            "odom");
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            "base");
    private_node_handle_.param<std::string>("sensor_frame", sensor_frame_,
                                            "laser_livox");
    private_node_handle_.param("maximum_time_offset", maximum_time_offset_,
                               0.05);

    cloud_publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
        output_cloud_topic_, 2);
    body_pose_publisher_ = node_handle_.advertise<nav_msgs::Odometry>(
        output_body_pose_topic_, 10);
    sensor_pose_publisher_ = node_handle_.advertise<nav_msgs::Odometry>(
        output_sensor_pose_topic_, 10);

    cloud_subscriber_.reset(new CloudSubscriber(node_handle_, cloud_topic_, 10));
    odometry_subscriber_.reset(
        new OdometrySubscriber(node_handle_, odometry_topic_, 100));
    synchronizer_.reset(new Synchronizer(
        SyncPolicy(100), *cloud_subscriber_, *odometry_subscriber_));
    synchronizer_->setMaxIntervalDuration(
        ros::Duration(std::max(0.001, maximum_time_offset_)));
    synchronizer_->registerCallback(
        boost::bind(&ScanSensorAdapter::synchronizedCallback, this, _1, _2));

    ROS_INFO("SCAN A1 传感器适配器已启动：cloud=%s odom=%s，输出坐标系=%s，"
             "雷达外参=%s->%s。",
             cloud_topic_.c_str(), odometry_topic_.c_str(),
             world_frame_.c_str(), base_frame_.c_str(), sensor_frame_.c_str());
  }

 private:
  using CloudSubscriber = message_filters::Subscriber<sensor_msgs::PointCloud2>;
  using OdometrySubscriber = message_filters::Subscriber<nav_msgs::Odometry>;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
      sensor_msgs::PointCloud2, nav_msgs::Odometry>;
  using Synchronizer = message_filters::Synchronizer<SyncPolicy>;

  static std::string normalizedFrame(std::string frame) {
    while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
    return frame;
  }

  bool loadBaseFromSensor(const ros::Time& stamp) {
    if (have_base_from_sensor_) return true;
    try {
      const geometry_msgs::TransformStamped transform =
          transform_buffer_.lookupTransform(base_frame_, sensor_frame_, stamp,
                                            ros::Duration(0.1));
      tf2::fromMsg(transform.transform, base_from_sensor_);
      have_base_from_sensor_ = true;
      ROS_INFO("SCAN 已读取 A1 雷达外参 %s <- %s。", base_frame_.c_str(),
               sensor_frame_.c_str());
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0, "等待 A1 雷达外参 %s <- %s：%s",
                        base_frame_.c_str(), sensor_frame_.c_str(),
                        exception.what());
      return false;
    }
  }

  void synchronizedCallback(
      const sensor_msgs::PointCloud2::ConstPtr& cloud,
      const nav_msgs::Odometry::ConstPtr& odometry) {
    if (!cloud || !odometry || cloud->header.stamp.isZero() ||
        odometry->header.stamp.isZero()) {
      return;
    }
    const double offset =
        std::abs((cloud->header.stamp - odometry->header.stamp).toSec());
    if (offset > maximum_time_offset_) {
      ROS_WARN_THROTTLE(2.0,
                        "SCAN 拒绝不同步输入：点云/里程计相差 %.4f s。",
                        offset);
      return;
    }
    if (normalizedFrame(cloud->header.frame_id) !=
        normalizedFrame(world_frame_)) {
      ROS_ERROR_THROTTLE(
          2.0,
          "SCAN 输入点云必须已经位于 %s；当前 frame_id=%s，拒绝错误射线。",
          world_frame_.c_str(), cloud->header.frame_id.c_str());
      return;
    }
    if (normalizedFrame(odometry->header.frame_id) !=
        normalizedFrame(world_frame_)) {
      ROS_ERROR_THROTTLE(
          2.0, "SCAN 里程计必须位于 %s；当前 frame_id=%s。",
          world_frame_.c_str(), odometry->header.frame_id.c_str());
      return;
    }
    if (!loadBaseFromSensor(cloud->header.stamp)) return;

    tf2::Transform world_from_base;
    tf2::fromMsg(odometry->pose.pose, world_from_base);
    const tf2::Transform world_from_sensor =
        world_from_base * base_from_sensor_;

    nav_msgs::Odometry body_pose = *odometry;
    body_pose.header.stamp = cloud->header.stamp;
    body_pose.header.frame_id = world_frame_;
    body_pose.child_frame_id = base_frame_;

    nav_msgs::Odometry sensor_pose;
    sensor_pose.header = body_pose.header;
    sensor_pose.child_frame_id = sensor_frame_;
    sensor_pose.pose.pose.position.x = world_from_sensor.getOrigin().x();
    sensor_pose.pose.pose.position.y = world_from_sensor.getOrigin().y();
    sensor_pose.pose.pose.position.z = world_from_sensor.getOrigin().z();
    sensor_pose.pose.pose.orientation =
        tf2::toMsg(world_from_sensor.getRotation());

    sensor_msgs::PointCloud2 synchronized_cloud = *cloud;
    synchronized_cloud.header.frame_id = world_frame_;

    // Publish the ray origin before the cloud.  Upstream SCAN stores the most
    // recent sensor pose, so this ordering prevents a cloud from using the
    // previous scan's origin.
    body_pose_publisher_.publish(body_pose);
    sensor_pose_publisher_.publish(sensor_pose);
    cloud_publisher_.publish(synchronized_cloud);

    ROS_INFO_THROTTLE(5.0,
                      "SCAN 输入同步正常：点云/里程计偏差 %.4f s。", offset);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  tf2::Transform base_from_sensor_;
  bool have_base_from_sensor_{false};

  std::unique_ptr<CloudSubscriber> cloud_subscriber_;
  std::unique_ptr<OdometrySubscriber> odometry_subscriber_;
  std::unique_ptr<Synchronizer> synchronizer_;
  ros::Publisher cloud_publisher_;
  ros::Publisher body_pose_publisher_;
  ros::Publisher sensor_pose_publisher_;

  std::string cloud_topic_;
  std::string odometry_topic_;
  std::string output_cloud_topic_;
  std::string output_body_pose_topic_;
  std::string output_sensor_pose_topic_;
  std::string world_frame_;
  std::string base_frame_;
  std::string sensor_frame_;
  double maximum_time_offset_{0.05};
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "scan_sensor_adapter");
  competition_navigation::ScanSensorAdapter adapter;
  ros::spin();
  return 0;
}
