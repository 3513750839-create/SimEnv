#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace competition_navigation {

class MapToOdomAdapterNode {
 public:
  MapToOdomAdapterNode()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    private_node_handle_.param<std::string>(
        "input_path_topic", input_path_topic_,
        "/competition_navigation/global_plan");
    private_node_handle_.param<std::string>("output_path_topic",
                                            output_path_topic_, "/initial_path");
    private_node_handle_.param<std::string>("target_frame", target_frame_,
                                            "odom");
    private_node_handle_.param<std::string>("base_frame", base_frame_, "base");
    private_node_handle_.param("trim_behind_distance", trim_behind_distance_,
                               0.20);
    trim_behind_distance_ = std::max(0.0, trim_behind_distance_);

    path_subscriber_ = node_handle_.subscribe(
        input_path_topic_, 1, &MapToOdomAdapterNode::pathCallback, this);
    path_publisher_ = node_handle_.advertise<nav_msgs::Path>(
        output_path_topic_, 1, true);
    ROS_INFO("map->odom路径适配器已启动：%s -> %s。", input_path_topic_.c_str(),
             output_path_topic_.c_str());
  }

 private:
  bool transformPath(const nav_msgs::Path& input, nav_msgs::Path* output) {
    if (output == nullptr || input.poses.empty()) return false;
    output->header.stamp = ros::Time::now();
    output->header.frame_id = target_frame_;
    output->poses.clear();
    output->poses.reserve(input.poses.size());
    for (const auto& source_pose : input.poses) {
      geometry_msgs::PoseStamped source = source_pose;
      if (source.header.frame_id.empty()) source.header.frame_id = input.header.frame_id;
      if (source.header.frame_id.empty()) return false;
      if (source.header.stamp.isZero()) source.header.stamp = ros::Time(0);
      geometry_msgs::PoseStamped transformed;
      try {
        transform_buffer_.transform(source, transformed, target_frame_,
                                    ros::Duration(0.2));
      } catch (const tf2::TransformException& exception) {
        ROS_WARN_THROTTLE(2.0, "路径无法从 %s 转换到 %s：%s",
                          source.header.frame_id.c_str(), target_frame_.c_str(),
                          exception.what());
        return false;
      }
      transformed.header = output->header;
      output->poses.push_back(transformed);
    }
    trimBehindRobot(output);
    return output->poses.size() >= 1U;
  }

  void trimBehindRobot(nav_msgs::Path* path) const {
    if (path == nullptr || path->poses.size() < 2U) return;
    geometry_msgs::TransformStamped transform;
    try {
      transform = transform_buffer_.lookupTransform(
          target_frame_, base_frame_, ros::Time(0), ros::Duration(0.1));
    } catch (const tf2::TransformException&) {
      return;
    }
    const double robot_x = transform.transform.translation.x;
    const double robot_y = transform.transform.translation.y;
    std::size_t nearest = 0U;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0U; index < path->poses.size(); ++index) {
      const double d = std::hypot(path->poses[index].pose.position.x - robot_x,
                                  path->poses[index].pose.position.y - robot_y);
      if (d < best) {
        best = d;
        nearest = index;
      }
    }
    while (nearest > 0U &&
           std::hypot(path->poses[nearest - 1U].pose.position.x - robot_x,
                      path->poses[nearest - 1U].pose.position.y - robot_y) <
               trim_behind_distance_)
      --nearest;
    if (nearest > 0U)
      path->poses.erase(path->poses.begin(), path->poses.begin() + nearest);
  }

  void pathCallback(const nav_msgs::Path::ConstPtr& message) {
    if (message == nullptr || message->poses.empty()) {
      nav_msgs::Path empty;
      empty.header.frame_id = target_frame_;
      empty.header.stamp = ros::Time::now();
      path_publisher_.publish(empty);
      return;
    }
    nav_msgs::Path output;
    if (transformPath(*message, &output)) path_publisher_.publish(output);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ros::Subscriber path_subscriber_;
  ros::Publisher path_publisher_;
  std::string input_path_topic_;
  std::string output_path_topic_;
  std::string target_frame_;
  std::string base_frame_;
  double trim_behind_distance_ = 0.20;
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "map_to_odom_adapter_node");
  competition_navigation::MapToOdomAdapterNode node;
  ros::spin();
  return 0;
}
