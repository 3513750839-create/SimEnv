#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace competition_navigation {

class ScanCmdVelRelay {
 public:
  ScanCmdVelRelay() : private_node_handle_("~") {
    private_node_handle_.param<std::string>("scan_topic", scan_topic_,
                                            "/scan/cmd_vel");
    private_node_handle_.param<std::string>("output_topic", output_topic_,
                                            "/cmd_vel");
    private_node_handle_.param("enabled", enabled_, true);
    private_node_handle_.param("source_timeout", source_timeout_, 0.5);
    private_node_handle_.param("maximum_linear_x", maximum_linear_x_, 0.60);
    private_node_handle_.param("maximum_linear_y", maximum_linear_y_, 0.0);
    private_node_handle_.param("maximum_angular_z", maximum_angular_z_, 0.60);

    output_publisher_ =
        node_handle_.advertise<geometry_msgs::Twist>(output_topic_, 10);
    scan_subscriber_ = node_handle_.subscribe(
        scan_topic_, 10, &ScanCmdVelRelay::scanCallback, this);
    watchdog_timer_ = node_handle_.createTimer(
        ros::Duration(0.05), &ScanCmdVelRelay::watchdogCallback, this);

    ROS_INFO("SCAN速度安全转发已启动：enabled=%s，%s -> %s。",
             enabled_ ? "true" : "false", scan_topic_.c_str(),
             output_topic_.c_str());
  }

  ~ScanCmdVelRelay() { publishStop(); }

 private:
  static double clamp(const double value, const double limit) {
    if (!std::isfinite(value) || limit <= 0.0) return 0.0;
    return std::max(-limit, std::min(limit, value));
  }

  void scanCallback(const geometry_msgs::Twist::ConstPtr& message) {
    if (!message) return;
    last_source_time_ = ros::Time::now();
    have_source_ = true;
    if (!enabled_) return;
    geometry_msgs::Twist output;
    output.linear.x = clamp(message->linear.x, maximum_linear_x_);
    output.linear.y = clamp(message->linear.y, maximum_linear_y_);
    output.angular.z = clamp(message->angular.z, maximum_angular_z_);
    output_publisher_.publish(output);
  }

  void watchdogCallback(const ros::TimerEvent&) {
    if (!enabled_ || !have_source_) return;
    const double age = (ros::Time::now() - last_source_time_).toSec();
    if (age >= 0.0 && age <= source_timeout_) return;
    publishStop();
    have_source_ = false;
    ROS_WARN_THROTTLE(2.0, "SCAN速度超时，已向底层发送零速。");
  }

  void publishStop() {
    if (enabled_ && output_publisher_) {
      output_publisher_.publish(geometry_msgs::Twist());
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber scan_subscriber_;
  ros::Publisher output_publisher_;
  ros::Timer watchdog_timer_;
  std::string scan_topic_;
  std::string output_topic_;
  bool enabled_{true};
  bool have_source_{false};
  ros::Time last_source_time_;
  double source_timeout_{0.5};
  double maximum_linear_x_{0.60};
  double maximum_linear_y_{0.0};
  double maximum_angular_z_{0.60};
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "scan_cmd_vel_relay");
  competition_navigation::ScanCmdVelRelay relay;
  ros::spin();
  return 0;
}
