#include <competition_slam/livox_message_bridge.h>

#include <livox_ros_driver/CustomMsg.h>
#include <ros/ros.h>
#include <unitree_guide/CustomMsg.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace competition_slam {

class LivoxMessageBridgeNode {
 public:
  LivoxMessageBridgeNode() : private_node_handle_("~") {
    private_node_handle_.param<std::string>("input_topic", input_topic_,
                                            "/livox/lidar2");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_, "/competition_slam/livox");
    private_node_handle_.param<std::string>(
        "pointcloud_output_topic", pointcloud_output_topic_,
        "/competition_slam/livox_points");
    private_node_handle_.param("minimum_range", minimum_range_, 0.1F);
    private_node_handle_.param("maximum_range", maximum_range_, 40.0F);
    private_node_handle_.param("accumulation_frames", accumulation_frames_, 1);
    private_node_handle_.param("initial_warmup_frames", initial_warmup_frames_,
                               20);
    private_node_handle_.param("timing_diagnostics", timing_diagnostics_, true);
    private_node_handle_.param("timing_diagnostic_period",
                               timing_diagnostic_period_, 5.0);
    if (!std::isfinite(timing_diagnostic_period_) ||
        timing_diagnostic_period_ <= 0.0) {
      timing_diagnostic_period_ = 5.0;
    }
    if (accumulation_frames_ < 1) {
      ROS_WARN("accumulation_frames must be >= 1; using 1");
      accumulation_frames_ = 1;
    }
    if (initial_warmup_frames_ < 0) {
      ROS_WARN("initial_warmup_frames must be >= 0; using 0");
      initial_warmup_frames_ = 0;
    }

    publisher_ = node_handle_.advertise<livox_ros_driver::CustomMsg>(
        output_topic_, 10);
    pointcloud_publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
        pointcloud_output_topic_, 10);
    subscriber_ = node_handle_.subscribe(
        input_topic_, 10, &LivoxMessageBridgeNode::pointCloudCallback, this);
  }

 private:
  void pointCloudCallback(const unitree_guide::CustomMsg::ConstPtr& message) {
    if (!last_input_stamp_.isZero() &&
        message->header.stamp <= last_input_stamp_) {
      warmup_frames_received_ = 0;
      accumulated_frames_.clear();
    }
    last_input_stamp_ = message->header.stamp;
    if (warmup_frames_received_ < initial_warmup_frames_) {
      ++warmup_frames_received_;
      if (warmup_frames_received_ == initial_warmup_frames_) {
        ROS_INFO("Fast-LIO IMU 预热完成：已等待 %d 个雷达周期，开始发送点云。",
                 initial_warmup_frames_);
      }
      return;
    }

    const auto filtered = LivoxMessageBridge::filterAndConvert(
        *message, minimum_range_, maximum_range_);
    reportTiming(message->header.stamp, filtered);
    livox_ros_driver::CustomMsg accumulated;
    if (!LivoxMessageBridge::accumulateCompleteWindow(
            filtered, static_cast<std::size_t>(accumulation_frames_),
            &accumulated_frames_, &accumulated)) {
      return;
    }
    publisher_.publish(accumulated);
    pointcloud_publisher_.publish(
        LivoxMessageBridge::toPointCloud2(accumulated));
  }

  void reportTiming(const ros::Time& stamp,
                    const livox_ros_driver::CustomMsg& message) {
    if (!timing_diagnostics_) return;
    const ros::Time now = ros::Time::now();
    if (!last_timing_log_.isZero() &&
        (now - last_timing_log_).toSec() < timing_diagnostic_period_) {
      return;
    }
    last_timing_log_ = now;
    uint32_t minimum_offset = 0U;
    uint32_t maximum_offset = 0U;
    std::size_t nonzero_offsets = 0U;
    if (!message.points.empty()) {
      minimum_offset = message.points.front().offset_time;
      for (const auto& point : message.points) {
        minimum_offset = std::min(minimum_offset, point.offset_time);
        maximum_offset = std::max(maximum_offset, point.offset_time);
        if (point.offset_time != 0U) ++nonzero_offsets;
      }
    }
    ROS_INFO("Livox 时间诊断：stamp=%.6f 点数=%zu offset=[%u,%u] 非零=%zu。%s",
             stamp.toSec(), message.points.size(), minimum_offset,
             maximum_offset, nonzero_offsets,
             nonzero_offsets == 0U
                 ? "当前为 Gazebo 同时刻整帧扫描，不执行人为逐点去畸变。"
                 : "保留真实逐点时间，Fast-LIO 将执行逐点去畸变。");
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber subscriber_;
  ros::Publisher publisher_;
  ros::Publisher pointcloud_publisher_;
  std::string input_topic_;
  std::string output_topic_;
  std::string pointcloud_output_topic_;
  float minimum_range_ = 0.1F;
  float maximum_range_ = 40.0F;
  int accumulation_frames_ = 1;
  int initial_warmup_frames_ = 20;
  int warmup_frames_received_ = 0;
  bool timing_diagnostics_ = true;
  double timing_diagnostic_period_ = 5.0;
  ros::Time last_timing_log_;
  ros::Time last_input_stamp_;
  std::vector<livox_ros_driver::CustomMsg> accumulated_frames_;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "livox_message_bridge");
  competition_slam::LivoxMessageBridgeNode node;
  ros::spin();
  return 0;
}
