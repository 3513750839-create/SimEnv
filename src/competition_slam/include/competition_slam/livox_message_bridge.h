#pragma once

#include <livox_ros_driver/CustomMsg.h>
#include <sensor_msgs/PointCloud2.h>
#include <unitree_guide/CustomMsg.h>

#include <vector>

namespace competition_slam {

class LivoxMessageBridge {
 public:
  static livox_ros_driver::CustomMsg filterAndConvert(
      const unitree_guide::CustomMsg& input, float minimum_range,
      float maximum_range);

  static sensor_msgs::PointCloud2 toPointCloud2(
      const livox_ros_driver::CustomMsg& input);

  static livox_ros_driver::CustomMsg combineFrames(
      const std::vector<livox_ros_driver::CustomMsg>& frames);

  static bool accumulateCompleteWindow(
      const livox_ros_driver::CustomMsg& frame, std::size_t required_frames,
      std::vector<livox_ros_driver::CustomMsg>* pending_frames,
      livox_ros_driver::CustomMsg* completed_window);
};

}  // namespace competition_slam
