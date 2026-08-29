#include <competition_slam/scan_occupancy_grid.h>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Int32.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <string>
#include <vector>

namespace competition_slam {

class ScanOccupancyMapNode {
 public:
  ScanOccupancyMapNode()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_),
        config_(loadConfig()) {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_, "/competition_slam/scan");
    private_node_handle_.param<std::string>(
        "visibility_input_topic", visibility_input_topic_,
        "/competition_slam/visibility_scan");
    private_node_handle_.param("visibility_max_age", visibility_max_age_,
                               0.20);
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_, "/competition_slam/global_height_map");
    private_node_handle_.param<std::string>("target_frame", target_frame_,
                                            "odom");
    private_node_handle_.param("floor_count", floor_count_, 3);
    floor_count_ = std::max(1, std::min(3, floor_count_));
    floor_z_map_.resize(static_cast<std::size_t>(floor_count_));
    floor_z_map_[0] = 0.0;
    if (floor_count_ > 1) floor_z_map_[1] = 2.6;
    if (floor_count_ > 2) floor_z_map_[2] = 5.2;
    private_node_handle_.param("floor_0_z", floor_z_map_[0], floor_z_map_[0]);
    if (floor_count_ > 1) {
      private_node_handle_.param("floor_1_z", floor_z_map_[1], floor_z_map_[1]);
    }
    if (floor_count_ > 2) {
      private_node_handle_.param("floor_2_z", floor_z_map_[2], floor_z_map_[2]);
    }

    output_topics_.push_back(output_topic_);
    if (floor_count_ > 1) {
      std::string topic;
      private_node_handle_.param<std::string>(
          "floor_1_output_topic", topic,
          "/competition_slam/floor_1/global_height_map");
      output_topics_.push_back(topic);
    }
    if (floor_count_ > 2) {
      std::string topic;
      private_node_handle_.param<std::string>(
          "floor_2_output_topic", topic,
          "/competition_slam/floor_2/global_height_map");
      output_topics_.push_back(topic);
    }

    for (int floor = 0; floor < floor_count_; ++floor) {
      // 出生平台的强制可通行白名单只属于一楼；不能复制到二、三楼。
      ScanOccupancyGridConfig floor_config = config_;
      if (floor > 0) {
        floor_config.force_free_rectangle_1_enabled = false;
        floor_config.force_free_rectangle_2_enabled = false;
      }
      grids_.emplace_back(floor_config);
      nav_msgs::OccupancyGrid map;
      map.header.frame_id = target_frame_;
      map.info.resolution = static_cast<float>(config_.resolution);
      map.info.width = static_cast<std::uint32_t>(grids_.back().width());
      map.info.height = static_cast<std::uint32_t>(grids_.back().height());
      map.info.origin.position.x = config_.minimum_x;
      map.info.origin.position.y = config_.minimum_y;
      map.info.origin.position.z = floor_z_map_[static_cast<std::size_t>(floor)];
      map.info.origin.orientation.w = 1.0;
      map.data = grids_.back().data();
      maps_.push_back(map);
      publishers_.push_back(node_handle_.advertise<nav_msgs::OccupancyGrid>(
          output_topics_[static_cast<std::size_t>(floor)], 1, true));
    }

    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    active_floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2, &ScanOccupancyMapNode::activeFloorCallback,
        this);
    scan_subscriber_ = node_handle_.subscribe(
        input_topic_, 10, &ScanOccupancyMapNode::scanCallback, this);
    visibility_subscriber_ = node_handle_.subscribe(
        visibility_input_topic_, 10,
        &ScanOccupancyMapNode::visibilityCallback, this);
    ROS_INFO("多楼层二维激光栅格已启动：障碍扫描=%s，可见地面扫描=%s，"
             "楼层数=%d，坐标系=%s。",
             input_topic_.c_str(), visibility_input_topic_.c_str(),
             floor_count_, target_frame_.c_str());
  }

 private:
  ScanOccupancyGridConfig loadConfig() {
    ScanOccupancyGridConfig config;
    private_node_handle_.param("minimum_x", config.minimum_x, -15.0);
    private_node_handle_.param("maximum_x", config.maximum_x, 15.0);
    private_node_handle_.param("minimum_y", config.minimum_y, -4.0);
    private_node_handle_.param("maximum_y", config.maximum_y, 36.5);
    private_node_handle_.param("resolution", config.resolution, 0.03);
    private_node_handle_.param("force_free_rectangle_1_enabled",
                               config.force_free_rectangle_1_enabled, false);
    private_node_handle_.param("force_free_rectangle_1_minimum_x",
                               config.force_free_rectangle_1_minimum_x, 0.0);
    private_node_handle_.param("force_free_rectangle_1_maximum_x",
                               config.force_free_rectangle_1_maximum_x, 0.0);
    private_node_handle_.param("force_free_rectangle_1_minimum_y",
                               config.force_free_rectangle_1_minimum_y, 0.0);
    private_node_handle_.param("force_free_rectangle_1_maximum_y",
                               config.force_free_rectangle_1_maximum_y, 0.0);
    private_node_handle_.param("force_free_rectangle_2_enabled",
                               config.force_free_rectangle_2_enabled, false);
    private_node_handle_.param("force_free_rectangle_2_minimum_x",
                               config.force_free_rectangle_2_minimum_x, 0.0);
    private_node_handle_.param("force_free_rectangle_2_maximum_x",
                               config.force_free_rectangle_2_maximum_x, 0.0);
    private_node_handle_.param("force_free_rectangle_2_minimum_y",
                               config.force_free_rectangle_2_minimum_y, 0.0);
    private_node_handle_.param("force_free_rectangle_2_maximum_y",
                               config.force_free_rectangle_2_maximum_y, 0.0);
    return config;
  }

  bool transformAtStamp(const sensor_msgs::LaserScan& scan,
                        tf2::Transform* const target_from_scan) const {
    if (target_from_scan == nullptr || scan.header.frame_id.empty() ||
        scan.header.stamp.isZero()) {
      return false;
    }
    if (scan.header.frame_id == target_frame_) {
      target_from_scan->setIdentity();
      return true;
    }
    try {
      const geometry_msgs::TransformStamped message =
          transform_buffer_.lookupTransform(
              target_frame_, scan.header.frame_id, scan.header.stamp,
              ros::Duration(0.05));
      tf2::fromMsg(message.transform, *target_from_scan);
      return true;
    } catch (const tf2::TransformException& exception) {
      ROS_WARN_THROTTLE(2.0,
                        "二维激光在仿真时间戳无法变换到 %s，丢弃该帧：%s",
                        target_frame_.c_str(), exception.what());
      return false;
    }
  }

  void activeFloorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr || message->data < 0 ||
        message->data >= floor_count_) {
      ROS_WARN_THROTTLE(2.0, "忽略无效楼层索引 %d（有效范围 0~%d）。",
                        message == nullptr ? -1 : message->data,
                        floor_count_ - 1);
      return;
    }
    const std::size_t next_floor = static_cast<std::size_t>(message->data);
    if (next_floor == active_floor_) return;
    active_floor_ = next_floor;
    ROS_INFO("二维地图切换到第 %d 层；此前地图保持不变。",
             static_cast<int>(active_floor_));
    // 只初始化刚切换到的楼层。其他楼层不发布，避免把尚未到达楼层的
    // 空栅格以 latched 消息送入 costmap/RViz。
    publishActiveMap(ros::Time::now());
  }

  void publishActiveMap(const ros::Time& stamp) {
    maps_[active_floor_].header.stamp = stamp;
    maps_[active_floor_].data = grids_[active_floor_].data();
    publishers_[active_floor_].publish(maps_[active_floor_]);
  }

  static bool validRange(const sensor_msgs::LaserScan& scan,
                         const double range) {
    return std::isfinite(range) && range >= scan.range_min &&
           range <= scan.range_max;
  }

  void visibilityCallback(
      const sensor_msgs::LaserScan::ConstPtr& visibility_scan) {
    if (visibility_scan == nullptr || visibility_scan->header.stamp.isZero() ||
        visibility_scan->ranges.empty()) {
      return;
    }
    latest_visibility_scan_ = visibility_scan;
  }

  static bool scansCompatible(const sensor_msgs::LaserScan& obstacle_scan,
                              const sensor_msgs::LaserScan& visibility_scan) {
    return obstacle_scan.ranges.size() == visibility_scan.ranges.size() &&
           std::abs(obstacle_scan.angle_min - visibility_scan.angle_min) <
               1e-6 &&
           std::abs(obstacle_scan.angle_increment -
                    visibility_scan.angle_increment) < 1e-6;
  }

  void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
    if (scan == nullptr || scan->header.stamp.isZero() ||
        scan->ranges.empty()) {
      return;
    }
    tf2::Transform target_from_scan;
    if (!transformAtStamp(*scan, &target_from_scan)) return;

    const tf2::Vector3 origin3 =
        target_from_scan * tf2::Vector3(0.0, 0.0, 0.0);
    const Point2d origin{origin3.x(), origin3.y()};
    std::vector<Point2d> obstacle_endpoints;
    obstacle_endpoints.reserve(scan->ranges.size());
    for (std::size_t index = 0; index < scan->ranges.size(); ++index) {
      const double range = scan->ranges[index];
      // pointcloud_to_laserscan 对没有 0.13~0.80 m 合格点的角度输出
      // +inf。这里严格忽略所有非有限值，不据此写入白色自由格。
      if (!validRange(*scan, range)) continue;
      const double angle = scan->angle_min +
                           static_cast<double>(index) * scan->angle_increment;
      const tf2::Vector3 endpoint3 = target_from_scan * tf2::Vector3(
          range * std::cos(angle), range * std::sin(angle), 0.0);
      obstacle_endpoints.push_back({endpoint3.x(), endpoint3.y()});
    }

    std::vector<Point2d> free_endpoints;
    const sensor_msgs::LaserScan::ConstPtr visibility_scan =
        latest_visibility_scan_;
    if (visibility_scan != nullptr &&
        std::abs((scan->header.stamp - visibility_scan->header.stamp).toSec()) <=
            visibility_max_age_ &&
        scansCompatible(*scan, *visibility_scan)) {
      tf2::Transform target_from_visibility;
      if (transformAtStamp(*visibility_scan, &target_from_visibility)) {
        free_endpoints.reserve(visibility_scan->ranges.size());
        for (std::size_t index = 0;
             index < visibility_scan->ranges.size(); ++index) {
          const double visibility_range = visibility_scan->ranges[index];
          if (!validRange(*visibility_scan, visibility_range)) continue;

          // 近地面回波只证明射线沿途可见，不将末端写成障碍。
          // 若同角度已有 0.13~0.80 m 障碍，自由射线必须在障碍前
          // 截断，避免二维投影把墙后地面误用于穿墙清除。
          double free_range = visibility_range;
          if (index < scan->ranges.size() &&
              validRange(*scan, scan->ranges[index])) {
            free_range = std::min(free_range,
                                  static_cast<double>(scan->ranges[index]));
          }
          const double angle = visibility_scan->angle_min +
                               static_cast<double>(index) *
                                   visibility_scan->angle_increment;
          const tf2::Vector3 endpoint3 =
              target_from_visibility *
              tf2::Vector3(free_range * std::cos(angle),
                           free_range * std::sin(angle), 0.0);
          free_endpoints.push_back({endpoint3.x(), endpoint3.y()});
        }
      }
    }

    grids_[active_floor_].update(origin, obstacle_endpoints, free_endpoints);
    maps_[active_floor_].header.stamp = scan->header.stamp;
    maps_[active_floor_].data = grids_[active_floor_].data();
    publishers_[active_floor_].publish(maps_[active_floor_]);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ScanOccupancyGridConfig config_;
  std::vector<ScanOccupancyGrid> grids_;
  std::vector<nav_msgs::OccupancyGrid> maps_;
  std::vector<ros::Publisher> publishers_;
  std::vector<std::string> output_topics_;
  std::vector<double> floor_z_map_;
  ros::Subscriber scan_subscriber_;
  ros::Subscriber visibility_subscriber_;
  sensor_msgs::LaserScan::ConstPtr latest_visibility_scan_;
  ros::Subscriber active_floor_subscriber_;
  std::string input_topic_;
  std::string visibility_input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  std::string active_floor_topic_;
  int floor_count_ = 3;
  std::size_t active_floor_ = 0;
  double visibility_max_age_ = 0.20;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "scan_occupancy_map");
  try {
    competition_slam::ScanOccupancyMapNode node;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("二维激光栅格启动失败：%s", exception.what());
    return 1;
  }
  return 0;
}
