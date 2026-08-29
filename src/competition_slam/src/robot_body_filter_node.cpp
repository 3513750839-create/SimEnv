#include <filters/filter_chain.hpp>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <memory>
#include <stdexcept>

// PointCloud2 过滤节点的唯一职责是调用 robot_body_filter 的 URDF
// contains test。输入点云已经由 gazebo_truth_pose_mapping_node 校正到
// odom，因此这里不再做任何位姿重算，也不启用 shadow test。
class RobotBodyFilterNode {
 public:
  RobotBodyFilterNode()
      : private_node_handle_("~"),
        // 这里必须使用 C++ 类型名（双冒号），与 robot_body_filter 的
        // plugin XML 中的 base_class_type 完全一致。
        filter_chain_("sensor_msgs::PointCloud2") {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_,
        "/competition_slam/fastlio/filtered_cloud");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_,
        "/competition_slam/fastlio/self_filtered_cloud");
    private_node_handle_.param<int>("queue_size", queue_size_, 2);
    if (queue_size_ < 1) queue_size_ = 1;

    // filter_chain 参数由 launch 文件放在 robot_body_filter/filter_chain
    // 下；插件本身从 robot_description 读取 A1 的 URDF 碰撞模型。
    if (!filter_chain_.configure("filter_chain", private_node_handle_)) {
      ROS_FATAL("URDF 自身点云过滤器配置失败，请检查 robot_description、TF 和 filter_chain 参数。 ");
      throw std::runtime_error("robot_body_filter configuration failed");
    }

    publisher_ = node_handle_.advertise<sensor_msgs::PointCloud2>(
        output_topic_, queue_size_, false);
    subscriber_ = node_handle_.subscribe(
        input_topic_, queue_size_, &RobotBodyFilterNode::cloudCallback, this);
    ROS_INFO("URDF 自身点云过滤已启动：%s -> %s（contains=true，shadow=false）",
             input_topic_.c_str(), output_topic_.c_str());
  }

 private:
  void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& input) {
    if (!input) return;
    sensor_msgs::PointCloud2 output;
    if (!filter_chain_.update(*input, output)) {
      ROS_WARN_THROTTLE(5.0, "robot_body_filter 处理当前点云失败，已跳过。 ");
      return;
    }
    // 插件保留原始时间戳和 frame_id；此处只作保险，避免某些过滤器
    // 生成的空 header 让下游高程图误用当前墙钟。
    output.header = input->header;
    publisher_.publish(output);

    // 运行时直接报告过滤前后数量，便于区分“模型没有命中”和“下游没
    // 收到点云”。PointCloud2 在 keep_clouds_organized=false 时 width
    // 就是有效点数。
    const ros::Time now = ros::Time::now();
    if (last_report_time_.isZero() ||
        now - last_report_time_ >= ros::Duration(5.0)) {
      const std::size_t input_points =
          static_cast<std::size_t>(input->width) * input->height;
      const std::size_t output_points =
          static_cast<std::size_t>(output.width) * output.height;
      ROS_INFO("URDF 自身点云过滤：输入=%zu，保留=%zu，删除=%zu，frame=%s",
               input_points, output_points,
               input_points > output_points ? input_points - output_points : 0U,
               input->header.frame_id.c_str());
      last_report_time_ = now;
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber subscriber_;
  ros::Publisher publisher_;
  filters::FilterChain<sensor_msgs::PointCloud2> filter_chain_;
  std::string input_topic_;
  std::string output_topic_;
  int queue_size_ = 2;
  ros::Time last_report_time_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "robot_body_filter");
  try {
    RobotBodyFilterNode node;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("URDF 自身点云过滤节点退出：%s", exception.what());
    return 1;
  }
  return 0;
}
