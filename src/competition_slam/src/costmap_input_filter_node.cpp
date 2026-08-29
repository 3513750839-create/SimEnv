#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>

#include <cstdint>
#include <vector>

namespace competition_slam {

class CostmapInputFilter {
 public:
  CostmapInputFilter()
      : private_node_handle_("~") {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_, "/competition_slam/global_height_map");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_,
        "/competition_slam/global_costmap_map");
    private_node_handle_.param("neighbor_radius_cells", neighbor_radius_cells_,
                               1);
    if (neighbor_radius_cells_ < 1) neighbor_radius_cells_ = 1;

    publisher_ = node_handle_.advertise<nav_msgs::OccupancyGrid>(
        output_topic_, 1, true);
    subscriber_ = node_handle_.subscribe(
        input_topic_, 1, &CostmapInputFilter::mapCallback, this);
    ROS_INFO("全局代价地图孤立黑格过滤已启动：输入=%s，输出=%s，邻域半径=%d。",
             input_topic_.c_str(), output_topic_.c_str(),
             neighbor_radius_cells_);
  }

 private:
  bool occupied(const nav_msgs::OccupancyGrid& map, const int column,
                const int row) const {
    if (column < 0 || row < 0 ||
        column >= static_cast<int>(map.info.width) ||
        row >= static_cast<int>(map.info.height)) {
      return false;
    }
    const std::size_t index =
        static_cast<std::size_t>(row) * map.info.width +
        static_cast<std::size_t>(column);
    return index < map.data.size() && map.data[index] >= 100;
  }

  bool hasOccupiedNeighbor(const nav_msgs::OccupancyGrid& map,
                           const int column, const int row) const {
    for (int dy = -neighbor_radius_cells_; dy <= neighbor_radius_cells_; ++dy) {
      for (int dx = -neighbor_radius_cells_; dx <= neighbor_radius_cells_;
           ++dx) {
        if (dx == 0 && dy == 0) continue;
        if (occupied(map, column + dx, row + dy)) return true;
      }
    }
    return false;
  }

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message) {
    if (message == nullptr || message->info.width == 0 ||
        message->info.height == 0 ||
        message->data.size() !=
            static_cast<std::size_t>(message->info.width) *
                message->info.height) {
      return;
    }

    nav_msgs::OccupancyGrid filtered = *message;
    for (int row = 0; row < static_cast<int>(message->info.height); ++row) {
      for (int column = 0;
           column < static_cast<int>(message->info.width); ++column) {
        const std::size_t index =
            static_cast<std::size_t>(row) * message->info.width +
            static_cast<std::size_t>(column);
        if (message->data[index] >= 100 &&
            !hasOccupiedNeighbor(*message, column, row)) {
          // 只隐藏孤立黑格，不把它标成自由区域，避免产生错误白色射线。
          // 未知值不会进入 InflationLayer，因此不会膨胀。
          filtered.data[index] = -1;
        }
      }
    }
    publisher_.publish(filtered);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Publisher publisher_;
  ros::Subscriber subscriber_;
  std::string input_topic_;
  std::string output_topic_;
  int neighbor_radius_cells_ = 1;
};

}  // namespace competition_slam

int main(int argc, char** argv) {
  ros::init(argc, argv, "costmap_input_filter");
  competition_slam::CostmapInputFilter node;
  ros::spin();
  return 0;
}
