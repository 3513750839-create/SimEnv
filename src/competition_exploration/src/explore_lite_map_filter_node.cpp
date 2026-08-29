#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace competition_exploration {

// The generated global costmap also contains the birth platform and visible
// exterior ground.  Upstream explore_lite has no exploration-boundary
// parameter, so without a map-side ROI it prefers the enormous outdoor
// frontier.  Marking cells outside the known building footprint occupied
// changes only the input domain; explore_lite's frontier search and ranking
// remain untouched for a fair baseline.
class ExploreLiteMapFilter {
 public:
  ExploreLiteMapFilter() : private_node_handle_("~") {
    private_node_handle_.param<std::string>(
        "input_topic", input_topic_, "/global_costmap/costmap/costmap");
    private_node_handle_.param<std::string>(
        "output_topic", output_topic_,
        "/competition_exploration/explore_lite_costmap");
    private_node_handle_.param("minimum_x", minimum_x_, -9.50);
    private_node_handle_.param("maximum_x", maximum_x_, 9.50);
    private_node_handle_.param("minimum_y", minimum_y_, 0.0);
    private_node_handle_.param("maximum_y", maximum_y_, 35.91);
    private_node_handle_.param("birth_minimum_y", birth_minimum_y_, -3.50);
    private_node_handle_.param("birth_half_width", birth_half_width_, 2.0);
    private_node_handle_.param("outside_value", outside_value_, 100);
    outside_value_ = std::max(-1, std::min(100, outside_value_));

    map_publisher_ =
        node_handle_.advertise<nav_msgs::OccupancyGrid>(output_topic_, 1, true);
    map_subscriber_ = node_handle_.subscribe(
        input_topic_, 1, &ExploreLiteMapFilter::mapCallback, this);
    ROS_INFO(
        "explore_lite ROI map filter: %s -> %s, interior x=[%.2f, %.2f], "
        "y=[%.2f, %.2f], birth y>=%.2f |x|<=%.2f",
        input_topic_.c_str(), output_topic_.c_str(), minimum_x_, maximum_x_,
        minimum_y_, maximum_y_, birth_minimum_y_, birth_half_width_);
  }

 private:
  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message) {
    if (message == nullptr || message->info.resolution <= 0.0 ||
        message->data.size() !=
            static_cast<std::size_t>(message->info.width) *
                message->info.height) {
      return;
    }

    nav_msgs::OccupancyGrid filtered = *message;
    filtered.header.stamp = ros::Time::now();
    const double yaw = tf2::getYaw(message->info.origin.orientation);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double resolution = message->info.resolution;
    std::size_t removed = 0;
    for (unsigned int y = 0; y < message->info.height; ++y) {
      for (unsigned int x = 0; x < message->info.width; ++x) {
        const double local_x = (static_cast<double>(x) + 0.5) * resolution;
        const double local_y = (static_cast<double>(y) + 0.5) * resolution;
        const double world_x = message->info.origin.position.x +
                               c * local_x - s * local_y;
        const double world_y = message->info.origin.position.y +
                               s * local_x + c * local_y;
        const bool in_interior =
            world_x >= minimum_x_ && world_x <= maximum_x_ &&
            world_y >= minimum_y_ && world_y <= maximum_y_;
        const bool in_birth_corridor =
            std::abs(world_x) <= birth_half_width_ &&
            world_y >= birth_minimum_y_ && world_y < minimum_y_;
        if (in_interior || in_birth_corridor) {
          continue;
        }
        filtered.data[static_cast<std::size_t>(y) * message->info.width + x] =
            static_cast<int8_t>(outside_value_);
        ++removed;
      }
    }
    map_publisher_.publish(filtered);
    ROS_DEBUG_THROTTLE(5.0, "explore_lite ROI masked %zu cells", removed);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber map_subscriber_;
  ros::Publisher map_publisher_;
  std::string input_topic_;
  std::string output_topic_;
  double minimum_x_ = -9.50;
  double maximum_x_ = 9.50;
  double minimum_y_ = 0.0;
  double maximum_y_ = 35.91;
  double birth_minimum_y_ = -3.50;
  double birth_half_width_ = 2.0;
  int outside_value_ = 100;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "explore_lite_map_filter");
  competition_exploration::ExploreLiteMapFilter filter;
  ros::spin();
  return 0;
}
