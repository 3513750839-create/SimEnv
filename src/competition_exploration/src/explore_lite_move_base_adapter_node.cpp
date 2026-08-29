#include <actionlib/server/simple_action_server.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>

#include <string>

namespace competition_exploration {

// explore_lite is intentionally kept unmodified.  It requires the standard
// move_base action API, while the SimEnv navigation stack consumes a
// PoseStamped goal and reports completion through /planning/status.  This
// adapter is the only compatibility layer between those two APIs.
class ExploreLiteMoveBaseAdapter {
 public:
  ExploreLiteMoveBaseAdapter()
      : private_node_handle_("~"),
        action_server_(node_handle_, actionName(), false) {
    private_node_handle_.param<std::string>(
        "goal_topic", goal_topic_, "/move_base_simple/goal");
    private_node_handle_.param<std::string>(
        "cancel_topic", cancel_topic_, "/competition_navigation/cancel_goal");
    private_node_handle_.param<std::string>(
        "planning_status_topic", planning_status_topic_, "/planning/status");
    private_node_handle_.param<std::string>(
        "global_planner_status_topic", global_planner_status_topic_,
        "/competition_navigation/cost_aware_astar_status");
    private_node_handle_.param(
        "abort_on_global_plan_failure", abort_on_global_plan_failure_, true);

    goal_publisher_ = node_handle_.advertise<geometry_msgs::PoseStamped>(
        goal_topic_, 1, false);
    cancel_publisher_ =
        node_handle_.advertise<std_msgs::Empty>(cancel_topic_, 1, false);
    planning_status_subscriber_ = node_handle_.subscribe(
        planning_status_topic_, 10,
        &ExploreLiteMoveBaseAdapter::planningStatusCallback, this);
    global_planner_status_subscriber_ = node_handle_.subscribe(
        global_planner_status_topic_, 10,
        &ExploreLiteMoveBaseAdapter::globalPlannerStatusCallback, this);

    action_server_.registerGoalCallback(
        [this]() { acceptGoal(); });
    action_server_.registerPreemptCallback(
        [this]() { preemptGoal(); });
    action_server_.start();

    ROS_INFO(
        "explore_lite move_base adapter ready: action=%s goal=%s status=%s",
        actionName().c_str(), goal_topic_.c_str(),
        planning_status_topic_.c_str());
  }

 private:
  std::string actionName() const {
    std::string name;
    private_node_handle_.param<std::string>("action_name", name, "move_base");
    return name;
  }

  void acceptGoal() {
    const auto goal = action_server_.acceptNewGoal();
    if (goal == nullptr) return;

    active_goal_ = goal->target_pose;
    if (active_goal_.header.frame_id.empty())
      active_goal_.header.frame_id = "map";
    active_goal_.header.stamp = ros::Time::now();
    if (active_goal_.pose.orientation.x == 0.0 &&
        active_goal_.pose.orientation.y == 0.0 &&
        active_goal_.pose.orientation.z == 0.0 &&
        active_goal_.pose.orientation.w == 0.0) {
      active_goal_.pose.orientation.w = 1.0;
    }
    goal_publisher_.publish(active_goal_);
    ROS_INFO("explore_lite goal forwarded to SCAN navigation: (%.2f, %.2f) %s",
             active_goal_.pose.position.x, active_goal_.pose.position.y,
             active_goal_.header.frame_id.c_str());
  }

  void preemptGoal() {
    if (!action_server_.isActive()) return;
    cancelNavigation();
    move_base_msgs::MoveBaseResult result;
    action_server_.setPreempted(
        result, "explore_lite canceled the frontier goal");
  }

  void planningStatusCallback(const std_msgs::String::ConstPtr& message) {
    if (message == nullptr || !action_server_.isActive()) return;
    if (message->data != "GOAL_REACHED") return;

    move_base_msgs::MoveBaseResult result;
    action_server_.setSucceeded(
        result, "SCAN reached the planar frontier goal");
  }

  void globalPlannerStatusCallback(const std_msgs::String::ConstPtr& message) {
    if (message == nullptr || !action_server_.isActive() ||
        !abort_on_global_plan_failure_) {
      return;
    }
    if (message->data.find("无可行路径") == std::string::npos) return;

    cancelNavigation();
    move_base_msgs::MoveBaseResult result;
    action_server_.setAborted(result, "global planner found no path to frontier");
    ROS_WARN("explore_lite frontier rejected: global planner found no path");
  }

  void cancelNavigation() {
    cancel_publisher_.publish(std_msgs::Empty());
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  actionlib::SimpleActionServer<move_base_msgs::MoveBaseAction> action_server_;
  ros::Publisher goal_publisher_;
  ros::Publisher cancel_publisher_;
  ros::Subscriber planning_status_subscriber_;
  ros::Subscriber global_planner_status_subscriber_;
  geometry_msgs::PoseStamped active_goal_;
  std::string goal_topic_;
  std::string cancel_topic_;
  std::string planning_status_topic_;
  std::string global_planner_status_topic_;
  bool abort_on_global_plan_failure_ = true;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "explore_lite_move_base_adapter");
  competition_exploration::ExploreLiteMoveBaseAdapter adapter;
  ros::spin();
  return 0;
}
