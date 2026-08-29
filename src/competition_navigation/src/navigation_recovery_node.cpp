#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/String.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <string>

namespace competition_navigation {

// 只负责恢复“异常静止”的导航状态，不直接给机器人注入运动指令。
// 这样恢复过程仍然经过 SCAN 的碰撞检查和 junior_ctrl 安全链路。
class NavigationRecovery {
 public:
  NavigationRecovery()
      : private_node_handle_("~"), tf_listener_(tf_buffer_) {
    private_node_handle_.param<std::string>(
        "odometry_topic", odometry_topic_, "/competition_slam/truth/odometry");
    private_node_handle_.param<std::string>(
        "goal_topic", goal_topic_, "/move_base_simple/goal");
    private_node_handle_.param<std::string>(
        "force_replan_topic", force_replan_topic_, "/planning/force_replan");
    private_node_handle_.param<std::string>(
        "goal_reissue_topic", goal_reissue_topic_,
        "/competition_exploration/reissue_goal");
    private_node_handle_.param<std::string>(
        "reset_topic", reset_topic_, "/planning/reset");
    private_node_handle_.param<std::string>(
        "trajectory_reset_topic", trajectory_reset_topic_,
        "/planning/reset_trajectory");
    private_node_handle_.param<std::string>(
        "planning_status_topic", planning_status_topic_, "/planning/status");
    private_node_handle_.param<std::string>(
        "heading_alignment_active_topic", heading_alignment_active_topic_,
        "/planning/heading_alignment_active");
    private_node_handle_.param<std::string>(
        "cancel_goal_topic", cancel_goal_topic_,
        "/competition_navigation/cancel_goal");
    private_node_handle_.param<std::string>(
        "map_refill_cloud_topic", map_refill_cloud_topic_,
        "/competition_navigation/scan/cloud");
    private_node_handle_.param<std::string>(
        "region_map_topic", region_map_topic_,
        "/competition_exploration/region_map");
    private_node_handle_.param<std::string>(
        "excluded_regions_topic", excluded_regions_topic_,
        "/competition_exploration/excluded_regions");
    private_node_handle_.param<std::string>("global_frame", global_frame_, "map");
    private_node_handle_.param<std::string>("base_frame", base_frame_, "base");
    private_node_handle_.param("stop_speed_threshold", stop_speed_threshold_, 0.02);
    private_node_handle_.param("progress_window", progress_window_, 3.0);
    private_node_handle_.param("minimum_goal_distance", minimum_goal_distance_, 0.25);
    private_node_handle_.param("progress_reset_distance", progress_reset_distance_, 0.05);
    private_node_handle_.param("planning_failure_window", planning_failure_window_, 2.0);
    private_node_handle_.param("planning_failure_limit", planning_failure_limit_, 5);
    private_node_handle_.param("valid_trajectory_timeout", valid_trajectory_timeout_, 1.5);
    private_node_handle_.param("heading_alignment_grace_period",
                               heading_alignment_grace_period_, 7.0);
    private_node_handle_.param("recovery_interval", recovery_interval_, 1.5);
    private_node_handle_.param("max_recoveries", max_recoveries_, 3);
    private_node_handle_.param("cooldown_after_exhaustion", cooldown_after_exhaustion_, 10.0);
    private_node_handle_.param("map_refill_minimum_frames",
                               map_refill_minimum_frames_, 5);
    private_node_handle_.param("map_refill_minimum_delay",
                               map_refill_minimum_delay_, 0.8);
    private_node_handle_.param("map_refill_maximum_wait",
                               map_refill_maximum_wait_, 2.0);

    odometry_subscriber_ = node_handle_.subscribe(
        odometry_topic_, 20, &NavigationRecovery::odometryCallback, this,
        ros::TransportHints().tcpNoDelay());
    goal_subscriber_ = node_handle_.subscribe(
        goal_topic_, 2, &NavigationRecovery::goalCallback, this);
    cancel_goal_subscriber_ = node_handle_.subscribe(
        cancel_goal_topic_, 2, &NavigationRecovery::cancelGoalCallback, this);
    planning_status_subscriber_ = node_handle_.subscribe(
        planning_status_topic_, 20,
        &NavigationRecovery::planningStatusCallback, this);
    heading_alignment_active_subscriber_ = node_handle_.subscribe(
        heading_alignment_active_topic_, 2,
        &NavigationRecovery::headingAlignmentActiveCallback, this);
    refill_cloud_subscriber_ = node_handle_.subscribe(
        map_refill_cloud_topic_, 10,
        &NavigationRecovery::refillCloudCallback, this,
        ros::TransportHints().tcpNoDelay());
    region_map_subscriber_ = node_handle_.subscribe(
        region_map_topic_, 1, &NavigationRecovery::regionMapCallback, this);
    excluded_regions_subscriber_ = node_handle_.subscribe(
        excluded_regions_topic_, 2,
        &NavigationRecovery::excludedRegionsCallback, this);
    force_replan_publisher_ =
        node_handle_.advertise<std_msgs::Empty>(force_replan_topic_, 2);
    goal_reissue_publisher_ =
        node_handle_.advertise<std_msgs::Empty>(goal_reissue_topic_, 2);
    reset_publisher_ = node_handle_.advertise<std_msgs::Empty>(reset_topic_, 2);
    trajectory_reset_publisher_ =
        node_handle_.advertise<std_msgs::Empty>(trajectory_reset_topic_, 2);
    timer_ = node_handle_.createTimer(ros::Duration(0.10),
                                      &NavigationRecovery::timerCallback, this);

    ROS_INFO("导航分级恢复已启动：%.1fs 位移不足 %.2fm、目标距离 > %.2fm，最多 %d 级。",
             progress_window_, progress_reset_distance_,
             minimum_goal_distance_, max_recoveries_);
  }

 private:
  static double planarDistance(const geometry_msgs::Point& a,
                               const geometry_msgs::Point& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

  int regionAt(const geometry_msgs::Point& point) const {
    if (!region_map_ || region_map_->info.resolution <= 0.0) return -1;
    const double dx = point.x - region_map_->info.origin.position.x;
    const double dy = point.y - region_map_->info.origin.position.y;
    const int x = static_cast<int>(std::floor(dx / region_map_->info.resolution));
    const int y = static_cast<int>(std::floor(dy / region_map_->info.resolution));
    if (x < 0 || y < 0 || x >= static_cast<int>(region_map_->info.width) ||
        y >= static_cast<int>(region_map_->info.height))
      return -1;
    const std::size_t index = static_cast<std::size_t>(y) *
                                  region_map_->info.width +
                              static_cast<std::size_t>(x);
    return region_map_->data[index] > 0 ? region_map_->data[index] : -1;
  }

  bool goalTargetsExcludedRegion() const {
    if (!have_goal_ || goal_.header.frame_id != global_frame_) return false;
    const int region = regionAt(goal_.pose.position);
    return region > 0 && excluded_regions_.count(region) != 0;
  }

  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& message) {
    if (!message) return;
    // An empty-frame goal is an explicit cancellation from the goal source.
    if (message->header.frame_id.empty()) {
      clearGoalState();
      return;
    }
    goal_ = *message;
    have_goal_ = true;
    if (goalTargetsExcludedRegion()) {
      ROS_WARN("导航恢复器拒绝缓存已完成区域的目标，不会对它执行恢复。");
      clearGoalState();
      return;
    }
    recovery_count_ = 0;
    goal_completed_ = false;
    resetProgressWindow();
    consecutive_planning_failures_ = 0;
    last_planning_failure_time_ = ros::Time();
    last_recovery_time_ = ros::Time();
    exhausted_until_ = ros::Time();
    pending_goal_republish_ = false;
  }

  void clearGoalState() {
    have_goal_ = false;
    goal_completed_ = false;
    pending_goal_republish_ = false;
    recovery_count_ = 0;
    consecutive_planning_failures_ = 0;
    cloud_frames_since_reset_ = 0;
    last_planning_failure_time_ = ros::Time();
    last_recovery_time_ = ros::Time();
    exhausted_until_ = ros::Time();
    full_reset_time_ = ros::Time();
    resetProgressWindow();
  }

  void cancelGoalCallback(const std_msgs::Empty::ConstPtr&) {
    clearGoalState();
    ROS_WARN("导航恢复器已丢弃取消目标，不会再次自动重发。");
  }

  void regionMapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message) {
    if (message == nullptr) return;
    region_map_ = message;
    if (goalTargetsExcludedRegion()) clearGoalState();
  }

  void excludedRegionsCallback(
      const std_msgs::Int32MultiArray::ConstPtr& message) {
    if (message == nullptr) return;
    excluded_regions_.clear();
    excluded_regions_.insert(message->data.begin(), message->data.end());
    if (goalTargetsExcludedRegion()) {
      ROS_WARN("当前恢复目标所属区域已完成，清除恢复缓存。 ");
      clearGoalState();
    }
  }

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    if (!message) return;
    latest_odometry_ = *message;
    have_odometry_ = true;
  }

  void planningStatusCallback(const std_msgs::String::ConstPtr& message) {
    if (!message) return;
    const ros::Time now = ros::Time::now();
    last_planning_status_ = message->data;
    if (message->data == "VALID_TRAJECTORY" ||
        message->data == "GLOBAL_PATH_FALLBACK") {
      last_valid_trajectory_time_ = now;
      consecutive_planning_failures_ = 0;
    } else if (message->data == "LOCAL_MAP_RESET" && have_goal_ &&
               !goal_completed_) {
      // The planner no longer owns a target after a full reset.  Arm the
      // refill/reissue handshake even when another component initiated it.
      full_reset_time_ = now;
      cloud_frames_since_reset_ = 0;
      pending_goal_republish_ = true;
    } else if (message->data == "LOCAL_PLAN_FAILED") {
      if (last_planning_failure_time_.isZero() ||
          now < last_planning_failure_time_ ||
          (now - last_planning_failure_time_).toSec() >
              planning_failure_window_) {
        consecutive_planning_failures_ = 0;
      }
      ++consecutive_planning_failures_;
      last_planning_failure_time_ = now;
    } else if (message->data == "GOAL_REACHED") {
      goal_completed_ = true;
      resetProgressWindow();
    }
  }

  void headingAlignmentActiveCallback(
      const std_msgs::Bool::ConstPtr& message) {
    if (!message) return;
    const ros::Time now = ros::Time::now();
    if (message->data && !heading_alignment_active_) {
      heading_alignment_start_time_ = now;
      heading_alignment_active_ = true;
      recovery_count_ = 0;
      resetProgressWindow();
      return;
    }
    if (!message->data && heading_alignment_active_) {
      heading_alignment_active_ = false;
      heading_alignment_start_time_ = ros::Time();
      recovery_count_ = 0;
      resetProgressWindow();
    }
  }

  void refillCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!message || !pending_goal_republish_) return;
    if (!full_reset_time_.isZero() && message->header.stamp >= full_reset_time_)
      ++cloud_frames_since_reset_;
  }

  void resetProgressWindow() {
    have_progress_anchor_ = false;
    progress_anchor_time_ = ros::Time();
    progress_anchor_goal_distance_ =
        std::numeric_limits<double>::infinity();
  }

  void setProgressAnchor(const geometry_msgs::PoseStamped& pose,
                         double goal_distance, const ros::Time& now) {
    progress_anchor_position_ = pose.pose.position;
    progress_anchor_goal_distance_ = goal_distance;
    progress_anchor_time_ = now;
    have_progress_anchor_ = true;
  }

  void republishGoalAfterMapRefill(const ros::Time& now) {
    if (!pending_goal_republish_ || !have_goal_) return;
    if (goalTargetsExcludedRegion()) {
      clearGoalState();
      return;
    }
    const double elapsed = (now - full_reset_time_).toSec();
    const bool delay_ready = elapsed >= map_refill_minimum_delay_;
    const bool cloud_ready =
        cloud_frames_since_reset_ >= map_refill_minimum_frames_;
    const bool maximum_wait_reached = elapsed >= map_refill_maximum_wait_;
    if (!delay_ready || (!cloud_ready && !maximum_wait_reached)) return;

    // A full SCAN reset deliberately clears have_target_.  A force-replan
    // request is therefore ignored here.  Ask the single goal dispatcher to
    // reissue its accepted goal after the local map has been refilled.
    goal_reissue_publisher_.publish(std_msgs::Empty());
    pending_goal_republish_ = false;
    ROS_WARN("SCAN局部地图已重新填充 %d 帧，请求仲裁器重发当前已接受目标。",
             cloud_frames_since_reset_);
  }

  bool currentBaseInGlobal(geometry_msgs::PoseStamped* pose) const {
    if (!pose) return false;
    try {
      const geometry_msgs::TransformStamped transform = tf_buffer_.lookupTransform(
          global_frame_, base_frame_, ros::Time(0), ros::Duration(0.05));
      pose->header = transform.header;
      pose->header.frame_id = global_frame_;
      pose->pose.position.x = transform.transform.translation.x;
      pose->pose.position.y = transform.transform.translation.y;
      pose->pose.position.z = transform.transform.translation.z;
      pose->pose.orientation = transform.transform.rotation;
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  bool goalInGlobal(geometry_msgs::PoseStamped* global_goal) const {
    if (!global_goal || !have_goal_) return false;
    *global_goal = goal_;
    if (global_goal->header.frame_id.empty() ||
        global_goal->header.frame_id == global_frame_) {
      global_goal->header.frame_id = global_frame_;
      return true;
    }
    try {
      *global_goal = tf_buffer_.transform(
          goal_, global_frame_, ros::Duration(0.05));
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void timerCallback(const ros::TimerEvent&) {
    if (!have_goal_ || !have_odometry_) return;

    const ros::Time now = ros::Time::now();
    republishGoalAfterMapRefill(now);
    if (pending_goal_republish_ || goal_completed_) return;

    geometry_msgs::PoseStamped current_pose;
    geometry_msgs::PoseStamped global_goal;
    if (!currentBaseInGlobal(&current_pose) || !goalInGlobal(&global_goal)) return;

    const double goal_distance =
        planarDistance(current_pose.pose.position, global_goal.pose.position);
    if (!std::isfinite(goal_distance) || goal_distance <= minimum_goal_distance_) {
      // 到达目标或目标很近时，绝不触发恢复。
      recovery_count_ = 0;
      resetProgressWindow();
      return;
    }

    // Intentional in-place alignment produces no XY progress and can take
    // more than the ordinary 3 s stall window for a near-180-degree turn.
    // Do not let the generic recovery node reset a healthy alignment.  Keep
    // the grace bounded so a stale latched alignment still falls back to the
    // existing tiered recovery sequence.
    if (heading_alignment_active_) {
      if (heading_alignment_start_time_.isZero() ||
          now < heading_alignment_start_time_)
        heading_alignment_start_time_ = now;
      const double alignment_age =
          (now - heading_alignment_start_time_).toSec();
      if (alignment_age >= 0.0 &&
          alignment_age <= heading_alignment_grace_period_) {
        setProgressAnchor(current_pose, goal_distance, now);
        recovery_count_ = 0;
        return;
      }
    }

    if (!have_progress_anchor_) {
      setProgressAnchor(current_pose, goal_distance, now);
      return;
    }

    const double displacement = planarDistance(
        current_pose.pose.position, progress_anchor_position_);
    const double goal_progress =
        progress_anchor_goal_distance_ - goal_distance;
    if (displacement >= progress_reset_distance_ ||
        goal_progress >= progress_reset_distance_) {
      setProgressAnchor(current_pose, goal_distance, now);
      recovery_count_ = 0;
      exhausted_until_ = ros::Time();
      return;
    }

    const double linear_speed = std::hypot(latest_odometry_.twist.twist.linear.x,
                                           latest_odometry_.twist.twist.linear.y);
    const double no_progress_time =
        (now - progress_anchor_time_).toSec();
    const bool stalled = no_progress_time >= progress_window_;
    const bool valid_trajectory_stale =
        last_valid_trajectory_time_.isZero() ||
        now < last_valid_trajectory_time_ ||
        (now - last_valid_trajectory_time_).toSec() >=
            valid_trajectory_timeout_;
    const bool planning_failure_storm =
        consecutive_planning_failures_ >= planning_failure_limit_ &&
        valid_trajectory_stale && linear_speed < stop_speed_threshold_;

    if (!stalled && !planning_failure_storm) return;
    if (!exhausted_until_.isZero() && now < exhausted_until_) return;
    if (!exhausted_until_.isZero() && now >= exhausted_until_) {
      exhausted_until_ = ros::Time();
      recovery_count_ = 0;
    }
    if (!last_recovery_time_.isZero() &&
        (now - last_recovery_time_).toSec() < recovery_interval_) return;

    ++recovery_count_;
    last_recovery_time_ = now;
    setProgressAnchor(current_pose, goal_distance, now);

    if (recovery_count_ == 1) {
      std_msgs::Empty request;
      force_replan_publisher_.publish(request);
      ROS_WARN("机器人距目标 %.2fm，%.1fs 内实际位移仅 %.3fm：第1级真值重规划。",
               goal_distance, no_progress_time, displacement);
      return;
    }

    if (recovery_count_ == 2) {
      // Stop the stale controller trajectory and discard optimizer/A* state,
      // but preserve the observed local occupancy and current target.
      std_msgs::Empty reset;
      trajectory_reset_publisher_.publish(reset);
      ROS_WARN("SCAN仍无进展：第2级重置轨迹、A*和B-spline状态，保留局部地图与目标。");
      return;
    }

    if (recovery_count_ >= max_recoveries_) {
      // A stale local occupancy is the last recoverable cause.  Keep the A1
      // stopped while the grid is rebuilt, then republish the same goal.
      std_msgs::Empty reset;
      reset_publisher_.publish(reset);
      full_reset_time_ = now;
      cloud_frames_since_reset_ = 0;
      pending_goal_republish_ = true;
      exhausted_until_ = now + ros::Duration(cooldown_after_exhaustion_);
      consecutive_planning_failures_ = 0;
      ROS_ERROR("SCAN连续恢复失败：第3级重建局部地图；地图重新填充后自动重发当前目标。");
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  ros::Subscriber odometry_subscriber_;
  ros::Subscriber goal_subscriber_;
  ros::Subscriber cancel_goal_subscriber_;
  ros::Subscriber planning_status_subscriber_;
  ros::Subscriber heading_alignment_active_subscriber_;
  ros::Subscriber refill_cloud_subscriber_;
  ros::Subscriber region_map_subscriber_;
  ros::Subscriber excluded_regions_subscriber_;
  ros::Publisher force_replan_publisher_;
  ros::Publisher goal_reissue_publisher_;
  ros::Publisher reset_publisher_;
  ros::Publisher trajectory_reset_publisher_;
  ros::Timer timer_;

  std::string odometry_topic_;
  std::string goal_topic_;
  std::string force_replan_topic_;
  std::string goal_reissue_topic_;
  std::string reset_topic_;
  std::string trajectory_reset_topic_;
  std::string planning_status_topic_;
  std::string heading_alignment_active_topic_;
  std::string cancel_goal_topic_;
  std::string map_refill_cloud_topic_;
  std::string region_map_topic_;
  std::string excluded_regions_topic_;
  std::string global_frame_;
  std::string base_frame_;
  nav_msgs::Odometry latest_odometry_;
  geometry_msgs::PoseStamped goal_;
  nav_msgs::OccupancyGrid::ConstPtr region_map_;
  std::set<int> excluded_regions_;
  bool have_odometry_{false};
  bool have_goal_{false};
  bool goal_completed_{false};
  bool have_progress_anchor_{false};
  bool pending_goal_republish_{false};
  bool heading_alignment_active_{false};
  int recovery_count_{0};
  int consecutive_planning_failures_{0};
  int cloud_frames_since_reset_{0};
  geometry_msgs::Point progress_anchor_position_;
  double progress_anchor_goal_distance_{
      std::numeric_limits<double>::infinity()};
  std::string last_planning_status_;
  ros::Time progress_anchor_time_;
  ros::Time last_recovery_time_;
  ros::Time exhausted_until_;
  ros::Time last_valid_trajectory_time_;
  ros::Time last_planning_failure_time_;
  ros::Time full_reset_time_;
  ros::Time heading_alignment_start_time_;
  double stop_speed_threshold_{0.02};
  double progress_window_{3.0};
  double minimum_goal_distance_{0.25};
  double progress_reset_distance_{0.05};
  double planning_failure_window_{2.0};
  double valid_trajectory_timeout_{1.5};
  double heading_alignment_grace_period_{7.0};
  double recovery_interval_{1.5};
  double map_refill_minimum_delay_{0.8};
  double map_refill_maximum_wait_{2.0};
  int planning_failure_limit_{5};
  int map_refill_minimum_frames_{5};
  int max_recoveries_{3};
  double cooldown_after_exhaustion_{10.0};
};

}  // namespace competition_navigation

int main(int argc, char** argv) {
  ros::init(argc, argv, "navigation_recovery");
  competition_navigation::NavigationRecovery recovery;
  ros::spin();
  return 0;
}
