#include <geometry_msgs/PoseStamped.h>
#include <competition_exploration/ExplorationRegionState.h>
#include <competition_exploration/GoalProposal.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace competition_exploration {

class ExplorationGoalDispatcher {
 public:
  ExplorationGoalDispatcher()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    loadParameters();

    nbv_subscriber_ = node_handle_.subscribe(
        nbv_proposal_topic_, 2,
        &ExplorationGoalDispatcher::nbvProposalCallback, this);
    next_nbv_subscriber_ = node_handle_.subscribe(
        next_nbv_proposal_topic_, 2,
        &ExplorationGoalDispatcher::nextNbvProposalCallback, this);
    manual_subscriber_ = node_handle_.subscribe(
        manual_proposal_topic_, 2,
        &ExplorationGoalDispatcher::manualProposalCallback, this);
    recovery_subscriber_ = node_handle_.subscribe(
        recovery_proposal_topic_, 2,
        &ExplorationGoalDispatcher::recoveryProposalCallback, this);
    nbv_cancel_subscriber_ = node_handle_.subscribe(
        nbv_cancel_topic_, 2,
        &ExplorationGoalDispatcher::nbvCancelCallback, this);
    cancel_subscriber_ = node_handle_.subscribe(
        cancel_request_topic_, 2,
        &ExplorationGoalDispatcher::cancelCallback, this);
    reissue_subscriber_ = node_handle_.subscribe(
        reissue_request_topic_, 2,
        &ExplorationGoalDispatcher::reissueCallback, this);
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2, &ExplorationGoalDispatcher::floorCallback,
        this);
    region_state_subscriber_ = node_handle_.subscribe(
        region_state_topic_, 2,
        &ExplorationGoalDispatcher::regionStateCallback, this);
    navigation_pause_subscriber_ = node_handle_.subscribe(
        navigation_pause_topic_, 2,
        &ExplorationGoalDispatcher::navigationPauseCallback, this);
    cancel_ack_subscriber_ = node_handle_.subscribe(
        navigation_cancel_ack_topic_, 2,
        &ExplorationGoalDispatcher::cancelAckCallback, this);
    startup_ready_subscriber_ = node_handle_.subscribe(
        startup_ready_topic_, 1,
        &ExplorationGoalDispatcher::startupReadyCallback, this);
    startup_map_subscriber_ = node_handle_.subscribe(
        startup_map_topic_, 1,
        &ExplorationGoalDispatcher::startupMapCallback, this);
    precomputed_ready_subscriber_ = node_handle_.subscribe(
        precomputed_goal_ready_topic_, 2,
        &ExplorationGoalDispatcher::precomputedReadyCallback, this);
    frontier_observed_subscriber_ = node_handle_.subscribe(
        active_frontier_observed_topic_, 2,
        &ExplorationGoalDispatcher::frontierObservedCallback, this);
    precomputed_commit_result_subscriber_ = node_handle_.subscribe(
        precomputed_goal_commit_result_topic_, 2,
        &ExplorationGoalDispatcher::precomputedCommitResultCallback, this);

    // The final navigation goal is deliberately not latched. Restarting a
    // consumer must never resurrect a goal from an old task or floor.
    goal_publisher_ = node_handle_.advertise<geometry_msgs::PoseStamped>(
        final_goal_topic_, 1, false);
    navigation_cancel_publisher_ = node_handle_.advertise<std_msgs::Empty>(
        navigation_cancel_topic_, 1, false);
    owner_publisher_ = node_handle_.advertise<std_msgs::String>(
        owner_topic_, 1, true);
    status_publisher_ = node_handle_.advertise<std_msgs::String>(
        status_topic_, 1, true);
    precompute_goal_publisher_ =
        node_handle_.advertise<geometry_msgs::PoseStamped>(
            precompute_goal_topic_, 1, false);
    commit_precomputed_goal_publisher_ =
        node_handle_.advertise<std_msgs::Empty>(
            commit_precomputed_goal_topic_, 1, false);

    timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / update_rate_),
        &ExplorationGoalDispatcher::timerCallback, this);

    publishOwner("NONE");
    publishStatus("目标仲裁器已启动，等待NBV或手工目标提案");
    ROS_INFO("探索目标仲裁器：NBV=%s final=%s cancel=%s。",
             nbv_proposal_topic_.c_str(), final_goal_topic_.c_str(),
             navigation_cancel_topic_.c_str());
  }

 private:
  enum class Source : std::size_t {
    NBV = 0,
    RECOVERY = 1,
    MANUAL = 2,
  };

  enum class HandoverState {
    GOAL_EXECUTING,
    NEXT_GOAL_PRECOMPUTING,
    NEXT_GOAL_READY,
    ROUTE_STITCHING,
    GOAL_HANDOVER,
  };

  struct Proposal {
    geometry_msgs::PoseStamped goal;
    ros::Time received;
    std::uint64_t epoch = 0;
    std::uint64_t goal_id = 0;
    int floor = -1;
    int region = -1;
    double ttl = 0.0;
    int priority = 0;
    std::string name;
    bool valid = false;
  };

  void loadParameters() {
    private_node_handle_.param("update_rate", update_rate_, 10.0);
    private_node_handle_.param("nbv_ttl", nbv_ttl_, 8.0);
    private_node_handle_.param("recovery_ttl", recovery_ttl_, 3.0);
    // A manual RViz goal is a command, not a heartbeat lease. It stays active
    // until explicit cancel/replacement (or the navigation layer reports it
    // invalid) and must never be deterministically canceled after 30 seconds.
    private_node_handle_.param("goal_position_epsilon",
                               goal_position_epsilon_, 0.01);
    private_node_handle_.param("goal_yaw_epsilon", goal_yaw_epsilon_, 0.01);
    private_node_handle_.param("switch_cancel_delay", switch_cancel_delay_,
                               0.15);
    private_node_handle_.param("require_cancel_ack", require_cancel_ack_, true);
    private_node_handle_.param("atomic_goal_handover",
                               atomic_goal_handover_, true);
    private_node_handle_.param("retain_active_goal_without_successor",
                               retain_active_goal_without_successor_, true);
    private_node_handle_.param("cancel_ack_timeout", cancel_ack_timeout_, 1.0);
    private_node_handle_.param("manual_goal_reached_distance",
                               manual_goal_reached_distance_, 0.20);
    private_node_handle_.param("next_goal_preplan_distance",
                               next_goal_preplan_distance_, 3.0);
    private_node_handle_.param("next_goal_preplan_time",
                               next_goal_preplan_time_, 6.0);
    private_node_handle_.param("handover_distance", handover_distance_, 1.2);
    private_node_handle_.param("enable_next_goal_prefetch",
                               enable_next_goal_prefetch_, true);
    private_node_handle_.param("enable_direct_sibling_transit",
                               enable_direct_sibling_transit_, true);
    private_node_handle_.param("startup_entry_goal_enabled",
                               startup_entry_goal_enabled_, false);
    private_node_handle_.param("startup_entry_goal_x",
                               startup_entry_goal_x_, 0.0);
    private_node_handle_.param("startup_entry_goal_y",
                               startup_entry_goal_y_, 0.0);
    private_node_handle_.param("startup_entry_goal_yaw",
                               startup_entry_goal_yaw_, 1.5708);
    private_node_handle_.param("startup_entry_goal_delay",
                               startup_entry_goal_delay_, 1.0);

    private_node_handle_.param<std::string>(
        "nbv_proposal_topic", nbv_proposal_topic_,
        "/competition_exploration/nbv_goal_proposal");
    private_node_handle_.param<std::string>(
        "next_nbv_proposal_topic", next_nbv_proposal_topic_,
        "/competition_exploration/next_nbv_goal_proposal");
    private_node_handle_.param<std::string>(
        "manual_proposal_topic", manual_proposal_topic_,
        "/competition_exploration/manual_goal_proposal");
    private_node_handle_.param<std::string>(
        "recovery_proposal_topic", recovery_proposal_topic_,
        "/competition_exploration/recovery_goal_proposal");
    private_node_handle_.param<std::string>(
        "nbv_cancel_topic", nbv_cancel_topic_,
        "/competition_exploration/nbv_goal_cancel");
    private_node_handle_.param<std::string>(
        "cancel_request_topic", cancel_request_topic_,
        "/competition_exploration/cancel_goal");
    private_node_handle_.param<std::string>(
        "reissue_request_topic", reissue_request_topic_,
        "/competition_exploration/reissue_goal");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");
    private_node_handle_.param<std::string>(
        "region_state_topic", region_state_topic_,
        "/competition_exploration/region_state");
    private_node_handle_.param<std::string>(
        "navigation_pause_topic", navigation_pause_topic_,
        "/competition_slam/elevator_navigation_paused");
    private_node_handle_.param<std::string>(
        "startup_entry_goal_frame", startup_entry_goal_frame_, "map");
    private_node_handle_.param<std::string>(
        "startup_ready_topic", startup_ready_topic_,
        "/competition_slam/fastlio/leveling_ready");
    private_node_handle_.param<std::string>(
        "startup_map_topic", startup_map_topic_,
        "/global_costmap/costmap/costmap");
    private_node_handle_.param<std::string>(
        "final_goal_topic", final_goal_topic_, "/move_base_simple/goal");
    private_node_handle_.param<std::string>(
        "navigation_cancel_topic", navigation_cancel_topic_,
        "/competition_navigation/cancel_goal");
    private_node_handle_.param<std::string>(
        "navigation_cancel_ack_topic", navigation_cancel_ack_topic_,
        "/competition_navigation/cancel_ack");
    private_node_handle_.param<std::string>("base_frame", base_frame_, "base");
    private_node_handle_.param<std::string>(
        "owner_topic", owner_topic_,
        "/competition_exploration/goal_owner");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_,
        "/competition_exploration/goal_dispatcher_status");
    private_node_handle_.param<std::string>(
        "precompute_goal_topic", precompute_goal_topic_,
        "/competition_navigation/precompute_goal");
    private_node_handle_.param<std::string>(
        "commit_precomputed_goal_topic", commit_precomputed_goal_topic_,
        "/competition_navigation/commit_precomputed_goal");
    private_node_handle_.param<std::string>(
        "precomputed_goal_ready_topic", precomputed_goal_ready_topic_,
        "/competition_navigation/precomputed_goal_ready");
    private_node_handle_.param<std::string>(
        "precomputed_goal_commit_result_topic",
        precomputed_goal_commit_result_topic_,
        "/competition_navigation/precomputed_goal_commit_result");
    private_node_handle_.param<std::string>(
        "active_frontier_observed_topic", active_frontier_observed_topic_,
        "/competition_exploration/active_frontier_observed");

    update_rate_ = std::max(1.0, update_rate_);
    nbv_ttl_ = std::max(0.25, nbv_ttl_);
    recovery_ttl_ = std::max(0.25, recovery_ttl_);
    goal_position_epsilon_ = std::max(1e-4, goal_position_epsilon_);
    goal_yaw_epsilon_ = std::max(1e-4, goal_yaw_epsilon_);
    switch_cancel_delay_ = std::max(0.05, switch_cancel_delay_);
    cancel_ack_timeout_ = std::max(0.1, cancel_ack_timeout_);
    manual_goal_reached_distance_ =
        std::max(0.02, manual_goal_reached_distance_);
    next_goal_preplan_distance_ = std::max(0.1, next_goal_preplan_distance_);
    next_goal_preplan_time_ = std::max(0.1, next_goal_preplan_time_);
    handover_distance_ = std::max(0.05, handover_distance_);
    startup_entry_goal_delay_ = std::max(0.0, startup_entry_goal_delay_);
  }

  static std::size_t sourceIndex(const Source source) {
    return static_cast<std::size_t>(source);
  }

  Proposal& proposal(const Source source) {
    return proposals_[sourceIndex(source)];
  }

  static bool finiteGoal(const geometry_msgs::PoseStamped& goal) {
    const auto& p = goal.pose.position;
    const auto& q = goal.pose.orientation;
    const double quaternion_norm =
        q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return !goal.header.frame_id.empty() && std::isfinite(p.x) &&
           std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(q.x) &&
           std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
           quaternion_norm > 1e-6;
  }

  bool fresh(const Proposal& value, const ros::Time& now) const {
    if (!value.valid) return false;
    if (value.ttl > 0.0 && (now - value.received).toSec() > value.ttl)
      return false;
    return true;
  }

  bool sameGoal(const geometry_msgs::PoseStamped& first,
                const geometry_msgs::PoseStamped& second) const {
    if (first.header.frame_id != second.header.frame_id) return false;
    const double position = std::hypot(
        first.pose.position.x - second.pose.position.x,
        first.pose.position.y - second.pose.position.y);
    const double yaw = std::abs(std::atan2(
        std::sin(tf2::getYaw(first.pose.orientation) -
                 tf2::getYaw(second.pose.orientation)),
        std::cos(tf2::getYaw(first.pose.orientation) -
                 tf2::getYaw(second.pose.orientation))));
    return position <= goal_position_epsilon_ && yaw <= goal_yaw_epsilon_;
  }

  void storePoseProposal(const geometry_msgs::PoseStamped::ConstPtr& message,
                         const Source source, const std::string& name,
                         const int priority, const double ttl) {
    if (navigation_paused_) return;
    if (message == nullptr || !finiteGoal(*message)) {
      ROS_WARN_THROTTLE(2.0, "拒绝 %s 非法目标提案。", name.c_str());
      return;
    }
    const ros::Time now = ros::Time::now();
    if (ttl > 0.0 && !message->header.stamp.isZero() &&
        (now - message->header.stamp).toSec() > ttl) {
      ROS_WARN_THROTTLE(2.0, "拒绝 %s 已过期目标提案。", name.c_str());
      return;
    }
    Proposal& slot = proposal(source);
    slot.goal = *message;
    slot.received = now;
    slot.epoch = 0;
    slot.floor = active_floor_;
    slot.region = -1;
    slot.goal_id = ++local_goal_id_;
    slot.ttl = ttl;
    slot.priority = priority;
    slot.name = name;
    slot.valid = true;
  }

  void storeAutonomousProposal(
      const competition_exploration::GoalProposal::ConstPtr& message,
      const Source source, const std::string& name, const int priority,
      const double ttl) {
    if (navigation_paused_) return;
    if (message == nullptr || !finiteGoal(message->goal)) {
      ROS_WARN_THROTTLE(2.0, "拒绝 %s 非法目标提案。", name.c_str());
      return;
    }
    if (floor_received_ && message->floor_id != active_floor_) {
      ROS_WARN_THROTTLE(
          2.0,
          "拒绝 %s 其他楼层提案：proposal(floor=%d) current(floor=%d)。",
          name.c_str(), message->floor_id, active_floor_);
      return;
    }
    if (region_state_received_ &&
        message->task_epoch != constraint_epoch_) {
      ROS_WARN_THROTTLE(
          2.0, "拒绝 %s 旧Region/Epoch提案：proposal=%llu current=%llu。",
          name.c_str(),
          static_cast<unsigned long long>(message->task_epoch),
          static_cast<unsigned long long>(constraint_epoch_));
      return;
    }
    if (region_state_received_ &&
        region_state_ ==
            competition_exploration::ExplorationRegionState::TOPOLOGY_HOLD) {
      return;
    }
    if (region_state_received_ &&
        region_state_ ==
            competition_exploration::ExplorationRegionState::ROOM_LOCKED &&
        message->region_id != locked_region_id_) {
      ROS_WARN_THROTTLE(2.0,
                        "拒绝 %s 房间锁外提案：proposal_region=%d lock=%d。",
                        name.c_str(), message->region_id, locked_region_id_);
      return;
    }
    const ros::Time now = ros::Time::now();
    if (!message->header.stamp.isZero() &&
        (now - message->header.stamp).toSec() > ttl) {
      ROS_WARN_THROTTLE(2.0, "拒绝 %s 已过期目标提案。", name.c_str());
      return;
    }
    Proposal& slot = proposal(source);
    slot.goal = message->goal;
    slot.received = now;
    slot.epoch = message->task_epoch;
    slot.floor = message->floor_id;
    slot.region = message->region_id;
    slot.goal_id = message->goal_id;
    slot.ttl = ttl;
    slot.priority = priority;
    slot.name = name;
    slot.valid = true;
  }

  void nbvProposalCallback(
      const competition_exploration::GoalProposal::ConstPtr& message) {
    storeAutonomousProposal(message, Source::NBV, "NBV", 50, nbv_ttl_);
  }

  void nextNbvProposalCallback(
      const competition_exploration::GoalProposal::ConstPtr& message) {
    if (navigation_paused_ || message == nullptr ||
        !finiteGoal(message->goal) ||
        (floor_received_ && message->floor_id != active_floor_)) {
      return;
    }
    if (region_state_received_ &&
        (message->task_epoch != constraint_epoch_ ||
         region_state_ ==
             competition_exploration::ExplorationRegionState::TOPOLOGY_HOLD ||
         (region_state_ ==
              competition_exploration::ExplorationRegionState::ROOM_LOCKED &&
          message->region_id != locked_region_id_))) {
      return;
    }
    const ros::Time now = ros::Time::now();
    if (!message->header.stamp.isZero() &&
        (now - message->header.stamp).toSec() > nbv_ttl_) {
      return;
    }
    if (handover_state_ != HandoverState::GOAL_EXECUTING &&
        next_proposal_.valid &&
        !sameGoal(next_proposal_.goal, message->goal)) {
      // Freeze the selected successor while its route is being computed or
      // committed.  A later-ranked sibling may become the following target,
      // but it must not invalidate the in-flight atomic handover.
      return;
    }
    const bool changed = !next_proposal_.valid ||
                         !sameGoal(next_proposal_.goal, message->goal);
    next_proposal_.goal = message->goal;
    next_proposal_.received = now;
    next_proposal_.epoch = message->task_epoch;
    next_proposal_.floor = message->floor_id;
    next_proposal_.region = message->region_id;
    next_proposal_.goal_id = message->goal_id;
    next_proposal_.ttl = nbv_ttl_;
    next_proposal_.priority = 50;
    next_proposal_.name = "NBV_NEXT";
    next_proposal_.valid = true;
    if (changed) {
      precomputed_goal_ready_ = false;
      if (handover_state_ != HandoverState::GOAL_EXECUTING)
        handover_state_ = HandoverState::GOAL_EXECUTING;
    }
  }

  void precomputedReadyCallback(const std_msgs::Bool::ConstPtr& message) {
    if (message == nullptr) return;
    precomputed_goal_ready_ = message->data;
    if (precomputed_goal_ready_ &&
        handover_state_ == HandoverState::NEXT_GOAL_PRECOMPUTING) {
      handover_state_ = HandoverState::NEXT_GOAL_READY;
      publishStatus("NEXT_GOAL_READY：后继路径有效，保持当前目标执行");
    }
  }

  void frontierObservedCallback(const std_msgs::Empty::ConstPtr&) {
    active_frontier_observed_ = true;
  }

  void precomputedCommitResultCallback(
      const std_msgs::Bool::ConstPtr& message) {
    if (message == nullptr ||
        handover_state_ != HandoverState::ROUTE_STITCHING) {
      return;
    }
    if (!message->data) {
      precomputed_goal_ready_ = false;
      handover_state_ = HandoverState::GOAL_EXECUTING;
      publishStatus(
          "ROUTE_STITCHING失败：继续current_goal，不清空路径或SCAN轨迹");
      return;
    }
    active_ = true;
    active_source_ = Source::NBV;
    active_epoch_ = next_proposal_.epoch;
    active_region_ = next_proposal_.region;
    active_goal_ = next_proposal_.goal;
    active_goal_.header.stamp = ros::Time::now();
    next_proposal_.valid = false;
    active_frontier_observed_ = false;
    precomputed_goal_ready_ = false;
    handover_state_ = HandoverState::GOAL_HANDOVER;
    publishOwner("NBV");
    publishStatus("GOAL_HANDOVER：后继路径已原子接管，进入连续执行");
  }

  void manualProposalCallback(
      const geometry_msgs::PoseStamped::ConstPtr& message) {
    storePoseProposal(message, Source::MANUAL, "MANUAL", 200, 0.0);
  }

  void recoveryProposalCallback(
      const geometry_msgs::PoseStamped::ConstPtr& message) {
    storePoseProposal(message, Source::RECOVERY, "RECOVERY", 80,
                      recovery_ttl_);
  }

  void nbvCancelCallback(const std_msgs::Empty::ConstPtr&) {
    proposal(Source::NBV).valid = false;
    if (handover_state_ == HandoverState::GOAL_EXECUTING)
      next_proposal_.valid = false;
    if (active_ && active_source_ == Source::NBV) {
      if (retain_active_goal_without_successor_) {
        // "No NBV candidate in this update" invalidates the proposal cache,
        // not the collision-checked route already being executed.  A
        // one-frame frontier/costmap gap must not inject an empty path.
        retaining_active_goal_ = true;
        publishStatus("NBV候选短时消失，继续执行当前路径等待后继目标");
      } else {
        cancelActive("NBV撤销");
      }
    }
  }

  void cancelCallback(const std_msgs::Empty::ConstPtr&) {
    for (Proposal& value : proposals_) value.valid = false;
    next_proposal_.valid = false;
    cancelActive("收到全局取消请求", true);
  }

  void reissueCallback(const std_msgs::Empty::ConstPtr&) {
    if (!active_) {
      publishStatus("忽略重发请求：当前没有有效目标");
      return;
    }
    const ros::Time now = ros::Time::now();
    const Proposal& slot = proposal(active_source_);
    if (!fresh(slot, now)) {
      if (!retain_active_goal_without_successor_ ||
          active_goal_.header.frame_id.empty()) {
        cancelActive("重发请求对应的目标已过期");
        return;
      }
      geometry_msgs::PoseStamped goal = active_goal_;
      goal.header.stamp = now;
      goal_publisher_.publish(goal);
      publishStatus("候选提案已过期，按恢复请求重发当前已接受目标");
      return;
    }
    geometry_msgs::PoseStamped goal = slot.goal;
    goal.header.stamp = now;
    goal_publisher_.publish(goal);
    publishStatus("按恢复请求重发当前 " + slot.name + " 目标");
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr || message->data < 0) return;
    if (!floor_received_) {
      active_floor_ = message->data;
      floor_received_ = true;
      return;
    }
    if (message->data == active_floor_) return;
    active_floor_ = message->data;
    for (Proposal& value : proposals_) value.valid = false;
    next_proposal_.valid = false;
    cancelActive("楼层已切换，撤销所有旧楼层目标", true);
  }

  void regionStateCallback(
      const competition_exploration::ExplorationRegionState::ConstPtr& message) {
    if (message == nullptr ||
        (floor_received_ && message->floor_id != active_floor_)) {
      return;
    }
    const bool changed =
        region_state_received_ && constraint_epoch_ != message->constraint_epoch;
    const bool active_incompatible =
        active_ && active_source_ == Source::NBV &&
        (active_epoch_ != message->constraint_epoch ||
         message->state ==
             competition_exploration::ExplorationRegionState::TOPOLOGY_HOLD ||
         (message->state ==
              competition_exploration::ExplorationRegionState::ROOM_LOCKED &&
          active_region_ != message->locked_region_id));
    region_state_received_ = true;
    constraint_epoch_ = message->constraint_epoch;
    region_state_ = message->state;
    locked_region_id_ = message->locked_region_id;
    if (!changed && !active_incompatible) return;

    proposal(Source::NBV).valid = false;
    next_proposal_.valid = false;
    if (active_ && active_source_ == Source::NBV) {
      // Unlike a one-frame candidate gap, a Region/Epoch transition is a hard
      // policy change and must supersede retain_active_goal_without_successor.
      cancelActive("Region/Epoch已切换，撤销旧探索目标", true);
    } else {
      publishStatus("Region/Epoch已切换，等待符合新约束的NBV目标");
    }
  }

  void navigationPauseCallback(const std_msgs::Bool::ConstPtr& message) {
    if (message == nullptr || message->data == navigation_paused_) return;
    navigation_paused_ = message->data;
    for (Proposal& value : proposals_) value.valid = false;
    next_proposal_.valid = false;
    if (navigation_paused_)
      cancelActive("电梯运动期间暂停导航", true);
    else
      publishStatus("电梯导航暂停已解除，等待新目标");
  }

  void cancelAckCallback(const std_msgs::Empty::ConstPtr&) {
    if (!waiting_for_cancel_ack_) return;
    waiting_for_cancel_ack_ = false;
    publishStatus("导航取消已确认，可以安全发布下一目标");
  }

  void startupReadyCallback(const std_msgs::Bool::ConstPtr& message) {
    if (!startup_entry_goal_enabled_ || message == nullptr) return;
    if (!message->data) {
      startup_ready_ = false;
      startup_ready_since_ = ros::Time();
      return;
    }
    if (!startup_ready_) {
      startup_ready_ = true;
      startup_ready_since_ = ros::Time::now();
    }
  }

  void startupMapCallback(const nav_msgs::OccupancyGrid::ConstPtr& message) {
    if (!startup_entry_goal_enabled_ || startup_map_ready_ ||
        message == nullptr || message->info.width == 0U ||
        message->info.height == 0U || message->data.empty()) {
      return;
    }
    startup_map_ready_ = std::any_of(
        message->data.begin(), message->data.end(),
        [](const std::int8_t value) { return value >= 0; });
  }

  void maybeCreateStartupEntryGoal(const ros::Time& now) {
    if (!startup_entry_goal_enabled_ || startup_entry_goal_created_ ||
        !startup_ready_ || !startup_map_ready_ || navigation_paused_ ||
        startup_ready_since_.isZero() ||
        (now - startup_ready_since_).toSec() < startup_entry_goal_delay_) {
      return;
    }

    geometry_msgs::PoseStamped::Ptr goal(new geometry_msgs::PoseStamped());
    goal->header.frame_id = startup_entry_goal_frame_;
    goal->header.stamp = now;
    goal->pose.position.x = startup_entry_goal_x_;
    goal->pose.position.y = startup_entry_goal_y_;
    goal->pose.position.z = 0.0;
    goal->pose.orientation.z = std::sin(0.5 * startup_entry_goal_yaw_);
    goal->pose.orientation.w = std::cos(0.5 * startup_entry_goal_yaw_);
    storePoseProposal(goal, Source::MANUAL, "STARTUP_ENTRY", 200, 0.0);
    startup_entry_goal_created_ = true;
    ROS_INFO("初始化完成，发布门内固定目标：frame=%s x=%.2f y=%.2f yaw=%.3f。",
             startup_entry_goal_frame_.c_str(), startup_entry_goal_x_,
             startup_entry_goal_y_, startup_entry_goal_yaw_);
  }

  void publishOwner(const std::string& owner) {
    std_msgs::String message;
    message.data = owner;
    owner_publisher_.publish(message);
  }

  void publishStatus(const std::string& status) {
    std_msgs::String message;
    message.data = status;
    status_publisher_.publish(message);
  }

  void cancelActive(const std::string& reason, const bool force = false) {
    if (active_ || force) {
      navigation_cancel_publisher_.publish(std_msgs::Empty());
      cancel_requested_at_ = ros::Time::now();
      waiting_for_cancel_ack_ = require_cancel_ack_;
      publish_not_before_ =
          ros::Time::now() + ros::Duration(switch_cancel_delay_);
    }
    active_ = false;
    active_region_ = -1;
    retaining_active_goal_ = false;
    precomputed_goal_ready_ = false;
    active_frontier_observed_ = false;
    handover_state_ = HandoverState::GOAL_EXECUTING;
    publishOwner("NONE");
    publishStatus(reason);
  }

  bool activeGoalDistance(const ros::Time& now, double* distance) {
    if (distance == nullptr || !active_ || active_goal_.header.frame_id.empty())
      return false;
    try {
      const geometry_msgs::TransformStamped transform =
          transform_buffer_.lookupTransform(active_goal_.header.frame_id,
                                            base_frame_, ros::Time(0),
                                            ros::Duration(0.02));
      const double current = std::hypot(
          transform.transform.translation.x - active_goal_.pose.position.x,
          transform.transform.translation.y - active_goal_.pose.position.y);
      if (!last_distance_sample_time_.isZero()) {
        const double dt = (now - last_distance_sample_time_).toSec();
        if (dt > 1e-3) {
          const double closing_speed =
              std::max(0.0, (last_active_goal_distance_ - current) / dt);
          estimated_closing_speed_ =
              0.75 * estimated_closing_speed_ + 0.25 * closing_speed;
        }
      }
      last_active_goal_distance_ = current;
      last_distance_sample_time_ = now;
      *distance = current;
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  bool advanceHandoverState(const ros::Time& now) {
    if (handover_state_ == HandoverState::GOAL_HANDOVER) {
      handover_state_ = HandoverState::GOAL_EXECUTING;
      publishStatus("GOAL_EXECUTING：滚动路线已切换到新的当前目标");
      return false;
    }
    const bool successor_available =
        next_proposal_.valid &&
        (handover_state_ != HandoverState::GOAL_EXECUTING ||
         fresh(next_proposal_, now));
    if (!enable_next_goal_prefetch_ || !active_ ||
        active_source_ != Source::NBV ||
        !successor_available ||
        sameGoal(active_goal_, next_proposal_.goal)) {
      return false;
    }
    double distance = std::numeric_limits<double>::infinity();
    const bool have_distance = activeGoalDistance(now, &distance);
    const double eta = estimated_closing_speed_ > 0.05
                           ? distance / estimated_closing_speed_
                           : std::numeric_limits<double>::infinity();
    const bool should_precompute =
        have_distance && (distance <= next_goal_preplan_distance_ ||
                          eta <= next_goal_preplan_time_);

    if (handover_state_ == HandoverState::GOAL_EXECUTING &&
        should_precompute) {
      handover_state_ = HandoverState::NEXT_GOAL_PRECOMPUTING;
      last_precompute_request_ = ros::Time();
      publishStatus("NEXT_GOAL_PRECOMPUTING：提前计算后继目标与路径后缀");
    }
    if (handover_state_ == HandoverState::NEXT_GOAL_PRECOMPUTING) {
      if (last_precompute_request_.isZero() ||
          (now - last_precompute_request_).toSec() >= 1.0) {
        geometry_msgs::PoseStamped goal = next_proposal_.goal;
        goal.header.stamp = now;
        precompute_goal_publisher_.publish(goal);
        last_precompute_request_ = now;
      }
      return false;
    }
    if (handover_state_ == HandoverState::NEXT_GOAL_READY &&
        active_frontier_observed_ && have_distance &&
        distance <= handover_distance_) {
      handover_state_ = HandoverState::ROUTE_STITCHING;
      commit_precomputed_goal_publisher_.publish(std_msgs::Empty());
      publishStatus("ROUTE_STITCHING：请求安全拼接并原子交接");
      return true;
    }
    return handover_state_ == HandoverState::ROUTE_STITCHING;
  }

  void timerCallback(const ros::TimerEvent&) {
    if (navigation_paused_) return;
    const ros::Time now = ros::Time::now();
    maybeCreateStartupEntryGoal(now);
    if (waiting_for_cancel_ack_) {
      if (!cancel_requested_at_.isZero() &&
          (now - cancel_requested_at_).toSec() >= cancel_ack_timeout_) {
        waiting_for_cancel_ack_ = false;
        ROS_WARN("等待导航取消确认超时 %.2fs；解除目标切换门控。",
                 cancel_ack_timeout_);
      } else {
        return;
      }
    }
    if (advanceHandoverState(now)) return;
    bool completed_goal_without_cancel = false;
    if (active_ && active_source_ == Source::MANUAL &&
        !active_goal_.header.frame_id.empty()) {
      try {
        const geometry_msgs::TransformStamped transform =
            transform_buffer_.lookupTransform(active_goal_.header.frame_id,
                                              base_frame_, ros::Time(0),
                                              ros::Duration(0.02));
        const double distance = std::hypot(
            transform.transform.translation.x - active_goal_.pose.position.x,
            transform.transform.translation.y - active_goal_.pose.position.y);
        if (distance <= manual_goal_reached_distance_) {
          proposal(Source::MANUAL).valid = false;
          if (atomic_goal_handover_) {
            // The robot is already at this goal. Keep the accepted global
            // state for a few microseconds while selecting its successor;
            // publishing an empty path here only creates an RViz/SCAN gap.
            active_ = false;
            completed_goal_without_cancel = true;
            publishOwner("NONE");
            publishStatus("手工定点目标已到达，等待原子切换下一目标");
          } else {
            cancelActive("手工定点目标已到达");
            return;
          }
        }
      } catch (const tf2::TransformException&) {
        // A temporary TF miss must not expire an otherwise valid manual goal.
      }
    }
    const Proposal* selected = nullptr;
    Source selected_source = Source::NBV;
    for (std::size_t index = 0; index < proposals_.size(); ++index) {
      const Proposal& value = proposals_[index];
      if (!fresh(value, now)) continue;
      if (selected == nullptr || value.priority > selected->priority ||
          (value.priority == selected->priority &&
           value.received > selected->received)) {
        selected = &value;
        selected_source = static_cast<Source>(index);
      }
    }

    if (selected == nullptr) {
      if (active_ && retain_active_goal_without_successor_) {
        // A proposal TTL protects the selector from using stale candidates;
        // it must not cancel a goal that the local planner already accepted.
        // Keep executing the current collision-checked route until an
        // explicit cancel, floor change, terminal state, or a valid successor
        // exists.
        // Otherwise a single delayed NBV update creates an empty global path
        // and a visible stop on every exploration handover.
        if (!retaining_active_goal_) {
          publishStatus(
              "候选目标短时中断，保持当前已接受路径等待后继目标");
          retaining_active_goal_ = true;
        }
        return;
      }
      if (active_ || completed_goal_without_cancel) {
        cancelActive("所有目标提案均已过期，已撤销旧导航目标", true);
      }
      return;
    }

    retaining_active_goal_ = false;

    const bool changed = !active_ || active_epoch_ != selected->epoch ||
                         active_source_ != selected_source ||
                         !sameGoal(active_goal_, selected->goal);
    if (!changed) return;

    if (active_ && selected_source == Source::NBV &&
        active_source_ == Source::NBV && enable_next_goal_prefetch_ &&
        enable_direct_sibling_transit_) {
      // A sibling Frontier is a successor, not an immediate replacement.
      // Keep the current route alive while the successor is planned; the
      // completion event and handover distance gate the later atomic commit.
      next_proposal_ = *selected;
      next_proposal_.name = "NBV_NEXT";
      next_proposal_.valid = true;
      return;
    }

    // Normal goal replacement is serialized by the dispatcher before the
    // local planner receives the accepted goal.
    // Sending a cancel here used to introduce an empty-path window on every
    // NBV/manual switch. Explicit cancel, floor changes and elevator pauses
    // still use the two-phase cancellation path.
    if (active_ && !atomic_goal_handover_) {
      cancelActive("切换目标所有者，先撤销旧目标再发布新目标");
      return;
    }
    if (!atomic_goal_handover_ && !publish_not_before_.isZero() &&
        now < publish_not_before_) {
      return;
    }

    active_ = true;
    active_source_ = selected_source;
    active_epoch_ = selected->epoch;
    active_region_ = selected->region;
    active_goal_ = selected->goal;
    active_goal_.header.stamp = now;
    handover_state_ = HandoverState::GOAL_EXECUTING;
    active_frontier_observed_ = false;
    estimated_closing_speed_ = 0.0;
    last_distance_sample_time_ = ros::Time();
    goal_publisher_.publish(active_goal_);
    publishOwner(selected->name);
    publishStatus("发布 " + selected->name + " 目标");
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ros::Subscriber nbv_subscriber_;
  ros::Subscriber next_nbv_subscriber_;
  ros::Subscriber manual_subscriber_;
  ros::Subscriber recovery_subscriber_;
  ros::Subscriber nbv_cancel_subscriber_;
  ros::Subscriber cancel_subscriber_;
  ros::Subscriber reissue_subscriber_;
  ros::Subscriber floor_subscriber_;
  ros::Subscriber region_state_subscriber_;
  ros::Subscriber navigation_pause_subscriber_;
  ros::Subscriber cancel_ack_subscriber_;
  ros::Subscriber startup_ready_subscriber_;
  ros::Subscriber startup_map_subscriber_;
  ros::Subscriber precomputed_ready_subscriber_;
  ros::Subscriber frontier_observed_subscriber_;
  ros::Subscriber precomputed_commit_result_subscriber_;
  ros::Publisher goal_publisher_;
  ros::Publisher navigation_cancel_publisher_;
  ros::Publisher owner_publisher_;
  ros::Publisher status_publisher_;
  ros::Publisher precompute_goal_publisher_;
  ros::Publisher commit_precomputed_goal_publisher_;
  ros::Timer timer_;

  std::array<Proposal, 3> proposals_;
  Proposal next_proposal_;
  bool active_ = false;
  Source active_source_ = Source::NBV;
  std::uint64_t active_epoch_ = 0;
  int active_region_ = -1;
  geometry_msgs::PoseStamped active_goal_;
  bool floor_received_ = false;
  int active_floor_ = 0;
  std::uint64_t local_goal_id_ = 0;
  ros::Time publish_not_before_;
  ros::Time cancel_requested_at_;
  bool navigation_paused_ = false;
  bool waiting_for_cancel_ack_ = false;
  bool require_cancel_ack_ = true;
  bool atomic_goal_handover_ = true;
  bool retain_active_goal_without_successor_ = true;
  bool retaining_active_goal_ = false;
  bool region_state_received_ = false;
  std::uint64_t constraint_epoch_ = 0;
  std::uint8_t region_state_ =
      competition_exploration::ExplorationRegionState::FREE_EXPLORE;
  int locked_region_id_ = -1;
  HandoverState handover_state_ = HandoverState::GOAL_EXECUTING;
  bool precomputed_goal_ready_ = false;
  bool active_frontier_observed_ = false;
  bool enable_next_goal_prefetch_ = true;
  bool enable_direct_sibling_transit_ = true;
  bool startup_entry_goal_enabled_ = false;
  bool startup_entry_goal_created_ = false;
  bool startup_ready_ = false;
  bool startup_map_ready_ = false;
  ros::Time startup_ready_since_;
  ros::Time last_precompute_request_;
  ros::Time last_distance_sample_time_;

  double update_rate_ = 10.0;
  double nbv_ttl_ = 8.0;
  double recovery_ttl_ = 3.0;
  double goal_position_epsilon_ = 0.01;
  double goal_yaw_epsilon_ = 0.01;
  double switch_cancel_delay_ = 0.15;
  double cancel_ack_timeout_ = 1.0;
  double manual_goal_reached_distance_ = 0.20;
  double next_goal_preplan_distance_ = 3.0;
  double next_goal_preplan_time_ = 6.0;
  double handover_distance_ = 1.2;
  double last_active_goal_distance_ = 0.0;
  double estimated_closing_speed_ = 0.0;
  double startup_entry_goal_x_ = 0.0;
  double startup_entry_goal_y_ = 0.0;
  double startup_entry_goal_yaw_ = 1.5708;
  double startup_entry_goal_delay_ = 1.0;

  std::string nbv_proposal_topic_;
  std::string next_nbv_proposal_topic_;
  std::string manual_proposal_topic_;
  std::string recovery_proposal_topic_;
  std::string nbv_cancel_topic_;
  std::string cancel_request_topic_;
  std::string reissue_request_topic_;
  std::string active_floor_topic_;
  std::string region_state_topic_;
  std::string navigation_pause_topic_;
  std::string startup_entry_goal_frame_;
  std::string startup_ready_topic_;
  std::string startup_map_topic_;
  std::string final_goal_topic_;
  std::string navigation_cancel_topic_;
  std::string navigation_cancel_ack_topic_;
  std::string base_frame_;
  std::string owner_topic_;
  std::string status_topic_;
  std::string precompute_goal_topic_;
  std::string commit_precomputed_goal_topic_;
  std::string precomputed_goal_ready_topic_;
  std::string precomputed_goal_commit_result_topic_;
  std::string active_frontier_observed_topic_;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "competition_exploration_goal_dispatcher");
  competition_exploration::ExplorationGoalDispatcher dispatcher;
  ros::spin();
  return 0;
}
