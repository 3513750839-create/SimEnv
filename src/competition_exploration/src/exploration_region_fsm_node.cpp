#include <competition_exploration/ExplorationRegionState.h>
#include <competition_exploration/RegionExplorationStats.h>
#include <competition_exploration/ViewpointCandidateArray.h>
#include <competition_topology/RegionGraph.h>
#include <competition_topology/RegionLabelMap.h>
#include <competition_topology/RegionNode.h>
#include <geometry_msgs/PoseArray.h>
#include <ros/ros.h>
#include <std_msgs/Int32.h>
#include <std_msgs/String.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace competition_exploration {

class ExplorationRegionFsm {
 public:
  ExplorationRegionFsm()
      : private_node_handle_("~"), transform_listener_(transform_buffer_) {
    loadParameters();

    raw_candidate_subscriber_ = node_handle_.subscribe(
        raw_candidate_topic_, 1, &ExplorationRegionFsm::candidateCallback,
        this);
    frontier_subscriber_ = node_handle_.subscribe(
        frontier_topic_, 1, &ExplorationRegionFsm::frontierCallback, this);
    stats_subscriber_ = node_handle_.subscribe(
        stats_topic_, 2, &ExplorationRegionFsm::statsCallback, this);
    floor_subscriber_ = node_handle_.subscribe(
        active_floor_topic_, 2, &ExplorationRegionFsm::floorCallback, this);

    const std::array<std::string, 3> label_topics{
        floor_0_region_label_topic_, floor_1_region_label_topic_,
        floor_2_region_label_topic_};
    const std::array<std::string, 3> graph_topics{
        floor_0_region_graph_topic_, floor_1_region_graph_topic_,
        floor_2_region_graph_topic_};
    for (std::size_t floor = 0; floor < label_topics.size(); ++floor) {
      label_subscribers_.push_back(
          node_handle_.subscribe<competition_topology::RegionLabelMap>(
              label_topics[floor], 1,
              [this, floor](
                  const competition_topology::RegionLabelMap::ConstPtr& msg) {
                if (msg != nullptr) labels_[floor] = msg;
              }));
      graph_subscribers_.push_back(
          node_handle_.subscribe<competition_topology::RegionGraph>(
              graph_topics[floor], 1,
              [this, floor](
                  const competition_topology::RegionGraph::ConstPtr& msg) {
                if (msg != nullptr) graphs_[floor] = msg;
              }));
    }

    filtered_candidate_publisher_ =
        node_handle_.advertise<ViewpointCandidateArray>(
            filtered_candidate_topic_, 1, false);
    filtered_viewpoint_publisher_ =
        node_handle_.advertise<geometry_msgs::PoseArray>(
            filtered_viewpoint_topic_, 1, false);
    state_publisher_ = node_handle_.advertise<ExplorationRegionState>(
        state_topic_, 1, true);
    status_publisher_ =
        node_handle_.advertise<std_msgs::String>(status_topic_, 1, true);
    marker_publisher_ =
        node_handle_.advertise<visualization_msgs::MarkerArray>(
            marker_topic_, 1, true);
    timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / update_rate_),
        &ExplorationRegionFsm::timerCallback, this);

    publishStatus("区域探索状态机已启动，等待现有拓扑区域标注");
    ROS_INFO("区域探索状态机：raw=%s filtered=%s state=%s。",
             raw_candidate_topic_.c_str(),
             filtered_candidate_topic_.c_str(), state_topic_.c_str());
  }

 private:
  using State = ExplorationRegionState;

  void loadParameters() {
    private_node_handle_.param("update_rate", update_rate_, 2.0);
    private_node_handle_.param("candidate_maximum_age",
                               candidate_maximum_age_, 2.0);
    private_node_handle_.param("region_lookup_radius",
                               region_lookup_radius_, 0.30);
    private_node_handle_.param("room_entry_confirm_cycles",
                               room_entry_confirm_cycles_, 3);
    private_node_handle_.param("minimum_room_lock_time",
                               minimum_room_lock_time_, 5.0);
    private_node_handle_.param("room_completion_confirm_cycles",
                               room_completion_confirm_cycles_, 5);
    private_node_handle_.param("room_frontier_threshold",
                               room_frontier_threshold_, 0);
    private_node_handle_.param("completion_gain_threshold",
                               completion_gain_threshold_, 0.10);
    private_node_handle_.param("exclude_completed_rooms_from_exploration",
                               exclude_completed_rooms_from_exploration_, true);
    private_node_handle_.param("allow_navigation_through_completed_rooms",
                               allow_navigation_through_completed_rooms_, true);
    private_node_handle_.param("stats_maximum_age", stats_maximum_age_, 3.0);

    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                             "base");
    private_node_handle_.param<std::string>(
        "raw_candidate_topic", raw_candidate_topic_,
        "/competition_exploration/raw_clustered_viewpoint_candidates");
    private_node_handle_.param<std::string>(
        "filtered_candidate_topic", filtered_candidate_topic_,
        "/competition_exploration/clustered_viewpoint_candidates");
    private_node_handle_.param<std::string>(
        "filtered_viewpoint_topic", filtered_viewpoint_topic_,
        "/competition_exploration/region_filtered_viewpoint_candidates");
    private_node_handle_.param<std::string>(
        "frontier_topic", frontier_topic_,
        "/competition_exploration/frontier_clusters");
    private_node_handle_.param<std::string>(
        "state_topic", state_topic_,
        "/competition_exploration/region_state");
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_,
        "/competition_exploration/region_state_status");
    private_node_handle_.param<std::string>(
        "marker_topic", marker_topic_,
        "/competition_exploration/region_state_markers");
    private_node_handle_.param<std::string>(
        "stats_topic", stats_topic_,
        "/competition_exploration/region_exploration_stats");
    private_node_handle_.param<std::string>(
        "active_floor_topic", active_floor_topic_,
        "/competition_slam/current_floor");

    for (int floor = 0; floor < 3; ++floor) {
      const std::string prefix = "floor_" + std::to_string(floor);
      std::string* label = floor == 0 ? &floor_0_region_label_topic_
                          : floor == 1 ? &floor_1_region_label_topic_
                                       : &floor_2_region_label_topic_;
      std::string* graph = floor == 0 ? &floor_0_region_graph_topic_
                          : floor == 1 ? &floor_1_region_graph_topic_
                                       : &floor_2_region_graph_topic_;
      private_node_handle_.param<std::string>(
          prefix + "_region_label_topic", *label,
          "/competition_topology/" + prefix + "/region_labels");
      private_node_handle_.param<std::string>(
          prefix + "_region_graph_topic", *graph,
          "/competition_topology/" + prefix + "/region_graph");
    }

    update_rate_ = std::max(0.2, update_rate_);
    candidate_maximum_age_ = std::max(0.2, candidate_maximum_age_);
    region_lookup_radius_ = std::max(0.0, region_lookup_radius_);
    room_entry_confirm_cycles_ = std::max(1, room_entry_confirm_cycles_);
    minimum_room_lock_time_ = std::max(0.0, minimum_room_lock_time_);
    room_completion_confirm_cycles_ =
        std::max(1, room_completion_confirm_cycles_);
    room_frontier_threshold_ = std::max(0, room_frontier_threshold_);
    completion_gain_threshold_ = std::max(0.0, completion_gain_threshold_);
    if (!allow_navigation_through_completed_rooms_) {
      ROS_WARN("完成ROOM只允许从探索候选中排除；导航通行始终保持开启。");
      allow_navigation_through_completed_rooms_ = true;
    }
    stats_maximum_age_ = std::max(0.2, stats_maximum_age_);
  }

  bool topologyValid(const int floor) const {
    if (floor < 0 || floor >= 3) return false;
    const auto& labels = labels_[static_cast<std::size_t>(floor)];
    const auto& graph = graphs_[static_cast<std::size_t>(floor)];
    if (labels == nullptr || graph == nullptr || labels->labels.empty() ||
        labels->info.width == 0 || labels->info.height == 0) {
      return false;
    }
    const std::size_t expected =
        static_cast<std::size_t>(labels->info.width) * labels->info.height;
    return labels->labels.size() == expected &&
           (graph->floor_id < 0 || graph->floor_id == floor);
  }

  int regionAt(const geometry_msgs::Point& point, const int floor) const {
    if (!topologyValid(floor)) return -1;
    const auto& labels = *labels_[static_cast<std::size_t>(floor)];
    const double yaw = tf2::getYaw(labels.info.origin.orientation);
    const double dx = point.x - labels.info.origin.position.x;
    const double dy = point.y - labels.info.origin.position.y;
    const double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
    const double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const int center_x = static_cast<int>(
        std::floor(local_x / labels.info.resolution));
    const int center_y = static_cast<int>(
        std::floor(local_y / labels.info.resolution));
    const int radius = static_cast<int>(
        std::ceil(region_lookup_radius_ / labels.info.resolution));
    int best_region = 0;
    int best_squared_distance = std::numeric_limits<int>::max();
    for (int oy = -radius; oy <= radius; ++oy) {
      for (int ox = -radius; ox <= radius; ++ox) {
        const int x = center_x + ox;
        const int y = center_y + oy;
        if (x < 0 || y < 0 ||
            x >= static_cast<int>(labels.info.width) ||
            y >= static_cast<int>(labels.info.height)) {
          continue;
        }
        const int squared_distance = ox * ox + oy * oy;
        if (squared_distance > radius * radius ||
            squared_distance >= best_squared_distance) {
          continue;
        }
        const int region = labels.labels[
            static_cast<std::size_t>(y) * labels.info.width + x];
        if (region > 0) {
          best_region = region;
          best_squared_distance = squared_distance;
        }
      }
    }
    return best_region;
  }

  int regionType(const int region, const int floor) const {
    if (!topologyValid(floor) || region <= 0) return -1;
    for (const auto& node : graphs_[static_cast<std::size_t>(floor)]->regions) {
      if (node.region_id == region) return node.region_type;
    }
    return -1;
  }

  bool currentRobotRegion(const int floor, int* region) const {
    if (region == nullptr || !topologyValid(floor)) return false;
    const std::string& frame =
        labels_[static_cast<std::size_t>(floor)]->header.frame_id;
    if (frame.empty()) return false;
    try {
      const auto transform = transform_buffer_.lookupTransform(
          frame, base_frame_, ros::Time(0), ros::Duration(0.03));
      geometry_msgs::Point point;
      point.x = transform.transform.translation.x;
      point.y = transform.transform.translation.y;
      point.z = transform.transform.translation.z;
      *region = regionAt(point, floor);
      return *region > 0;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void candidateCallback(const ViewpointCandidateArray::ConstPtr& message) {
    if (message != nullptr) raw_candidates_ = message;
  }

  void frontierCallback(const geometry_msgs::PoseArray::ConstPtr& message) {
    if (message != nullptr) frontiers_ = message;
  }

  void statsCallback(const RegionExplorationStats::ConstPtr& message) {
    if (message != nullptr) stats_ = message;
  }

  void floorCallback(const std_msgs::Int32::ConstPtr& message) {
    if (message == nullptr || message->data < 0 || message->data > 2) return;
    if (message->data == active_floor_) return;
    active_floor_ = message->data;
    state_ = State::FREE_EXPLORE;
    locked_region_id_ = -1;
    current_region_id_ = -1;
    entry_region_id_ = -1;
    entry_confirm_count_ = 0;
    completion_confirm_count_ = 0;
    lock_started_ = ros::Time();
    ++constraint_epoch_;
    raw_candidates_.reset();
    frontiers_.reset();
    stats_.reset();
  }

  bool candidateFresh(const ros::Time& now) const {
    return raw_candidates_ != nullptr &&
           (raw_candidates_->header.stamp.isZero() ||
            (now - raw_candidates_->header.stamp).toSec() <=
                candidate_maximum_age_);
  }

  bool frontierFresh(const ros::Time& now) const {
    return frontiers_ != nullptr &&
           (frontiers_->header.stamp.isZero() ||
            (now - frontiers_->header.stamp).toSec() <=
                candidate_maximum_age_);
  }

  bool statsFreshForLock(const ros::Time& now) const {
    return stats_ != nullptr &&
           stats_->constraint_epoch == constraint_epoch_ &&
           stats_->floor_id == active_floor_ &&
           stats_->region_id == locked_region_id_ &&
           !stats_->header.stamp.isZero() &&
           stats_->header.stamp >= lock_started_ &&
           (now - stats_->header.stamp).toSec() <= stats_maximum_age_;
  }

  void enterRoom(const int region, const ros::Time& now) {
    state_ = State::ROOM_LOCKED;
    locked_region_id_ = region;
    lock_started_ = now;
    completion_confirm_count_ = 0;
    entry_confirm_count_ = 0;
    entry_region_id_ = -1;
    ++constraint_epoch_;
    publishStatus("进入 ROOM_LOCKED：region=" + std::to_string(region));
  }

  void enterTopologyHold() {
    if (state_ == State::TOPOLOGY_HOLD) return;
    state_ = State::TOPOLOGY_HOLD;
    completion_confirm_count_ = 0;
    ++constraint_epoch_;
    publishStatus("拓扑标注暂不可用：保持房间锁并暂停产生NBV目标");
  }

  void resumeRoom(const ros::Time& now) {
    state_ = State::ROOM_LOCKED;
    lock_started_ = now;
    completion_confirm_count_ = 0;
    ++constraint_epoch_;
    publishStatus("拓扑标注恢复：重新进入 ROOM_LOCKED");
  }

  void completeRoom() {
    completed_rooms_[static_cast<std::size_t>(active_floor_)].insert(
        locked_region_id_);
    const int completed = locked_region_id_;
    state_ = State::FREE_EXPLORE;
    locked_region_id_ = -1;
    completion_confirm_count_ = 0;
    ++constraint_epoch_;
    publishStatus("房间探索完成并释放区域锁：region=" +
                  std::to_string(completed));
  }

  void publishStatus(const std::string& value) {
    std_msgs::String message;
    message.data = value;
    status_publisher_.publish(message);
  }

  void publishState(const ros::Time& now, const bool topology_valid,
                    const std::size_t raw_count,
                    const std::size_t allowed_count,
                    const std::size_t room_frontier_count,
                    const double effective_gain) {
    ExplorationRegionState message;
    message.header.stamp = now;
    if (topology_valid) {
      message.header.frame_id =
          labels_[static_cast<std::size_t>(active_floor_)]->header.frame_id;
    }
    message.state = state_;
    message.constraint_epoch = constraint_epoch_;
    message.floor_id = active_floor_;
    message.current_region_id = current_region_id_;
    message.locked_region_id = locked_region_id_;
    const auto& completed =
        completed_rooms_[static_cast<std::size_t>(active_floor_)];
    message.completed_room_ids.assign(completed.begin(), completed.end());
    std::sort(message.completed_room_ids.begin(),
              message.completed_room_ids.end());
    message.raw_candidate_count = static_cast<std::uint32_t>(raw_count);
    message.allowed_candidate_count =
        static_cast<std::uint32_t>(allowed_count);
    message.room_frontier_count =
        static_cast<std::uint32_t>(room_frontier_count);
    message.effective_remaining_gain = effective_gain;
    message.completion_confirm_count =
        static_cast<std::uint32_t>(completion_confirm_count_);
    message.topology_valid = topology_valid;
    state_publisher_.publish(message);
  }

  void publishVisualization(const ros::Time& now, const bool topology_valid,
                            const std::size_t allowed_count) {
    visualization_msgs::MarkerArray output;
    visualization_msgs::Marker clear;
    clear.action = visualization_msgs::Marker::DELETEALL;
    clear.pose.orientation.w = 1.0;
    output.markers.push_back(clear);
    if (!topology_valid) {
      marker_publisher_.publish(output);
      return;
    }

    const auto& graph = *graphs_[static_cast<std::size_t>(active_floor_)];
    const int display_region = locked_region_id_ > 0
                                   ? locked_region_id_
                                   : current_region_id_;
    for (const auto& node : graph.regions) {
      if (node.region_id != display_region) continue;
      visualization_msgs::Marker text;
      text.header.stamp = now;
      text.header.frame_id = graph.header.frame_id;
      text.ns = "exploration_region_state";
      text.id = 0;
      text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::Marker::ADD;
      text.pose.position = node.centroid;
      text.pose.position.z += 0.75;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.32;
      text.color.a = 1.0;
      text.color.r = state_ == State::ROOM_LOCKED ? 1.0f : 0.2f;
      text.color.g = state_ == State::TOPOLOGY_HOLD ? 0.2f : 1.0f;
      text.color.b = state_ == State::FREE_EXPLORE ? 1.0f : 0.2f;
      const std::string state_name =
          state_ == State::ROOM_LOCKED
              ? "ROOM_LOCKED"
              : state_ == State::TOPOLOGY_HOLD ? "TOPOLOGY_HOLD"
                                                : "FREE_EXPLORE";
      text.text = state_name + " R" + std::to_string(display_region) +
                  " E" + std::to_string(constraint_epoch_) +
                  "\nallowed=" + std::to_string(allowed_count) +
                  " complete=" +
                  std::to_string(completion_confirm_count_) + "/" +
                  std::to_string(room_completion_confirm_cycles_);
      output.markers.push_back(std::move(text));
      break;
    }

    int marker_id = 100;
    const auto& completed =
        completed_rooms_[static_cast<std::size_t>(active_floor_)];
    for (const auto& node : graph.regions) {
      if (completed.count(node.region_id) == 0U) continue;
      visualization_msgs::Marker marker;
      marker.header.stamp = now;
      marker.header.frame_id = graph.header.frame_id;
      marker.ns = "completed_exploration_rooms";
      marker.id = marker_id++;
      marker.type = visualization_msgs::Marker::SPHERE;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.position = node.centroid;
      marker.pose.position.z += 0.18;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = 0.45;
      marker.scale.y = 0.45;
      marker.scale.z = 0.12;
      marker.color.r = 0.2f;
      marker.color.g = 1.0f;
      marker.color.b = 0.2f;
      marker.color.a = 0.75f;
      output.markers.push_back(std::move(marker));
    }
    marker_publisher_.publish(output);
  }

  void timerCallback(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    const bool topology_valid = topologyValid(active_floor_);

    if (!topology_valid &&
        (state_ == State::ROOM_LOCKED || state_ == State::TOPOLOGY_HOLD)) {
      enterTopologyHold();
    } else if (topology_valid && state_ == State::TOPOLOGY_HOLD) {
      resumeRoom(now);
    }

    current_region_id_ = -1;
    if (topology_valid) currentRobotRegion(active_floor_, &current_region_id_);

    if (state_ == State::FREE_EXPLORE && topology_valid) {
      const bool is_room =
          regionType(current_region_id_, active_floor_) ==
          competition_topology::RegionNode::REGION_ROOM;
      const bool completed =
          completed_rooms_[static_cast<std::size_t>(active_floor_)].count(
              current_region_id_) > 0U;
      if (is_room && !completed) {
        if (entry_region_id_ == current_region_id_) {
          ++entry_confirm_count_;
        } else {
          entry_region_id_ = current_region_id_;
          entry_confirm_count_ = 1;
        }
        if (entry_confirm_count_ >= room_entry_confirm_cycles_)
          enterRoom(current_region_id_, now);
      } else {
        entry_region_id_ = -1;
        entry_confirm_count_ = 0;
      }
    }

    ViewpointCandidateArray filtered;
    if (raw_candidates_ != nullptr) filtered.header = raw_candidates_->header;
    filtered.constraint_epoch = constraint_epoch_;
    filtered.floor_id = active_floor_;
    std::size_t raw_count = 0U;
    std::size_t room_frontier_count = 0U;
    double effective_gain = 0.0;
    std::unordered_map<std::uint64_t, double> gain_by_frontier;

    if (candidateFresh(now)) {
      raw_count = raw_candidates_->candidates.size();
      for (const auto& raw : raw_candidates_->candidates) {
        auto candidate = raw;
        if (topology_valid) {
          candidate.viewpoint_region_id =
              regionAt(candidate.pose.position, active_floor_);
          candidate.target_region_id =
              regionAt(candidate.frontier_anchor, active_floor_);
          if (candidate.target_region_id <= 0)
            candidate.target_region_id = candidate.viewpoint_region_id;
        }

        bool allowed = state_ != State::TOPOLOGY_HOLD;
        if (state_ == State::ROOM_LOCKED) {
          allowed = candidate.viewpoint_region_id == locked_region_id_ &&
                    candidate.target_region_id == locked_region_id_;
          if (candidate.target_region_id == locked_region_id_) {
            auto& gain = gain_by_frontier[candidate.frontier_id];
            gain = std::max(gain, std::max(0.0, candidate.local_gain));
          }
        } else if (state_ == State::FREE_EXPLORE && topology_valid) {
          const auto& completed =
              completed_rooms_[static_cast<std::size_t>(active_floor_)];
          if (exclude_completed_rooms_from_exploration_ &&
              completed.count(candidate.target_region_id) > 0U)
            allowed = false;
        }
        if (allowed) filtered.candidates.push_back(std::move(candidate));
      }
    }
    for (const auto& item : gain_by_frontier) effective_gain += item.second;

    if (state_ == State::ROOM_LOCKED && frontierFresh(now) && topology_valid) {
      std::unordered_set<std::uint64_t> room_frontiers;
      for (std::size_t i = 0; i < frontiers_->poses.size(); ++i) {
        if (regionAt(frontiers_->poses[i].position, active_floor_) ==
            locked_region_id_) {
          room_frontiers.insert(static_cast<std::uint64_t>(i));
        }
      }
      room_frontier_count = room_frontiers.size();
    }

    if (state_ == State::ROOM_LOCKED) {
      const bool observation_ready =
          candidateFresh(now) && frontierFresh(now) && statsFreshForLock(now);
      const bool minimum_time_met =
          !lock_started_.isZero() &&
          (now - lock_started_).toSec() >= minimum_room_lock_time_;
      const bool completion_evidence =
          observation_ready && minimum_time_met &&
          room_frontier_count <=
              static_cast<std::size_t>(room_frontier_threshold_) &&
          filtered.candidates.empty() &&
          stats_->feasible_candidate_count == 0U &&
          effective_gain <= completion_gain_threshold_;
      completion_confirm_count_ = completion_evidence
                                      ? completion_confirm_count_ + 1
                                      : 0;
      if (completion_confirm_count_ >= room_completion_confirm_cycles_) {
        completeRoom();
      }
    } else {
      completion_confirm_count_ = 0;
    }

    // Re-filter immediately after a completion transition so a target in the
    // just-completed room cannot leak into the new epoch for one update.
    if (state_ == State::FREE_EXPLORE && topology_valid &&
        exclude_completed_rooms_from_exploration_) {
      const auto& completed =
          completed_rooms_[static_cast<std::size_t>(active_floor_)];
      filtered.candidates.erase(
          std::remove_if(
              filtered.candidates.begin(), filtered.candidates.end(),
              [&completed](const ViewpointCandidate& candidate) {
                return completed.count(candidate.target_region_id) > 0U;
              }),
          filtered.candidates.end());
    }

    filtered.constraint_epoch = constraint_epoch_;
    filtered.floor_id = active_floor_;
    publishState(now, topology_valid, raw_count, filtered.candidates.size(),
                 room_frontier_count, effective_gain);
    // Publish the new constraint epoch before candidates that carry it. This
    // prevents the evaluator from accepting a room-filtered set under the
    // previous FREE_EXPLORE epoch.
    filtered_candidate_publisher_.publish(filtered);
    geometry_msgs::PoseArray filtered_poses;
    filtered_poses.header = filtered.header;
    filtered_poses.poses.reserve(filtered.candidates.size());
    for (const auto& candidate : filtered.candidates)
      filtered_poses.poses.push_back(candidate.pose);
    filtered_viewpoint_publisher_.publish(filtered_poses);
    publishVisualization(now, topology_valid, filtered.candidates.size());
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ros::Subscriber raw_candidate_subscriber_;
  ros::Subscriber frontier_subscriber_;
  ros::Subscriber stats_subscriber_;
  ros::Subscriber floor_subscriber_;
  std::vector<ros::Subscriber> label_subscribers_;
  std::vector<ros::Subscriber> graph_subscribers_;
  ros::Publisher filtered_candidate_publisher_;
  ros::Publisher filtered_viewpoint_publisher_;
  ros::Publisher state_publisher_;
  ros::Publisher status_publisher_;
  ros::Publisher marker_publisher_;
  ros::Timer timer_;

  std::array<competition_topology::RegionLabelMap::ConstPtr, 3> labels_;
  std::array<competition_topology::RegionGraph::ConstPtr, 3> graphs_;
  std::array<std::unordered_set<int>, 3> completed_rooms_;
  ViewpointCandidateArray::ConstPtr raw_candidates_;
  geometry_msgs::PoseArray::ConstPtr frontiers_;
  RegionExplorationStats::ConstPtr stats_;

  std::uint8_t state_ = State::FREE_EXPLORE;
  std::uint64_t constraint_epoch_ = 0;
  int active_floor_ = 0;
  int current_region_id_ = -1;
  int locked_region_id_ = -1;
  int entry_region_id_ = -1;
  int entry_confirm_count_ = 0;
  int completion_confirm_count_ = 0;
  ros::Time lock_started_;

  double update_rate_ = 2.0;
  double candidate_maximum_age_ = 2.0;
  double region_lookup_radius_ = 0.30;
  int room_entry_confirm_cycles_ = 3;
  double minimum_room_lock_time_ = 5.0;
  int room_completion_confirm_cycles_ = 5;
  int room_frontier_threshold_ = 0;
  double completion_gain_threshold_ = 0.10;
  bool exclude_completed_rooms_from_exploration_ = true;
  bool allow_navigation_through_completed_rooms_ = true;
  double stats_maximum_age_ = 3.0;

  std::string base_frame_;
  std::string raw_candidate_topic_;
  std::string filtered_candidate_topic_;
  std::string filtered_viewpoint_topic_;
  std::string frontier_topic_;
  std::string state_topic_;
  std::string status_topic_;
  std::string marker_topic_;
  std::string stats_topic_;
  std::string active_floor_topic_;
  std::string floor_0_region_label_topic_;
  std::string floor_1_region_label_topic_;
  std::string floor_2_region_label_topic_;
  std::string floor_0_region_graph_topic_;
  std::string floor_1_region_graph_topic_;
  std::string floor_2_region_graph_topic_;
};

}  // namespace competition_exploration

int main(int argc, char** argv) {
  ros::init(argc, argv, "competition_exploration_region_fsm");
  competition_exploration::ExplorationRegionFsm node;
  ros::spin();
  return 0;
}
