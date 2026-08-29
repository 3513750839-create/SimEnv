
#include <plan_manage/scan_replan_fsm.h>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace
{
  double normalizeAngle(const double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  std::string shellQuote(const std::string &value)
  {
    std::string quoted = "'";
    for (const char c : value)
    {
      if (c == '\'')
        quoted += "'\\''";
      else
        quoted += c;
    }
    quoted += "'";
    return quoted;
  }
} // namespace

namespace scan_planner
{

  void SCANReplanFSM::init(ros::NodeHandle &nh)
  {
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    reference_switch_pending_ = false;
    have_completed_planar_goal_ = false;
    rviz_height_ready_ = false;
    execution_frozen_ = false;
    require_heading_alignment_ = false;
    heading_alignment_active_ = false;
    alignment_release_replan_pending_ = false;
    pending_alignment_path_valid_ = false;
    heading_alignment_request_valid_ = false;
    heading_alignment_blocked_ = false;
    heading_alignment_goal_.setZero();
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = ros::Time::now();
    last_replan_attempt_time_ = ros::Time(0);
    stationary_since_ = ros::Time(0);
    progress_anchor_time_ = ros::Time(0);

    /*  fsm param  */
    nh.param("fsm/navi_mode", navi_mode_, -1);
    nh.param("fsm/thresh_replan", replan_thresh_, -1.0);
    nh.param("fsm/thresh_no_replan", no_replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizon_, -1.0);
    nh.param("fsm/emergency_time_", emergency_time_, 1.0);
    nh.param("fsm/reanchor_tracking_error", reanchor_tracking_error_, 0.15);
    nh.param("fsm/new_goal_distance_threshold",
             new_goal_distance_threshold_, 0.10);
    nh.param("fsm/reference_path_min_update_interval",
             reference_path_min_update_interval_, 0.50);
    nh.param("fsm/replan_retry_interval", replan_retry_interval_, 0.20);
    nh.param("fsm/planar_goal_tolerance", planar_goal_tolerance_, 0.15);
    nh.param("fsm/initial_heading_max_error",
             initial_heading_max_error_, 0.44);
    nh.param("fsm/initial_heading_lookahead",
             initial_heading_lookahead_, 0.60);
    nh.param("fsm/initial_heading_clearance",
             initial_heading_clearance_, 0.45);
    nh.param("fsm/initial_heading_path_blend",
             initial_heading_path_blend_, 0.20);
    nh.param("fsm/initial_heading_min_speed",
             initial_heading_min_speed_, 0.20);
    nh.param("fsm/stationary_start_speed_threshold",
             stationary_start_speed_threshold_, 0.08);
    nh.param("fsm/moving_speed_threshold", moving_speed_threshold_, 0.12);
    nh.param("fsm/stationary_confirm_time", stationary_confirm_time_, 0.40);
    nh.param("fsm/no_progress_distance", no_progress_distance_, 0.05);
    nh.param("fsm/no_progress_time", no_progress_time_, 1.0);
    nh.param("fsm/low_speed_initial_tangent_error",
             low_speed_initial_tangent_error_, 1.50);
    nh.param("fsm/path_initial_tangent_error",
             path_initial_tangent_error_, 0.52);
    nh.param("fsm/previous_trajectory_max_tracking_error",
             previous_trajectory_max_tracking_error_, 0.20);
    nh.param("fsm/rotation_collision_sample_angle",
             rotation_collision_sample_angle_, 0.087266463);
    nh.param("fsm/maximum_initial_tangent_error",
             maximum_initial_tangent_error_, 1.22);
    nh.param("fsm/initial_tangent_check_time",
             initial_tangent_check_time_, 0.60);
    nh.param("fsm/keep_previous_trajectory_min_remaining",
             keep_previous_trajectory_min_remaining_, 0.25);
    nh.param("fsm/reference_path_fallback_enabled",
             reference_path_fallback_enabled_, true);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/max_replan_fail_count", max_replan_fail_count_, 1000);
    nh.param("fsm/actual_collision_confirm_cycles",
             actual_collision_confirm_cycles_, 2);
    actual_collision_confirm_cycles_ =
        std::max(1, actual_collision_confirm_cycles_);
    nh.param("grid_map/obstacles_inflation_z_up", self_inflation_z_up_, 0.0);
    nh.param("grid_map/obstacles_inflation_z_down", self_inflation_z_down_, 0.0);
    nh.param("grid_map/double_cylinder_radius", self_double_cylinder_radius_, 0.0);
    nh.param("grid_map/double_cylinder_offset", self_double_cylinder_offset_, 0.0);
    nh.param("grid_map/collision_double_cylinder_radius",
             self_collision_double_cylinder_radius_, 0.17);
    nh.param("grid_map/rectangular_footprint", self_rectangular_footprint_, true);
    nh.param("grid_map/footprint_half_length", self_footprint_half_length_, 0.27);
    nh.param("grid_map/footprint_half_width", self_footprint_half_width_, 0.145);
    nh.param("grid_map/footprint_padding", self_footprint_padding_, 0.03);
    nh.param("grid_map/frame_id", self_inflation_frame_id_, std::string("world"));

    if (!std::isfinite(reanchor_tracking_error_) || reanchor_tracking_error_ < 0.0)
      reanchor_tracking_error_ = 0.15;
    if (!std::isfinite(new_goal_distance_threshold_) ||
        new_goal_distance_threshold_ < 0.0)
      new_goal_distance_threshold_ = 0.10;
    reference_path_min_update_interval_ =
        std::max(0.0, reference_path_min_update_interval_);
    replan_retry_interval_ = std::max(0.02, replan_retry_interval_);
    planar_goal_tolerance_ = std::max(0.03, planar_goal_tolerance_);
    initial_heading_max_error_ =
        std::max(0.0, std::min(M_PI_2, initial_heading_max_error_));
    initial_heading_lookahead_ = std::max(0.10, initial_heading_lookahead_);
    initial_heading_clearance_ = std::max(0.10, initial_heading_clearance_);
    initial_heading_path_blend_ =
        std::max(0.0, std::min(1.0, initial_heading_path_blend_));
    initial_heading_min_speed_ = std::max(0.0, initial_heading_min_speed_);
    stationary_start_speed_threshold_ = std::max(
        0.01, stationary_start_speed_threshold_);
    moving_speed_threshold_ = std::max(
        stationary_start_speed_threshold_, moving_speed_threshold_);
    stationary_confirm_time_ = std::max(0.10, stationary_confirm_time_);
    no_progress_distance_ = std::max(0.01, no_progress_distance_);
    no_progress_time_ = std::max(0.20, no_progress_time_);
    maximum_initial_tangent_error_ = std::max(
        0.35, std::min(M_PI_2, maximum_initial_tangent_error_));
    low_speed_initial_tangent_error_ = std::max(
        maximum_initial_tangent_error_,
        std::min(M_PI_2, low_speed_initial_tangent_error_));
    path_initial_tangent_error_ = std::max(
        0.15, std::min(maximum_initial_tangent_error_,
                       path_initial_tangent_error_));
    previous_trajectory_max_tracking_error_ = std::max(
        0.05, previous_trajectory_max_tracking_error_);
    rotation_collision_sample_angle_ = std::max(
        0.017453293, std::min(0.261799388,
                             rotation_collision_sample_angle_));
    initial_tangent_check_time_ = std::max(0.10, initial_tangent_check_time_);
    keep_previous_trajectory_min_remaining_ = std::max(
        0.05, keep_previous_trajectory_min_remaining_);

    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      const std::string keypoints_yaml = "\"$(rospack find scan_planner)/../../../tools/keypoint.yaml\"";
      const std::string load_keypoints_cmd =
          "rosparam load " + keypoints_yaml + " " + shellQuote(nh.getNamespace());
      if (std::system(load_keypoints_cmd.c_str()) != 0)
      {
        ROS_ERROR("[SCANReplanFSM] Failed to load keypoints_yaml: tools/keypoint.yaml");
        ros::shutdown();
        return;
      }

      nh.param("fsm/waypoint_num", waypoint_num_, -1);

      if (waypoint_num_ <= 0)
      {
        ROS_ERROR("[SCANReplanFSM] navi_mode=2 requires keypoints_yaml with fsm/waypoint_num and fsm/waypoint{i}_{x,y,z}.");
        ros::shutdown();
        return;
      }
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        nh.param("fsm/waypoint" + to_string(i) + "_x", preset_waypoints_[i](0), -1.0);
        nh.param("fsm/waypoint" + to_string(i) + "_y", preset_waypoints_[i](1), -1.0);
        nh.param("fsm/waypoint" + to_string(i) + "_z", preset_waypoints_[i](2), -1.0);
      }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);

    /* callback */
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &SCANReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &SCANReplanFSM::checkCollisionCallback, this);

    std::string body_pose_topic;
    ros::param::param<std::string>("/body_pose_topic", body_pose_topic, std::string("/quad_0/body_pose"));
    odom_sub_ = nh.subscribe(body_pose_topic, 1, &SCANReplanFSM::odometryCallback, this);
    execution_frozen_sub_ = nh.subscribe("/planning/execution_frozen", 10,
                                         &SCANReplanFSM::executionFrozenCallback, this);
    heading_alignment_sub_ = nh.subscribe(
        "/competition_navigation/require_heading_alignment", 2,
        &SCANReplanFSM::headingAlignmentCallback, this);
    heading_alignment_active_sub_ = nh.subscribe(
        "/planning/heading_alignment_active", 2,
        &SCANReplanFSM::headingAlignmentActiveCallback, this);
    reset_sub_ = nh.subscribe("/planning/reset", 2,
                              &SCANReplanFSM::resetCallback, this);
    trajectory_reset_sub_ = nh.subscribe(
        "/planning/reset_trajectory", 2,
        &SCANReplanFSM::trajectoryResetCallback, this);
    force_replan_sub_ = nh.subscribe("/planning/force_replan", 2,
                                     &SCANReplanFSM::forceReplanCallback,
                                     this);
    std::string cancel_goal_topic;
    nh.param("cancel_goal_topic", cancel_goal_topic,
             std::string("/competition_navigation/cancel_goal"));
    cancel_goal_sub_ = nh.subscribe(
        cancel_goal_topic, 2,
        &SCANReplanFSM::cancelGoalCallback, this);

    bspline_pub_ = nh.advertise<scan_planner::Bspline>("/planning/bspline", 10);
    data_disp_pub_ = nh.advertise<scan_planner::DataDisp>("/planning/data_display", 100);
    self_inflation_pub_ = nh.advertise<visualization_msgs::Marker>("self_inflation", 10, true);
    planning_status_pub_ =
        nh.advertise<std_msgs::String>("/planning/status", 10, true);
    trajectory_reset_pub_ =
        nh.advertise<std_msgs::Empty>("/planning/reset_trajectory", 2, false);
    publishPlanningStatus("WAITING_FOR_ODOMETRY");

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
      goal_sub_ = nh.subscribe("/move_base_simple/goal", 1, &SCANReplanFSM::rvizGoalCallback, this);
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      ros::Duration(1.0).sleep();
      while (ros::ok() && !have_odom_)
        ros::spinOnce();
      planGlobalTrajbyGivenWps();
    }
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = nh.subscribe("/initial_path", 1, &SCANReplanFSM::pathCallback, this);
    else
      cout << "Wrong navi_mode_ value! navi_mode_=" << navi_mode_ << endl;
  }

  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory to first preset waypoint!");
    }
  }

  void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::PoseStampedConstPtr &msg)
  {
    if (!msg)
      return;

    if (!rviz_height_ready_)
    {
      ROS_WARN("[SCANReplanFSM] Ignore RViz goal before receiving initial body pose.");
      return;
    }

    nav_msgs::PathPtr path(new nav_msgs::Path);
    path->header = msg->header;
    path->poses.push_back(*msg);
    waypointCallback(path);
  }

  void SCANReplanFSM::waypointCallback(const nav_msgs::PathConstPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      ROS_WARN_THROTTLE(1.0, "[waypointCallback] Empty waypoint message, ignore.");
      return;
    }

    if (msg->poses[0].pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, rviz_goal_height_;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
      success = adjustGlobalTargetIfOccupied();

    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
  }

  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    if (waypoints.size() < 2)
    {
      ROS_WARN("[planGlobalTrajByWaypoints] Reference path requires at least two points.");
      return false;
    }

    end_pt_ = waypoints.back();
    std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

    for (size_t i = 0; i < waypoints.size(); i++)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    bool success = planner_manager_->planGlobalTrajWaypoints(
        waypoints.front(),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        reference_waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      ROS_ERROR("Unable to generate global trajectory from waypoints!");
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool SCANReplanFSM::planNextWaypoint()
  {
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      ROS_WARN("[navi_mode=%d] No active waypoint to plan.", navi_mode_);
      return false;
    }

    end_pt_ = active_waypoints_[current_wp_];
    setStartStateFromOdomOrCurrentTraj();

    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      ROS_ERROR("[navi_mode=%d] Unable to generate trajectory to waypoint %d.", navi_mode_, current_wp_ + 1);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    ROS_INFO("[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f].",
             navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ = map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt));
    if (final_occ <= 0)
      return true;

    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        ROS_WARN("[global target] Target [%.2f, %.2f, %.2f] is occupied; use backward collision-free point [%.2f, %.2f, %.2f].",
                 raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    ROS_ERROR("[global target] Target is occupied, and no collision-free point was found along the global trajectory.");
    return false;
  }

  void SCANReplanFSM::pathCallback(const nav_msgs::PathConstPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      // An empty reference path is the explicit cancellation propagated by
      // An upstream path adapter.  Ignoring it leaves the previous
      // target and B-spline active and can drive the robot toward an old goal.
      clearNavigationState(false, "TARGET_CANCELLED");
      // Stop the controller even when an empty /initial_path was published
      // directly rather than through an upstream path adapter.
      trajectory_reset_pub_.publish(std_msgs::Empty());
      ROS_WARN_THROTTLE(
          1.0,
          "[pathCallback] Empty /initial_path accepted as target cancellation.");
      return;
    }

    if (!have_odom_)
    {
      ROS_WARN_THROTTLE(1.0, "[pathCallback] No odometry yet, cannot plan global trajectory.");
      return;
    }

    // /initial_path carries floor/map display height.  SCAN commands only
    // planar motion, so anchor the accepted route to the current A1
    // body-centre slice instead of adding body_height a second time.
    const double planar_z = odom_pos_.z();
    const Eigen::Vector3d requested_end(
        msg->poses.back().pose.position.x,
        msg->poses.back().pose.position.y,
        planar_z);

    const bool new_heading_alignment_request =
        require_heading_alignment_ &&
        (!heading_alignment_request_valid_ ||
         (requested_end.head<2>() - heading_alignment_goal_).norm() >
             new_goal_distance_threshold_);
    if (new_heading_alignment_request)
    {
      heading_alignment_goal_ = requested_end.head<2>();
      heading_alignment_request_valid_ = true;
      publishPlanningStatus("HEADING_ALIGNMENT_REQUESTED");
    }

    // The global planner can keep publishing its final, one-point path after
    // the A1 has arrived. Remember that completed XY goal so the periodic
    // refresh cannot reactivate a zero-length SCAN planning request.
    if (have_completed_planar_goal_ &&
        (requested_end.head<2>() - completed_planar_goal_).norm() <=
            new_goal_distance_threshold_ &&
        (odom_pos_.head<2>() - completed_planar_goal_).norm() <=
            planar_goal_tolerance_)
    {
      ROS_DEBUG_THROTTLE(
          1.0,
          "[pathCallback] Ignore repeated path for the completed planar goal.");
      return;
    }

    if (have_completed_planar_goal_)
      have_completed_planar_goal_ = false;

    if ((requested_end.head<2>() - odom_pos_.head<2>()).norm() <=
        planar_goal_tolerance_)
    {
      end_pt_ = requested_end;
      completePlanarGoal("PATH_CALLBACK");
      return;
    }

    const bool new_goal = !have_target_ ||
        (requested_end.head<2>() - end_pt_.head<2>()).norm() >
            new_goal_distance_threshold_;

    // Once the controller has entered rotate-only alignment, the accepted
    // B-spline is deliberately frozen.  Rebuilding a B-spline for every
    // /initial_path update during that turn creates an optimizer storm from
    // an intentionally stationary start state.  Keep only the newest path;
    // it will be consumed once, from truth odometry, after yaw is released.
    if (heading_alignment_active_ && have_target_)
    {
      pending_alignment_path_ = *msg;
      pending_alignment_path_valid_ = true;
      publishPlanningStatus(new_goal
                                ? "HEADING_ALIGNMENT_NEW_PATH_PENDING"
                                : "HEADING_ALIGNMENT_PATH_REFRESH_PENDING");
      ROS_INFO_THROTTLE(
          1.0,
          "[pathCallback] Cache latest reference while rotate-only alignment is active; defer local optimization until alignment completes.");
      return;
    }

    // Direct goal sources may refresh the moving-start reference at a high rate.
    // Rebuilding the global polynomial on every refresh makes the local
    // B-spline tangent move even when the route and goal are unchanged.
    // Keep immediate response for a genuinely new goal, but rate-limit the
    // ordinary same-goal refreshes.
    const ros::Time now = ros::Time::now();
    if (!new_goal && !last_reference_path_accept_time_.isZero())
    {
      const double elapsed = (now - last_reference_path_accept_time_).toSec();
      if (elapsed >= 0.0 && elapsed < reference_path_min_update_interval_)
      {
        ROS_DEBUG_THROTTLE(
            1.0,
            "[pathCallback] Suppress high-rate refresh of the same reference path.");
        return;
      }
    }

    trigger_ = true;
    end_pt_ = requested_end;

    // Keep the incoming route geometry dense.  This is the authoritative
    // topological reference used by local-target selection; it must retain
    // doorways and obstacle-corner bends that a smooth polynomial may cut.
    std::vector<Eigen::Vector3d> dense_reference;
    dense_reference.reserve(msg->poses.size());
    constexpr double duplicate_distance = 0.02;
    for (const auto &pose_stamped : msg->poses)
    {
      Eigen::Vector3d point;
      point(0) = pose_stamped.pose.position.x;
      point(1) = pose_stamped.pose.position.y;
      point(2) = planar_z;
      if (dense_reference.empty() ||
          (point.head<2>() -
           dense_reference.back().head<2>()).norm() >= duplicate_distance)
        dense_reference.push_back(point);
    }
    if (dense_reference.size() < 2)
    {
      ROS_ERROR("[SCAN reference] Incoming path has fewer than two distinct XY points.");
      if (new_goal)
      {
        clearNavigationState(false, "REFERENCE_PATH_REJECTED");
        trajectory_reset_pub_.publish(std_msgs::Empty());
      }
      return;
    }

    // A target can remain numerically unchanged while the global planner
    // selects a different branch around an obstacle. Treat a material change
    // of the first route tangent as a task/route switch too; otherwise the
    // old local B-spline may keep driving along the previous branch for a
    // replan cycle.
    bool route_switch = new_goal;
    if (!route_switch && reference_waypoints_.size() >= 2)
    {
      const Eigen::Vector2d old_tangent =
          reference_waypoints_[1].head<2>() -
          reference_waypoints_[0].head<2>();
      const Eigen::Vector2d new_tangent =
          dense_reference[1].head<2>() -
          dense_reference[0].head<2>();
      if (old_tangent.norm() > 1e-3 && new_tangent.norm() > 1e-3)
      {
        const double cosine = std::max(
            -1.0, std::min(1.0,
                           old_tangent.normalized().dot(
                               new_tangent.normalized())));
        route_switch = std::acos(cosine) > 25.0 * M_PI / 180.0;
      }
    }

    // The min-snap trajectory is retained only as a timing and initialization
    // aid.  Give it a compact waypoint set, but preserve significant corners
    // even when they are closer than the ordinary spacing threshold.
    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(dense_reference.size());
    waypoints.push_back(dense_reference.front());
    constexpr double ordinary_spacing = 0.50;
    constexpr double corner_min_spacing = 0.10;
    constexpr double corner_angle_threshold = 10.0 * M_PI / 180.0;
    for (std::size_t index = 1; index + 1 < dense_reference.size(); ++index)
    {
      const Eigen::Vector2d incoming =
          dense_reference[index].head<2>() -
          dense_reference[index - 1].head<2>();
      const Eigen::Vector2d outgoing =
          dense_reference[index + 1].head<2>() -
          dense_reference[index].head<2>();
      double corner_angle = 0.0;
      if (incoming.norm() > 1e-6 && outgoing.norm() > 1e-6)
      {
        const double cosine = std::max(
            -1.0, std::min(1.0,
                           incoming.normalized().dot(outgoing.normalized())));
        corner_angle = std::acos(cosine);
      }

      const double distance_from_last =
          (dense_reference[index].head<2>() -
           waypoints.back().head<2>()).norm();
      const bool ordinary_sample = distance_from_last >= ordinary_spacing;
      const bool corner_sample =
          corner_angle >= corner_angle_threshold &&
          distance_from_last >= corner_min_spacing;
      if (ordinary_sample || corner_sample)
        waypoints.push_back(dense_reference[index]);
    }
    if ((dense_reference.back().head<2>() -
         waypoints.back().head<2>()).norm() > 1e-6)
      waypoints.push_back(dense_reference.back());

    bool success = planGlobalTrajByWaypoints(waypoints);

    if (success)
    {
      reference_waypoints_ = dense_reference;
      rebuildReferenceArcLengths();
      last_reference_path_accept_time_ = now;
      if (route_switch)
      {
        // The next B-spline belongs to a different navigation task. Do not
        // let a local optimizer failure silently keep the previous task's
        // trajectory alive.
        reference_switch_pending_ = true;
        ROS_WARN_STREAM(
            "[SCAN task switch] accepted new navigation goal; next local "
            "trajectory will start from truth state and cannot fall back to "
            "the previous task trajectory.");
      }
      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
      {
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      }
      else if (exec_state_ == EXEC_TRAJ)
      {
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      ROS_INFO("==========================================\n");
    }
    else
    {
      ROS_ERROR("❌ Unable to generate global trajectory!");
      if (new_goal)
      {
        // Never continue toward the previous target after accepting a
        // geometrically different reference whose SCAN global trajectory
        // failed. The external planner will retry the current accepted goal.
        clearNavigationState(false, "REFERENCE_PATH_REJECTED");
        trajectory_reset_pub_.publish(std_msgs::Empty());
      }
      else
      {
        // A periodic refresh of the same goal may fail transiently. Preserve
        // the last executable B-spline in that case, matching the local
        // optimizer's fail-safe policy.
        publishPlanningStatus("LOCAL_PLAN_FAILED");
      }
    }
  }

  void SCANReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      ROS_INFO("[SCANReplanFSM] Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    const ros::Time now = ros::Time::now();
    const double planar_speed = odom_vel_.head<2>().norm();
    if (planar_speed <= stationary_start_speed_threshold_)
    {
      if (stationary_since_.isZero() || now < stationary_since_)
        stationary_since_ = now;
    }
    else
    {
      stationary_since_ = ros::Time(0);
    }

    if (progress_anchor_time_.isZero() || now < progress_anchor_time_)
    {
      progress_anchor_time_ = now;
      progress_anchor_position_ = odom_pos_.head<2>();
    }
    else if ((odom_pos_.head<2>() - progress_anchor_position_).norm() >=
             no_progress_distance_)
    {
      progress_anchor_time_ = now;
      progress_anchor_position_ = odom_pos_.head<2>();
    }

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
    publishSelfInflationMarker();
  }

  void SCANReplanFSM::executionFrozenCallback(const std_msgs::BoolConstPtr &msg)
  {
    if (msg == nullptr)
      return;
    execution_frozen_ = msg->data;
  }

  void SCANReplanFSM::headingAlignmentCallback(
      const std_msgs::BoolConstPtr &msg)
  {
    if (msg == nullptr) return;
    require_heading_alignment_ = msg->data;
    if (!require_heading_alignment_)
      heading_alignment_request_valid_ = false;
  }

  void SCANReplanFSM::headingAlignmentActiveCallback(
      const std_msgs::BoolConstPtr &msg)
  {
    if (msg == nullptr)
      return;

    if (msg->data)
    {
      if (!heading_alignment_active_)
      {
        heading_alignment_active_ = true;
        publishPlanningStatus("HEADING_ALIGNMENT_ROTATE_ONLY");
        ROS_INFO("[SCANReplanFSM] enter rotate-only alignment; pause local B-spline optimization.");
      }
      return;
    }

    if (!heading_alignment_active_)
      return;

    // The controller has completed its in-place alignment.  The next
    // planning cycle must start from the real odometry state instead of
    // reusing the pre-rotation derivatives.
    heading_alignment_active_ = false;
    alignment_release_replan_pending_ = true;
    require_heading_alignment_ = false;
    heading_alignment_request_valid_ = false;
    publishPlanningStatus("HEADING_ALIGNMENT_COMPLETED_REPLAN");
    ROS_INFO("[SCANReplanFSM] rotate-only alignment released; schedule one truth-anchored replan.");
  }

  void SCANReplanFSM::forceReplanCallback(const std_msgs::EmptyConstPtr &)
  {
    if (!have_odom_ || !have_target_ || exec_state_ == EMERGENCY_STOP)
      return;

    // The controller publishes the recovery request at the alignment handoff.
    // Depending on ROS callback ordering it can arrive just before the
    // execution_frozen=false message.  Defer it instead of running the
    // optimizer against the still-frozen pre-rotation trajectory.
    if (heading_alignment_active_)
    {
      alignment_release_replan_pending_ = true;
      publishPlanningStatus("HEADING_ALIGNMENT_REPLAN_DEFERRED");
      ROS_INFO_THROTTLE(
          1.0,
          "[SCANReplanFSM] defer force-replan until rotate-only alignment is released.");
      return;
    }

    replan_fail_count_ = 0;
    last_replan_attempt_time_ = ros::Time(0);
    publishPlanningStatus("REPLAN_REQUESTED");
    if (exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ)
    {
      changeFSMExecState(REPLAN_TRAJ, "CONTROLLER_RECOVERY");
      ROS_WARN("[SCANReplanFSM] controller requested a truth-anchored trajectory recovery.");
    }
    else if (exec_state_ == WAIT_TARGET || exec_state_ == GEN_NEW_TRAJ)
    {
      changeFSMExecState(GEN_NEW_TRAJ, "CONTROLLER_RECOVERY");
      ROS_WARN("[SCANReplanFSM] controller requested a new truth-anchored trajectory.");
    }
  }

  void SCANReplanFSM::resetCallback(const std_msgs::EmptyConstPtr &)
  {
    if (have_odom_ && have_target_ &&
        navi_mode_ == NAVI_MODE::REFERENCE_PATH &&
        reference_waypoints_.size() >= 2)
    {
      // A local-map recovery is not a target cancellation.  Preserve the
      // accepted global reference so SCAN can rebuild a temporary trajectory
      // from it as soon as the local map has refilled.
      if (planner_manager_ && planner_manager_->grid_map_)
        planner_manager_->grid_map_->resetBuffer();
      planner_manager_->clearLocalTrajectoryPreserveSequence();
      execution_frozen_ = false;
      heading_alignment_active_ = false;
      alignment_release_replan_pending_ = false;
      pending_alignment_path_valid_ = false;
      replan_fail_count_ = 0;
      last_replan_attempt_time_ = ros::Time(0);
      actual_collision_count_ = 0;
      need_hover_stop_ = false;
      flag_escape_emergency_ = true;
      trigger_ = true;
      have_new_target_ = true;
      visualization_->clearOptimalTraj();
      changeFSMExecState(GEN_NEW_TRAJ, "LOCAL_MAP_RESET");
      publishPlanningStatus("LOCAL_MAP_RESET_REPLAN");
      ROS_WARN(
          "[SCANReplanFSM] local map and local trajectory reset; preserve "
          "the accepted global reference and replan from truth odometry.");
      return;
    }

    clearNavigationState(true, "LOCAL_MAP_RESET");
    ROS_WARN(
        "[SCANReplanFSM] full reset without a reusable global reference: "
        "local map, target and trajectory cleared.");
  }

  void SCANReplanFSM::cancelGoalCallback(const std_msgs::EmptyConstPtr &)
  {
    clearNavigationState(false, "TARGET_CANCELLED");
    ROS_WARN("[SCANReplanFSM] navigation target and active trajectory cancelled.");
  }

  void SCANReplanFSM::clearNavigationState(
      const bool clear_local_map, const std::string &status)
  {
    if (planner_manager_)
    {
      if (clear_local_map && planner_manager_->grid_map_)
        planner_manager_->grid_map_->resetBuffer();

      // Clear both the executable local spline and the global/reference
      // timing. Merely setting have_target_=false is insufficient because the
      // controller may still hold the last published B-spline.
      planner_manager_->clearLocalTrajectoryPreserveSequence();
      GlobalTrajData &global = planner_manager_->global_data_;
      global.local_traj_.clear();
      global.global_duration_ = 0.0;
      global.global_start_time_ = ros::Time(0);
      global.local_start_time_ = -1.0;
      global.local_end_time_ = -1.0;
      global.time_increase_ = 0.0;
      global.last_time_inc_ = 0.0;
      global.last_progress_time_ = 0.0;
    }

    active_waypoints_.clear();
    reference_waypoints_.clear();
    reference_arc_lengths_.clear();
    reference_progress_arc_ = 0.0;
    reference_progress_segment_ = 0;
    local_target_reference_arc_ = 0.0;
    current_wp_ = 0;
    trigger_ = false;
    have_target_ = false;
    have_new_target_ = false;
    reference_switch_pending_ = false;
    have_completed_planar_goal_ = false;
    execution_frozen_ = false;
    heading_alignment_active_ = false;
    alignment_release_replan_pending_ = false;
    pending_alignment_path_valid_ = false;
    pending_alignment_path_.poses.clear();
    replan_fail_count_ = 0;
    last_replan_attempt_time_ = ros::Time(0);
    last_reference_path_accept_time_ = ros::Time(0);
    actual_collision_count_ = 0;
    need_hover_stop_ = false;
    flag_escape_emergency_ = true;
    end_pt_.setZero();
    end_vel_.setZero();
    local_target_pt_.setZero();
    local_target_vel_.setZero();
    if (visualization_)
      visualization_->clearOptimalTraj();
    changeFSMExecState(have_odom_ ? WAIT_TARGET : INIT, "CANCEL/RESET");
    publishPlanningStatus(status);
  }

  void SCANReplanFSM::trajectoryResetCallback(const std_msgs::EmptyConstPtr &)
  {
    // Keep the current target, reference path and local occupancy.  Only the
    // failed A*/B-spline state is discarded so recovery does not temporarily
    // make an observed wall disappear.
    planner_manager_->local_data_.start_time_ = ros::Time(0);
    heading_alignment_active_ = false;
    alignment_release_replan_pending_ = false;
    pending_alignment_path_valid_ = false;
    replan_fail_count_ = 0;
    last_replan_attempt_time_ = ros::Time(0);
    actual_collision_count_ = 0;
    need_hover_stop_ = false;
    flag_escape_emergency_ = true;
    visualization_->clearOptimalTraj();

    if (have_odom_ && have_target_)
    {
      trigger_ = true;
      changeFSMExecState(GEN_NEW_TRAJ, "TRAJECTORY_RESET");
      publishPlanningStatus("TRAJECTORY_RESET");
      ROS_WARN("[SCANReplanFSM] trajectory/A* optimizer state reset; keep map and target.");
    }
    else
    {
      changeFSMExecState(have_odom_ ? WAIT_TARGET : INIT,
                         "TRAJECTORY_RESET");
      publishPlanningStatus("WAITING_FOR_TARGET");
    }
  }

  void SCANReplanFSM::publishPlanningStatus(const std::string &status)
  {
    std_msgs::String message;
    message.data = status;
    planning_status_pub_.publish(message);
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    const ros::Time now = ros::Time::now();
    double dt = (now - last_freeze_update_time_).toSec();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    LocalTrajData *info = &planner_manager_->local_data_;
    if (execution_frozen_ && info->start_time_.toSec() > 1e-5)
      info->start_time_ += ros::Duration(dt);
  }

  bool SCANReplanFSM::replanRetryReady()
  {
    const ros::Time now = ros::Time::now();
    if (last_replan_attempt_time_.isZero() ||
        now < last_replan_attempt_time_ ||
        (now - last_replan_attempt_time_).toSec() >= replan_retry_interval_)
    {
      last_replan_attempt_time_ = now;
      return true;
    }
    return false;
  }

  bool SCANReplanFSM::planarGoalReached() const
  {
    if (!have_odom_ || !have_target_)
      return false;
    return (end_pt_.head<2>() - odom_pos_.head<2>()).norm() <=
           planar_goal_tolerance_;
  }

  void SCANReplanFSM::completePlanarGoal(const char *source)
  {
    const double distance =
        (end_pt_.head<2>() - odom_pos_.head<2>()).norm();

    if (isWaypointSequenceMode() &&
        current_wp_ + 1 < static_cast<int>(active_waypoints_.size()))
    {
      current_wp_++;
      last_replan_attempt_time_ = ros::Time(0);
      if (planNextWaypoint())
      {
        changeFSMExecState(GEN_NEW_TRAJ, source);
        ROS_INFO(
            "[SCAN planar waypoint] Waypoint reached in XY (distance %.3f m); "
            "continue with waypoint %d/%zu.",
            distance, current_wp_ + 1, active_waypoints_.size());
        return;
      }
    }

    completed_planar_goal_ = end_pt_.head<2>();
    have_completed_planar_goal_ = true;
    have_target_ = false;
    have_new_target_ = false;
    replan_fail_count_ = 0;
    last_replan_attempt_time_ = ros::Time(0);
    reference_waypoints_.clear();
    reference_arc_lengths_.clear();
    reference_progress_arc_ = 0.0;
    reference_progress_segment_ = 0;
    visualization_->clearOptimalTraj();

    // Publish a stationary B-spline once so the controller immediately drops
    // any previously executable trajectory. This is a normal planar arrival,
    // not a planning failure.
    callEmergencyStop(odom_pos_);
    publishPlanningStatus("GOAL_REACHED");
    changeFSMExecState(WAIT_TARGET, source);
    ROS_INFO(
        "[SCAN planar goal] Goal reached in XY (distance %.3f m <= %.3f m); "
        "ignore the floor/body Z difference and stop replanning.",
        distance, planar_goal_tolerance_);
  }

  double SCANReplanFSM::getOdomYaw() const
  {
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void SCANReplanFSM::publishSelfInflationMarker()
  {
    const double radius = std::max(
        0.0, self_collision_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = ros::Time::now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::Marker::CYLINDER;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = ros::Duration(0.2);

    Eigen::Vector3d center = odom_pos_;
    // Obstacles are inflated from q_z - z_down to q_z + z_up.  Querying the
    // inflated map at the robot centre is therefore equivalent to a robot
    // collision volume spanning [robot_z - z_up, robot_z + z_down].  The old
    // marker used the obstacle-inflation direction directly and displayed the
    // model upside down: only 5 cm below the body and 30 cm above it.  Mirror
    // the interval here so RViz shows the same vertical volume used by the
    // collision test: 30 cm below the A1 body and 5 cm above it.
    center(2) += 0.5 * (z_down - z_up);

    if (self_rectangular_footprint_)
    {
      const double half_length =
          std::max(0.0, self_footprint_half_length_ + self_footprint_padding_);
      const double half_width =
          std::max(0.0, self_footprint_half_width_ + self_footprint_padding_);
      const double half_yaw = 0.5 * getOdomYaw();
      marker.type = visualization_msgs::Marker::CUBE;
      marker.id = 0;
      marker.pose.position.x = center(0);
      marker.pose.position.y = center(1);
      marker.pose.position.z = center(2);
      marker.pose.orientation.x = 0.0;
      marker.pose.orientation.y = 0.0;
      marker.pose.orientation.z = std::sin(half_yaw);
      marker.pose.orientation.w = std::cos(half_yaw);
      marker.scale.x = 2.0 * half_length;
      marker.scale.y = 2.0 * half_width;
      marker.scale.z = height;
      self_inflation_pub_.publish(marker);
      return;
    }

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_.publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_.publish(marker);
  }

  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void SCANReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void SCANReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    updateLocalTrajTimeFreeze();

    // Rotation alignment owns the controller during this interval.  Keep the
    // trajectory clock frozen and safety callbacks alive, but do not execute
    // GEN_NEW_TRAJ/REPLAN_TRAJ repeatedly with zero translation derivatives.
    if (heading_alignment_active_)
    {
      ROS_INFO_THROTTLE(
          1.0,
          "[SCANReplanFSM] rotate-only alignment active; local optimization is paused.");
      return;
    }

    // Consume the newest path at most once after alignment.  Clear the old
    // local spline so GEN_NEW_TRAJ starts from current odometry/velocity and
    // cannot inherit a pre-rotation derivative or nominal start point.
    if (alignment_release_replan_pending_)
    {
      alignment_release_replan_pending_ = false;
      if (pending_alignment_path_valid_)
      {
        nav_msgs::PathConstPtr pending(
            new nav_msgs::Path(pending_alignment_path_));
        pending_alignment_path_valid_ = false;
        pending_alignment_path_.poses.clear();
        pathCallback(pending);
      }

      if (have_odom_ && have_target_ && exec_state_ != EMERGENCY_STOP)
      {
        planner_manager_->clearLocalTrajectoryPreserveSequence();
        replan_fail_count_ = 0;
        last_replan_attempt_time_ = ros::Time(0);
        trigger_ = true;
        have_new_target_ = true;
        changeFSMExecState(GEN_NEW_TRAJ, "ALIGNMENT_RELEASE");
        publishPlanningStatus("HEADING_ALIGNMENT_TRUTH_REPLAN");
      }
      return;
    }

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (planarGoalReached())
      {
        completePlanarGoal("GEN_NEW_TRAJ");
        break;
      }

      if (!replanRetryReady())
        break;

      setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {

        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planarGoalReached())
      {
        completePlanarGoal("REPLAN_TRAJ");
        break;
      }

      if (!replanRetryReady())
        break;

      if (planFromCurrentTraj())
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      ros::Time time_now = ros::Time::now();
      double t_cur = (time_now - info->start_time_).toSec();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          (end_pt_ - odom_pos_).norm() < 0.5)
      {
        current_wp_++;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }

      /* && (end_pt_ - pos).norm() < 0.5 */
      if (t_cur > info->duration_ - 1e-2)
      {
        if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
        {
          current_wp_++;
          if (planNextWaypoint())
          {
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
            return;
          }
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }

        if (isWaypointSequenceMode())
        {
          active_waypoints_.clear();
          current_wp_ = 0;
        }

        have_target_ = false;
        visualization_->clearOptimalTraj();

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // cout << "near end" << endl;
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // cout << "near start" << endl;
        return;
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          ROS_INFO("Exiting EMERGENCY_STOP. Switching to WAIT_TARGET. Need a new target point.");
          need_hover_stop_ = false;
          have_target_ = false;
          trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    finishProcess();

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);
  }

  void SCANReplanFSM::finishProcess()
  {
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      ROS_WARN("Replan failed %d times. Emergency stop and wait for a new target.", replan_fail_count_);
      publishPlanningStatus("EMERGENCY_STOP");
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  bool SCANReplanFSM::planFromCurrentTraj()
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - info->start_time_).toSec();
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      if (reference_switch_pending_)
      {
        setStartStateForReferenceSwitch();
      }
      else
      {
      const Eigen::Vector3d nominal_pt =
          info->position_traj_.evaluateDeBoorT(t_cur);
      const double tracking_error =
          (nominal_pt.head<2>() - odom_pos_.head<2>()).norm();

      // REFERENCE_PATH used to continue replanning from the position on the
      // previous nominal trajectory.  Once the A1 lagged behind, every new
      // trajectory therefore started farther away from the real robot.  The
      // local trajectory must always start at truth odometry; the previous
      // derivatives are retained only while tracking is still close enough
      // to preserve smoothness.
      start_pt_ = odom_pos_;
      if (tracking_error <= reanchor_tracking_error_)
      {
        start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
        start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);
      }
      else
      {
        start_vel_ = odom_vel_;
        start_acc_.setZero();
        ROS_WARN_THROTTLE(
            1.0,
            "[SCAN reanchor] nominal trajectory is %.3f m from truth odometry; "
            "replan from the real A1 pose.",
            tracking_error);
      }
      }

      const Eigen::Vector2d to_goal =
          end_pt_.head<2>() - odom_pos_.head<2>();
      if (to_goal.norm() > 1e-3 &&
          start_vel_.head<2>().dot(to_goal) < 0.0)
      {
        start_vel_.setZero();
        start_acc_.setZero();
      }

      bool success = callReboundReplan(true, false);
      if (!success)
      {
        success = callReboundReplan(true, true);
        if (!success)
          return false;
      }

      return true;
    }

    start_pt_ = odom_pos_;
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }

    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            end_pt_,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      ROS_ERROR("[navi_mode=%d] Unable to refresh global trajectory from odom to current target.", navi_mode_);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    bool success = callReboundReplan(true, false);
    if (!success)
    {
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    if (reference_switch_pending_ &&
        navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      setStartStateForReferenceSwitch();
      return;
    }

    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    LocalTrajData *info = &planner_manager_->local_data_;
    if (info->start_time_.toSec() < 1e-5 || info->duration_ <= 1e-5)
      return;

    const double raw_t_cur = (ros::Time::now() - info->start_time_).toSec();
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
      return;

    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  void SCANReplanFSM::setStartStateForReferenceSwitch()
  {
    start_pt_ = odom_pos_;
    start_acc_.setZero();
    start_vel_.setZero();

    double reference_heading = 0.0;
    if (!referenceHeadingAtRobot(reference_heading))
    {
      // The accepted reference should normally provide a heading. Falling
      // back to measured velocity is still safer than inheriting a derivative
      // from the previous navigation task's nominal B-spline.
      start_vel_ = odom_vel_;
      return;
    }

    const Eigen::Vector2d tangent(std::cos(reference_heading),
                                  std::sin(reference_heading));
    const double forward_speed =
        std::max(0.0, odom_vel_.head<2>().dot(tangent));
    start_vel_.head<2>() = forward_speed * tangent;

    ROS_INFO_STREAM_THROTTLE(
        1.0,
        "[SCAN task switch] truth-state anchor: odom_speed="
            << odom_vel_.head<2>().norm()
            << " m/s, inherited_new_path_speed=" << forward_speed
            << " m/s, reference_heading=" << reference_heading << " rad.");
  }

  void SCANReplanFSM::invalidatePreviousTrajectoryForReferenceSwitch()
  {
    if (!reference_switch_pending_ || !planner_manager_)
      return;

    // The old B-spline is no longer a valid command source for this task. It
    // must be removed before the next retry; otherwise the controller can
    // continue publishing motion toward the previous goal while the new plan
    // is being recovered.
    planner_manager_->clearLocalTrajectoryPreserveSequence();
    reference_switch_pending_ = false;
    trajectory_reset_pub_.publish(std_msgs::Empty());
    publishPlanningStatus("TASK_SWITCH_WAIT_REPLAN");
    ROS_WARN(
        "[SCAN task switch] new-task local planning failed; cleared the "
        "previous trajectory and requested controller reset.");
  }

  void SCANReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {
    updateLocalTrajTimeFreeze();

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.toSec() < 1e-5)
      return;

    // The original safety loop checked only the nominal B-spline. A1 can
    // lag or cut a corner while that nominal curve remains collision-free.
    // Check truth odometry against the same double-cylinder inflated map so
    // execution stops before the physical body reaches the wall.
    if (map->getInflateOccupancy(odom_pos_, getOdomYaw()) == 1)
    {
      ++actual_collision_count_;
      if (actual_collision_count_ >= actual_collision_confirm_cycles_ &&
          exec_state_ != EMERGENCY_STOP)
      {
        ROS_ERROR("A1 truth pose entered SCAN inflated occupancy; emergency stop.");
        flag_escape_emergency_ = true;
        changeFSMExecState(EMERGENCY_STOP, "ACTUAL_POSE_SAFETY");
      }
      return;
    }
    actual_collision_count_ = 0;

    // Keep checking the physical A1 pose while it rotates, but the nominal
    // frozen spline must not trigger another local optimization attempt.
    if (heading_alignment_active_)
      return;

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      if (map->getInflateOccupancy(pos, estimateYawFromSegment(pos, pos_next)))
      {
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            ROS_WARN("Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    const LocalTrajData previous_trajectory = planner_manager_->local_data_;
    const bool had_usable_previous =
        !reference_switch_pending_ &&
        previousTrajectoryIsUsable(previous_trajectory);

    if (!getLocalTarget())
    {
      if (reference_switch_pending_)
        invalidatePreviousTrajectoryForReferenceSwitch();
      else
        planner_manager_->local_data_ = previous_trajectory;
      publishPlanningStatus(had_usable_previous
                                ? "REPLAN_FAILED_KEEP_LAST"
                                : "LOCAL_TARGET_UNAVAILABLE");
      ROS_WARN_THROTTLE(
          1.0,
          "Local target is unavailable on the accepted global reference; "
          "never substitute a point across an obstacle.");
      return false;
    }
    applyInitialHeadingPreference();

    if (require_heading_alignment_ && heading_alignment_blocked_)
    {
      if (reference_switch_pending_)
        invalidatePreviousTrajectoryForReferenceSwitch();
      publishPlanningStatus("ROTATION_BLOCKED");
      return false;
    }

    const std::vector<Eigen::Vector3d> reference_guide =
        navi_mode_ == NAVI_MODE::REFERENCE_PATH
            ? buildReferenceFallbackGuide()
            : std::vector<Eigen::Vector3d>();
    bool plan_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_, local_target_pt_,
        local_target_vel_, (have_new_target_ || flag_use_poly_init),
        flag_randomPolyTraj, reference_guide);
    have_new_target_ = false;
    bool used_reference_fallback = false;

    if (!plan_success && !had_usable_previous &&
        reference_path_fallback_enabled_ &&
        navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      const std::vector<Eigen::Vector3d> fallback_guide =
          buildReferenceFallbackGuide();
      if (fallback_guide.size() >= 2 &&
          planner_manager_->generateReferencePathFallback(
              start_pt_, start_vel_, fallback_guide, local_target_vel_))
      {
        plan_success = true;
        used_reference_fallback = true;
      }
    }

    if (plan_success)
    {
      double initial_direction_error = 0.0;
      double stationary_path_heading = 0.0;
      const bool stationary_without_previous =
          !had_usable_previous && stationaryRecoveryActive() &&
          referenceHeadingAtRobot(stationary_path_heading) &&
          initialRotationSweepIsFree(getOdomYaw(), stationary_path_heading);
      const double applied_tangent_limit =
          adaptiveInitialTangentLimit(stationary_without_previous);
      const bool use_reference_path_heading =
          stationary_without_previous || require_heading_alignment_;
      if (!trajectoryInitialDirectionConsistent(
              planner_manager_->local_data_, initial_direction_error,
              use_reference_path_heading))
      {
        ROS_ERROR_STREAM(
            "Reject new local B-spline: initial direction differs from the "
            "truth-pose/current-motion reference by "
            << initial_direction_error << " rad (limit "
            << applied_tangent_limit << " rad, adaptive mode="
            << (stationary_without_previous
                    ? "STATIONARY_PATH"
                    : (odom_vel_.head<2>().norm() <= moving_speed_threshold_
                           ? "LOW_SPEED"
                           : "MOVING"))
            << "). Keeping the "
            "previous valid trajectory when available.");
        if (reference_switch_pending_)
          invalidatePreviousTrajectoryForReferenceSwitch();
        else
          planner_manager_->local_data_ = previous_trajectory;
        plan_success = false;
      }
    }

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success)
    {

      auto info = &planner_manager_->local_data_;

      /* publish traj */
      scan_planner::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      bspline_pub_.publish(bspline);
      if (reference_switch_pending_)
      {
        reference_switch_pending_ = false;
        ROS_INFO_STREAM(
            "[SCAN task switch] new-task B-spline published; trajectory "
            "handoff is complete (traj_id=" << info->traj_id_ << ").");
      }
      publishPlanningStatus(used_reference_fallback
                                ? "GLOBAL_PATH_FALLBACK"
                                : "VALID_TRAJECTORY");

      visualization_->displayOptimalTraj(info->position_traj_, 0);
    }
    else
    {
      if (reference_switch_pending_)
        invalidatePreviousTrajectoryForReferenceSwitch();
      if (had_usable_previous &&
          previousTrajectoryIsUsable(planner_manager_->local_data_))
      {
        // A numerical failure during a routine replan must not turn into an
        // immediate zero-speed command.  The controller already owns this
        // valid trajectory, so leave both execution and RViz untouched while
        // the FSM retries in the background.
        publishPlanningStatus("REPLAN_FAILED_KEEP_LAST");
        ROS_WARN_THROTTLE(
            1.0,
            "Local replan failed; continue executing the previous collision-free trajectory.");
      }
      else
      {
        visualization_->clearOptimalTraj();
        publishPlanningStatus("LOCAL_PLAN_FAILED");
      }
    }

    return plan_success;
  }

  bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    visualization_->clearOptimalTraj();
    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_.publish(bspline);

    return true;
  }

  bool SCANReplanFSM::referenceHeadingAtRobot(double &heading) const
  {
    if (reference_waypoints_.size() < 2)
      return false;

    Eigen::Vector2d lookahead;
    if (reference_arc_lengths_.size() == reference_waypoints_.size() &&
        !reference_arc_lengths_.empty())
    {
      // getLocalTarget() has already updated a monotonic route progress.  Use
      // that same branch for heading alignment instead of another global
      // nearest-point search that could jump across a hairpin/parallel aisle.
      lookahead = sampleReferencePath(
          std::min(reference_arc_lengths_.back(),
                   reference_progress_arc_ + initial_heading_lookahead_),
          nullptr).head<2>();
    }
    else
    {
      std::size_t nearest_index = 0;
      double nearest_distance = std::numeric_limits<double>::infinity();
      for (std::size_t index = 0; index < reference_waypoints_.size(); ++index)
      {
        const double distance =
            (reference_waypoints_[index].head<2>() -
             start_pt_.head<2>()).squaredNorm();
        if (distance < nearest_distance)
        {
          nearest_distance = distance;
          nearest_index = index;
        }
      }
      lookahead = reference_waypoints_[std::min(
          nearest_index + 1, reference_waypoints_.size() - 1)].head<2>();
    }

    const Eigen::Vector2d direction = lookahead - start_pt_.head<2>();
    if (direction.squaredNorm() < 1e-4)
      return false;

    heading = std::atan2(direction.y(), direction.x());
    return std::isfinite(heading);
  }

  bool SCANReplanFSM::initialHeadingCorridorIsFree(const double heading) const
  {
    if (!planner_manager_ || !planner_manager_->grid_map_)
      return false;

    const double step =
        std::max(0.05, planner_manager_->grid_map_->getResolution());
    for (double distance = step;
         distance <= initial_heading_clearance_ + 1e-6;
         distance += step)
    {
      Eigen::Vector3d point = start_pt_;
      point.x() += distance * std::cos(heading);
      point.y() += distance * std::sin(heading);
      if (planner_manager_->grid_map_->getInflateOccupancy(point, heading) != 0)
        return false;
    }
    return true;
  }

  bool SCANReplanFSM::initialRotationSweepIsFree(
      const double start_heading, const double target_heading) const
  {
    if (!planner_manager_ || !planner_manager_->grid_map_)
      return false;

    const double turn = normalizeAngle(target_heading - start_heading);
    const int samples = std::max(
        1, static_cast<int>(std::ceil(
               std::abs(turn) / rotation_collision_sample_angle_)));
    for (int index = 0; index <= samples; ++index)
    {
      const double ratio = static_cast<double>(index) / samples;
      const double yaw = normalizeAngle(start_heading + ratio * turn);
      if (planner_manager_->grid_map_->getInflateOccupancy(start_pt_, yaw) != 0)
        return false;
    }
    return true;
  }

  bool SCANReplanFSM::stationaryRecoveryActive() const
  {
    if (!have_odom_ || stationary_since_.isZero() ||
        progress_anchor_time_.isZero())
      return false;

    const ros::Time now = ros::Time::now();
    if (now < stationary_since_ || now < progress_anchor_time_)
      return false;
    const bool stationary_confirmed =
        (now - stationary_since_).toSec() >= stationary_confirm_time_;
    const bool no_progress =
        (now - progress_anchor_time_).toSec() >= no_progress_time_;
    return stationary_confirmed && (no_progress || execution_frozen_);
  }

  double SCANReplanFSM::adaptiveInitialTangentLimit(
      const bool use_reference_path_heading) const
  {
    if (use_reference_path_heading)
      return low_speed_initial_tangent_error_;
    if (odom_vel_.head<2>().norm() <= moving_speed_threshold_)
      return low_speed_initial_tangent_error_;
    return maximum_initial_tangent_error_;
  }

  void SCANReplanFSM::applyInitialHeadingPreference()
  {
    heading_alignment_blocked_ = false;
    if (navi_mode_ != NAVI_MODE::REFERENCE_PATH || !have_odom_ ||
        (!require_heading_alignment_ &&
         (local_target_pt_.head<2>() - start_pt_.head<2>()).norm() <
             initial_heading_lookahead_))
      return;

    double path_heading = 0.0;
    if (!referenceHeadingAtRobot(path_heading))
      return;

    const double robot_heading = getOdomYaw();
    if (require_heading_alignment_)
    {
      if (!initialRotationSweepIsFree(robot_heading, path_heading))
      {
        start_vel_.setZero();
        start_acc_.setZero();
        heading_alignment_blocked_ = true;
        publishPlanningStatus("ROTATION_BLOCKED");
        ROS_WARN_THROTTLE(
            1.0,
            "[SCAN initial heading] requested alignment is blocked by the current swept-volume check.");
        return;
      }
      start_vel_.setZero();
      start_acc_.setZero();
      ROS_INFO_THROTTLE(
          1.0,
          "[SCAN initial heading] explicit alignment request; freeze translation until heading is aligned.");
      return;
    }
    double motion_heading = robot_heading;
    if (odom_vel_.head<2>().norm() > 0.08)
    {
      const double measured_motion_heading =
          std::atan2(odom_vel_.y(), odom_vel_.x());
      // Ignore lateral body sway or a noisy backwards velocity estimate.
      if (std::abs(normalizeAngle(measured_motion_heading - robot_heading)) <
          1.20)
        motion_heading = measured_motion_heading;
    }

    const double raw_heading_error =
        normalizeAngle(path_heading - motion_heading);

    // With no executable trajectory and an almost stationary A1, forcing a
    // non-zero derivative along the body x-axis makes a side/rear global path
    // numerically contradictory.  Start the spline at zero velocity and let
    // the closed-loop controller align to the verified path tangent first.
    // During motion we still preserve the current derivative for C1/C2
    // continuity across ordinary replans.
    if (stationaryRecoveryActive() &&
        std::abs(raw_heading_error) > path_initial_tangent_error_ &&
        initialRotationSweepIsFree(robot_heading, path_heading))
    {
      start_vel_.setZero();
      start_acc_.setZero();
      ROS_INFO_THROTTLE(
          1.0,
          "[SCAN initial heading] stationary recovery needs %.3f rad turn "
          "(path-consistency limit %.3f); use zero initial derivative and "
          "align to the global path.",
          raw_heading_error, path_initial_tangent_error_);
      return;
    }
    const double bounded_heading_error = std::max(
        -initial_heading_max_error_,
        std::min(initial_heading_max_error_, raw_heading_error));

    // Keep most of the initial tangent on the A1 body heading.  A small path
    // component removes cross-track error without making every replanned
    // spline point in a visibly different direction.
    double preferred_heading = normalizeAngle(
        motion_heading + initial_heading_path_blend_ * bounded_heading_error);
    if (!initialHeadingCorridorIsFree(preferred_heading))
    {
      // At a real corner, prefer a zero initial derivative over inheriting a
      // backwards/sideways tangent from the previous numerical solution.
      if (initialHeadingCorridorIsFree(robot_heading))
        preferred_heading = robot_heading;
      else
      {
        start_vel_.setZero();
        start_acc_.setZero();
        return;
      }
    }

    const double current_speed = start_vel_.head<2>().norm();
    // initial_heading_min_speed_ is a continuity floor for an A1 that is
    // already walking.  Applying it after rotate-only alignment manufactured
    // a 0.20 m/s boundary velocity while truth odometry was still nearly
    // stationary.  The new spline then ran ahead of the robot immediately,
    // producing the visible pause/replan cycle after every large turn.
    // Preserve the measured speed at a stationary start and let the spline's
    // acceleration profile bring the robot up to cruise speed.
    const bool already_moving =
        current_speed > stationary_start_speed_threshold_;
    const double preferred_speed = std::min(
        planner_manager_->pp_.max_vel_,
        already_moving
            ? std::max(initial_heading_min_speed_, current_speed)
            : current_speed);
    start_vel_.x() = preferred_speed * std::cos(preferred_heading);
    start_vel_.y() = preferred_speed * std::sin(preferred_heading);
    start_acc_.x() = 0.0;
    start_acc_.y() = 0.0;

    ROS_INFO_THROTTLE(
        1.0,
        "[SCAN initial heading] A1 yaw %.3f, path yaw %.3f, applied %.3f rad.",
        robot_heading, path_heading, preferred_heading);
  }

  bool SCANReplanFSM::trajectoryInitialDirectionConsistent(
      const LocalTrajData &trajectory, double &maximum_error,
      const bool use_reference_path_heading) const
  {
    maximum_error = 0.0;
    if (trajectory.duration_ <= 1e-4)
      return false;

    double reference_heading = getOdomYaw();
    if (use_reference_path_heading)
    {
      double path_heading = 0.0;
      if (referenceHeadingAtRobot(path_heading))
        reference_heading = path_heading;
    }
    else if (start_vel_.head<2>().norm() > 0.05)
      reference_heading = std::atan2(start_vel_.y(), start_vel_.x());

    UniformBspline position = trajectory.position_traj_;
    const double check_time =
        std::min(initial_tangent_check_time_, trajectory.duration_);
    const Eigen::Vector3d start =
        position.evaluateDeBoorT(0.0);
    const Eigen::Vector3d ahead =
        position.evaluateDeBoorT(check_time);
    const Eigen::Vector2d displacement = ahead.head<2>() - start.head<2>();
    if (displacement.norm() < 0.02)
      return true;

    const double average_heading =
        std::atan2(displacement.y(), displacement.x());
    maximum_error =
        std::abs(normalizeAngle(average_heading - reference_heading));

    if (require_heading_alignment_ && use_reference_path_heading)
      return initialRotationSweepIsFree(getOdomYaw(), average_heading);

    UniformBspline velocity = position.getDerivative();
    for (double t : {0.0, std::min(0.15, check_time), check_time})
    {
      const Eigen::Vector2d sample =
          velocity.evaluateDeBoorT(t).head<2>();
      if (sample.norm() < 0.03)
        continue;
      const double sample_heading = std::atan2(sample.y(), sample.x());
      maximum_error = std::max(
          maximum_error,
          std::abs(normalizeAngle(sample_heading - reference_heading)));
    }
    if (maximum_error >
        adaptiveInitialTangentLimit(use_reference_path_heading))
      return false;

    // The position curve may legitimately leave the global path tangent at a
    // doorway.  Before accepting that low-speed fallback, verify the actual
    // in-place body rotation to the curve tangent as well (not only the sweep
    // toward the global path heading used to enter stationary recovery).
    if (use_reference_path_heading && stationaryRecoveryActive() &&
        !initialRotationSweepIsFree(getOdomYaw(), average_heading))
      return false;

    return true;
  }

  bool SCANReplanFSM::previousTrajectoryIsUsable(
      const LocalTrajData &trajectory) const
  {
    if (trajectory.start_time_.isZero() || trajectory.duration_ <= 1e-4 ||
        !planner_manager_ || !planner_manager_->grid_map_)
      return false;

    const double elapsed =
        (ros::Time::now() - trajectory.start_time_).toSec();
    const double remaining = trajectory.duration_ - std::max(0.0, elapsed);
    if (elapsed < -0.05 || remaining < keep_previous_trajectory_min_remaining_)
      return false;

    UniformBspline position = trajectory.position_traj_;
    const double begin = std::max(0.0, elapsed);
    const double end = std::min(trajectory.duration_, begin + 0.60);
    Eigen::Vector3d previous =
        position.evaluateDeBoorT(begin);
    if ((previous.head<2>() - odom_pos_.head<2>()).norm() >
        previous_trajectory_max_tracking_error_)
      return false;

    const Eigen::Vector3d future = position.evaluateDeBoorT(end);
    if (stationaryRecoveryActive() &&
        (future.head<2>() - previous.head<2>()).norm() >=
            no_progress_distance_)
      return false;

    for (double t = begin + 0.05; t <= end + 1e-6; t += 0.05)
    {
      const Eigen::Vector3d current =
          position.evaluateDeBoorT(std::min(t, end));
      if (planner_manager_->grid_map_->getInflateOccupancy(
              current, estimateYawFromSegment(previous, current)) != 0)
        return false;
      previous = current;
    }
    return true;
  }

  void SCANReplanFSM::rebuildReferenceArcLengths()
  {
    reference_arc_lengths_.assign(reference_waypoints_.size(), 0.0);
    for (std::size_t index = 1; index < reference_waypoints_.size(); ++index)
    {
      reference_arc_lengths_[index] =
          reference_arc_lengths_[index - 1] +
          (reference_waypoints_[index].head<2>() -
           reference_waypoints_[index - 1].head<2>()).norm();
    }
    reference_progress_arc_ = 0.0;
    reference_progress_segment_ = 0;
    ROS_INFO_STREAM("[SCAN reference] accepted dense path: points="
                    << reference_waypoints_.size()
                    << ", length="
                    << (reference_arc_lengths_.empty()
                            ? 0.0
                            : reference_arc_lengths_.back())
                    << " m.");
  }

  Eigen::Vector3d SCANReplanFSM::sampleReferencePath(
      const double requested_arc_length,
      std::size_t *segment_index) const
  {
    if (reference_waypoints_.empty() || reference_arc_lengths_.empty())
      return Eigen::Vector3d::Zero();
    if (reference_waypoints_.size() == 1 ||
        reference_arc_lengths_.back() <= 1e-8)
    {
      if (segment_index != nullptr)
        *segment_index = 0;
      return reference_waypoints_.front();
    }

    const double arc_length = std::max(
        0.0, std::min(reference_arc_lengths_.back(), requested_arc_length));
    auto upper = std::upper_bound(
        reference_arc_lengths_.begin(), reference_arc_lengths_.end(),
        arc_length);
    std::size_t next = static_cast<std::size_t>(
        std::distance(reference_arc_lengths_.begin(), upper));
    next = std::max<std::size_t>(1, std::min(
        next, reference_waypoints_.size() - 1));
    const std::size_t segment = next - 1;
    const double segment_length =
        reference_arc_lengths_[next] - reference_arc_lengths_[segment];
    const double ratio = segment_length > 1e-8
        ? (arc_length - reference_arc_lengths_[segment]) / segment_length
        : 0.0;
    if (segment_index != nullptr)
      *segment_index = segment;
    return (1.0 - ratio) * reference_waypoints_[segment] +
           ratio * reference_waypoints_[next];
  }

  std::vector<Eigen::Vector3d>
  SCANReplanFSM::buildReferenceFallbackGuide() const
  {
    std::vector<Eigen::Vector3d> guide;
    if (reference_waypoints_.size() < 2 ||
        reference_arc_lengths_.size() != reference_waypoints_.size() ||
        local_target_reference_arc_ <= reference_progress_arc_ + 0.05)
      return guide;

    guide.push_back(start_pt_);
    const Eigen::Vector3d projected =
        sampleReferencePath(reference_progress_arc_, nullptr);
    if ((projected.head<2>() - start_pt_.head<2>()).norm() > 0.02)
      guide.push_back(projected);

    const double spacing = std::max(
        0.06, std::min(0.15, planner_manager_->pp_.ctrl_pt_dist));
    for (double arc = reference_progress_arc_ + spacing;
         arc < local_target_reference_arc_ - 1e-6;
         arc += spacing)
      guide.push_back(sampleReferencePath(arc, nullptr));

    if ((local_target_pt_.head<2>() -
         guide.back().head<2>()).norm() > 0.02)
      guide.push_back(local_target_pt_);
    return guide;
  }

  double SCANReplanFSM::referencePathYaw(
      const std::size_t requested_segment) const
  {
    if (reference_waypoints_.size() < 2)
      return getOdomYaw();

    std::size_t segment = std::min(
        requested_segment, reference_waypoints_.size() - 2);
    for (std::size_t offset = 0; offset < reference_waypoints_.size(); ++offset)
    {
      const std::size_t forward = std::min(
          segment + offset, reference_waypoints_.size() - 2);
      const Eigen::Vector2d direction =
          reference_waypoints_[forward + 1].head<2>() -
          reference_waypoints_[forward].head<2>();
      if (direction.norm() > 1e-6)
        return std::atan2(direction.y(), direction.x());

      if (segment >= offset)
      {
        const std::size_t backward = segment - offset;
        const Eigen::Vector2d backward_direction =
            reference_waypoints_[backward + 1].head<2>() -
            reference_waypoints_[backward].head<2>();
        if (backward_direction.norm() > 1e-6)
          return std::atan2(backward_direction.y(),
                            backward_direction.x());
      }
    }
    return getOdomYaw();
  }

  bool SCANReplanFSM::getLocalTarget()
  {
    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;
    const double duration = planner_manager_->global_data_.global_duration_;

    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      if (reference_waypoints_.size() < 2 ||
          reference_arc_lengths_.size() != reference_waypoints_.size() ||
          reference_arc_lengths_.back() <= 1e-6)
      {
        ROS_ERROR_THROTTLE(
            1.0,
            "[SCAN reference] Cannot select a local target without a valid dense reference path.");
        return false;
      }

      const double total_length = reference_arc_lengths_.back();
      const double allowed_backtrack = 0.15;
      const double maximum_projection_advance =
          std::max(1.0, 0.5 * planning_horizon_);
      const double minimum_arc = std::max(
          0.0, reference_progress_arc_ - allowed_backtrack);
      const double maximum_arc = std::min(
          total_length,
          reference_progress_arc_ + maximum_projection_advance);
      const std::size_t search_begin = reference_progress_segment_ > 2
          ? reference_progress_segment_ - 2
          : 0;

      double best_distance = std::numeric_limits<double>::infinity();
      double best_arc = reference_progress_arc_;
      std::size_t best_segment = reference_progress_segment_;
      for (std::size_t segment = search_begin;
           segment + 1 < reference_waypoints_.size(); ++segment)
      {
        if (reference_arc_lengths_[segment] > maximum_arc + 1e-6)
          break;

        const Eigen::Vector2d from =
            reference_waypoints_[segment].head<2>();
        const Eigen::Vector2d delta =
            reference_waypoints_[segment + 1].head<2>() - from;
        const double squared_length = delta.squaredNorm();
        if (squared_length <= 1e-10)
          continue;
        double ratio =
            (start_pt_.head<2>() - from).dot(delta) / squared_length;
        ratio = std::max(0.0, std::min(1.0, ratio));
        const double candidate_arc =
            reference_arc_lengths_[segment] +
            ratio * std::sqrt(squared_length);
        if (candidate_arc < minimum_arc - 1e-6 ||
            candidate_arc > maximum_arc + 1e-6)
          continue;

        const double distance =
            (start_pt_.head<2>() - (from + ratio * delta)).norm();
        if (distance < best_distance)
        {
          best_distance = distance;
          best_arc = candidate_arc;
          best_segment = segment;
        }
      }

      if (!std::isfinite(best_distance))
      {
        ROS_ERROR_THROTTLE(
            1.0,
            "[SCAN reference] Robot projection onto the monotonic reference window failed.");
        return false;
      }

      // Never move progress backwards.  This prevents a close parallel branch
      // or a path self-intersection from becoming the next local route.
      reference_progress_arc_ = std::max(reference_progress_arc_, best_arc);
      reference_progress_segment_ = best_segment;

      double target_arc = std::min(
          total_length, reference_progress_arc_ + planning_horizon_);
      std::size_t target_segment = 0;
      local_target_pt_ = sampleReferencePath(target_arc, &target_segment);
      bool target_was_backed_up = false;

      auto targetIsFree = [&](const double arc_length,
                              Eigen::Vector3d *point,
                              std::size_t *segment) {
        *point = sampleReferencePath(arc_length, segment);
        return planner_manager_->grid_map_->getInflateOccupancy(
                   *point, referencePathYaw(*segment)) == 0;
      };

      if (planner_manager_->grid_map_->getInflateOccupancy(
              local_target_pt_, referencePathYaw(target_segment)) != 0)
      {
        constexpr double backward_step = 0.05;
        constexpr double minimum_lookahead = 0.20;
        const double minimum_target_arc = std::min(
            total_length,
            reference_progress_arc_ + minimum_lookahead);
        bool found_free_target = false;
        for (double candidate_arc = target_arc - backward_step;
             candidate_arc >= minimum_target_arc - 1e-6;
             candidate_arc -= backward_step)
        {
          Eigen::Vector3d candidate;
          std::size_t candidate_segment = 0;
          if (targetIsFree(candidate_arc, &candidate, &candidate_segment))
          {
            local_target_pt_ = candidate;
            target_arc = candidate_arc;
            target_segment = candidate_segment;
            found_free_target = true;
            target_was_backed_up = true;
            break;
          }
        }

        if (!found_free_target)
        {
          ROS_ERROR_THROTTLE(
              1.0,
              "[SCAN reference] Local target is occupied and no safe point exists behind it on the same global path.");
          return false;
        }
        ROS_WARN_THROTTLE(
            1.0,
            "[SCAN reference] Occupied local target moved backward along the accepted global path only.");
      }

      const double braking_distance =
          (max_vel * max_vel) / std::max(1e-3, 2.0 * max_acc);
      const bool near_final_goal =
          total_length - target_arc < braking_distance;
      const double target_yaw = referencePathYaw(target_segment);
      const Eigen::Vector2d target_tangent(
          std::cos(target_yaw), std::sin(target_yaw));
      const double start_yaw = referencePathYaw(best_segment);
      const double heading_change = std::abs(std::atan2(
          std::sin(target_yaw - start_yaw),
          std::cos(target_yaw - start_yaw)));
      const bool straight_local_segment =
          heading_change <= 20.0 * M_PI / 180.0;

      local_target_vel_.setZero();
      if (!near_final_goal && !target_was_backed_up)
      {
        double target_speed = max_vel;
        if (!straight_local_segment && duration > 1e-6)
        {
          const double target_time = duration * target_arc / total_length;
          target_speed = std::min(
              max_vel,
              planner_manager_->global_data_.getVelocity(target_time)
                  .head<2>().norm());
        }
        local_target_vel_.x() = target_speed * target_tangent.x();
        local_target_vel_.y() = target_speed * target_tangent.y();
      }
      local_target_reference_arc_ = target_arc;

      ROS_INFO_STREAM_THROTTLE(
          1.0,
          "[SCAN reference] progress=" << reference_progress_arc_
          << " m, target_arc=" << target_arc
          << " m, projection_error=" << best_distance
          << " m, target=[" << local_target_pt_.x() << ", "
          << local_target_pt_.y() << "], backed_up="
          << (target_was_backed_up ? "true" : "false") << ".");
      return true;
    }

    double t_step = max_vel > 1e-6 ? planning_horizon_ / 20.0 / max_vel : 0.01;
    t_step = std::max(t_step, 0.01);

    double t_proj = 0.0;
    double min_dist_to_start = 9999.0;
    for (double t = 0.0; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist_to_start = (pos_t - start_pt_).norm();
      if (dist_to_start < min_dist_to_start)
      {
        min_dist_to_start = dist_to_start;
        t_proj = t;
      }
    }

    double target_t = duration;
    double total_dist = 0.0;
    bool target_found = false;
    Eigen::Vector3d prev_pos = planner_manager_->global_data_.getPosition(t_proj);
    local_target_pt_ = end_pt_;

    for (double t = t_proj; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      total_dist += (pos_t - prev_pos).norm();
      if (total_dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        target_found = true;
        break;
      }
      prev_pos = pos_t;
    }
    planner_manager_->global_data_.last_progress_time_ = target_found ? target_t : duration;

    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancy(pt, estimateYawFromSegment(odom_pos_, pt));
    };

    if (targetOccupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;

      for (double dt = 0.0; dt <= planner_manager_->global_data_.global_duration_; dt += t_step)
      {
        double t_forward = target_t + dt;
        if (t_forward <= planner_manager_->global_data_.global_duration_)
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_forward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, t_proj))
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_backward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (found_free_target)
      {
        ROS_WARN_THROTTLE(1.0, "Local target in collision, adjusted to a nearby collision-free point.");
        target_t = adjusted_t;
      }
      else
      {
        ROS_WARN_THROTTLE(1.0, "Local target in collision and no nearby collision-free target was found.");
      }
    }

    const double braking_distance = (max_vel * max_vel) / (2 * max_acc);
    const bool near_final_goal =
        (end_pt_ - local_target_pt_).head<2>().norm() < braking_distance;

    // A local horizon is not a stopping point.  On a straight, non-final
    // segment, explicitly carry a cruise-speed boundary condition to the
    // B-spline.  Previously the global polynomial velocity at target_t could
    // be below max_vel, leaving each short local trajectory with a persistent
    // ~0.5 m/s reference even though the configured limit was 0.60 m/s.
    // Keep corners and the true final approach on the original logic.
    bool straight_local_segment = false;
    const Eigen::Vector2d start_tangent =
        (planner_manager_->global_data_.getPosition(
             std::min(duration, t_proj + t_step)) -
         planner_manager_->global_data_.getPosition(t_proj))
            .head<2>();
    const Eigen::Vector2d target_tangent =
        (planner_manager_->global_data_.getPosition(
             std::min(duration, target_t + t_step)) -
         planner_manager_->global_data_.getPosition(
             std::max(0.0, target_t - t_step)))
            .head<2>();
    if (start_tangent.norm() > 1e-3 && target_tangent.norm() > 1e-3)
    {
      const double tangent_cos =
          start_tangent.dot(target_tangent) /
          (start_tangent.norm() * target_tangent.norm());
      straight_local_segment = tangent_cos >= std::cos(20.0 * M_PI / 180.0);
    }

    if (!near_final_goal && straight_local_segment)
    {
      const Eigen::Vector2d tangent = target_tangent.normalized();
      local_target_vel_.setZero();
      local_target_vel_.x() = max_vel * tangent.x();
      local_target_vel_.y() = max_vel * tangent.y();
      ROS_INFO_THROTTLE(
          1.0,
          "[SCAN cruise] straight local segment: target speed %.3f m/s.",
          max_vel);
    }
    else if (near_final_goal)
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      if (local_target_vel_.norm() > max_vel)
        local_target_vel_ = local_target_vel_.normalized() * max_vel;
      // cout << "AA" << endl;
    }
    return true;
  }

} // namespace scan_planner
