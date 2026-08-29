#ifndef _SCAN_REPLAN_FSM_H_
#define _SCAN_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/Imu.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <vector>
#include <visualization_msgs/Marker.h>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <scan_planner/Bspline.h>
#include <scan_planner/DataDisp.h>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>

using std::vector;

namespace scan_planner
{

  class SCANReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP
    };
    enum NAVI_MODE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFERENCE_PATH = 3,
    };

    /* planning utils */
    SCANPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    scan_planner::DataDisp data_disp_;

    /* parameters */
    int navi_mode_; // 1 manual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    std::vector<Eigen::Vector3d> preset_waypoints_;
    int waypoint_num_;
    double planning_horizon_;
    double emergency_time_;
    double reanchor_tracking_error_;
    double new_goal_distance_threshold_;
    double reference_path_min_update_interval_;
    double replan_retry_interval_;
    double planar_goal_tolerance_;
    double initial_heading_max_error_;
    double initial_heading_lookahead_;
    double initial_heading_clearance_;
    double initial_heading_path_blend_;
    double initial_heading_min_speed_;
    double stationary_start_speed_threshold_;
    double moving_speed_threshold_;
    double stationary_confirm_time_;
    double no_progress_distance_;
    double no_progress_time_;
    double low_speed_initial_tangent_error_;
    double path_initial_tangent_error_;
    double previous_trajectory_max_tracking_error_;
    double rotation_collision_sample_angle_;
    double maximum_initial_tangent_error_;
    double initial_tangent_check_time_;
    double keep_previous_trajectory_min_remaining_;
    bool reference_path_fallback_enabled_;
    double rviz_goal_height_;
    double self_inflation_z_up_, self_inflation_z_down_;
    double self_double_cylinder_radius_, self_double_cylinder_offset_;
    double self_collision_double_cylinder_radius_;
    bool self_rectangular_footprint_;
    double self_footprint_half_length_, self_footprint_half_width_,
        self_footprint_padding_;
    std::string self_inflation_frame_id_;

    /* planning data */
    bool trigger_, have_target_, have_odom_, have_new_target_;
    // A navigation-task switch is different from an ordinary refresh of the
    // same global path. Until a B-spline for the new task is published, the
    // old task's derivatives and trajectory must not be used as a fallback.
    bool reference_switch_pending_;
    bool have_completed_planar_goal_;
    bool rviz_height_ready_;
    bool execution_frozen_;
    bool require_heading_alignment_;
    // A rotate-only alignment is a planning sub-state, not an optimizer
    // failure.  While it is active the controller owns yaw motion and the
    // local optimizer must remain idle.
    bool heading_alignment_active_;
    bool alignment_release_replan_pending_;
    bool pending_alignment_path_valid_;
    nav_msgs::Path pending_alignment_path_;
    bool heading_alignment_request_valid_;
    bool heading_alignment_blocked_;
    Eigen::Vector2d heading_alignment_goal_;
    bool enable_fail_safe_, need_hover_stop_;
    FSM_EXEC_STATE exec_state_;
    int continuously_called_times_{0};
    int replan_fail_count_{0};
    int max_replan_fail_count_{1000};
    int actual_collision_count_{0};
    int actual_collision_confirm_cycles_{2};
    ros::Time last_freeze_update_time_;
    ros::Time last_reference_path_accept_time_;
    ros::Time last_replan_attempt_time_;
    ros::Time stationary_since_;
    ros::Time progress_anchor_time_;
    Eigen::Vector2d progress_anchor_position_{Eigen::Vector2d::Zero()};

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    Eigen::Vector2d completed_planar_goal_;
    std::vector<Eigen::Vector3d> active_waypoints_;
    // Dense, obstacle-aware geometry received on /initial_path.  Local goals
    // are selected on this polyline; the global min-snap trajectory remains a
    // timing/initialization aid and is not allowed to change route topology.
    std::vector<Eigen::Vector3d> reference_waypoints_;
    std::vector<double> reference_arc_lengths_;
    double reference_progress_arc_{0.0};
    std::size_t reference_progress_segment_{0};
    double local_target_reference_arc_{0.0};
    int current_wp_;

    bool flag_escape_emergency_;

    /* ROS utils */
    ros::NodeHandle node_;
    ros::Timer exec_timer_, safety_timer_;
    ros::Subscriber goal_sub_, odom_sub_, path_sub_, execution_frozen_sub_,
        reset_sub_, trajectory_reset_sub_, force_replan_sub_, cancel_goal_sub_,
        heading_alignment_sub_, heading_alignment_active_sub_;
    ros::Publisher replan_pub_, new_pub_, bspline_pub_, data_disp_pub_,
        self_inflation_pub_, planning_status_pub_, trajectory_reset_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromCurrentTraj();
    void setStartStateFromOdomOrCurrentTraj();
    void setStartStateForReferenceSwitch();
    void invalidatePreviousTrajectoryForReferenceSwitch();
    void applyInitialHeadingPreference();
    bool referenceHeadingAtRobot(double &heading) const;
    bool initialHeadingCorridorIsFree(double heading) const;
    bool initialRotationSweepIsFree(double start_heading,
                                    double target_heading) const;
    bool stationaryRecoveryActive() const;
    double adaptiveInitialTangentLimit(bool use_reference_path_heading) const;
    bool trajectoryInitialDirectionConsistent(const LocalTrajData &trajectory,
                                              double &maximum_error,
                                              bool use_reference_path_heading) const;
    bool previousTrajectoryIsUsable(const LocalTrajData &trajectory) const;
    std::vector<Eigen::Vector3d> buildReferenceFallbackGuide() const;

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void planGlobalTrajbyGivenWps();
    bool planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints);
    bool planNextWaypoint();
    bool isWaypointSequenceMode() const;
    bool adjustGlobalTargetIfOccupied();
    bool getLocalTarget();
    void rebuildReferenceArcLengths();
    Eigen::Vector3d sampleReferencePath(double arc_length,
                                        std::size_t *segment_index) const;
    double referencePathYaw(std::size_t segment_index) const;
    void finishProcess();
    void publishSelfInflationMarker();
    double getOdomYaw() const;
    double estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    void updateLocalTrajTimeFreeze();
    void publishPlanningStatus(const std::string &status);
    void clearNavigationState(bool clear_local_map,
                              const std::string &status);
    bool replanRetryReady();
    bool planarGoalReached() const;
    void completePlanarGoal(const char *source);

    /* ROS functions */
    void execFSMCallback(const ros::TimerEvent &e);
    void checkCollisionCallback(const ros::TimerEvent &e);
    void rvizGoalCallback(const geometry_msgs::PoseStampedConstPtr &msg);
    void waypointCallback(const nav_msgs::PathConstPtr &msg);
    void pathCallback(const nav_msgs::PathConstPtr &msg);
    void odometryCallback(const nav_msgs::OdometryConstPtr &msg);
    void executionFrozenCallback(const std_msgs::BoolConstPtr &msg);
    void headingAlignmentCallback(const std_msgs::BoolConstPtr &msg);
    void headingAlignmentActiveCallback(const std_msgs::BoolConstPtr &msg);
    void forceReplanCallback(const std_msgs::EmptyConstPtr &msg);
    void resetCallback(const std_msgs::EmptyConstPtr &msg);
    void cancelGoalCallback(const std_msgs::EmptyConstPtr &msg);
    void trajectoryResetCallback(const std_msgs::EmptyConstPtr &msg);

    bool checkCollision();

  public:
    SCANReplanFSM(/* args */)
    {
    }
    ~SCANReplanFSM()
    {
    }

    void init(ros::NodeHandle &nh);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace scan_planner

#endif
