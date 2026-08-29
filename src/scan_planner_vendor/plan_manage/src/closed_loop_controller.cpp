#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include <Eigen/Eigen>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <tf/tf.h>
#include <visualization_msgs/MarkerArray.h>

#include "bspline_opt/uniform_bspline.h"
#include "scan_planner/Bspline.h"

namespace
{
using scan_planner::UniformBspline;

constexpr double kMaxVYawLimit = 1.0;

ros::Publisher cmd_vel_pub;
ros::Publisher execution_frozen_pub;
ros::Publisher heading_alignment_active_pub;
ros::Publisher force_replan_pub;
ros::Publisher obstacle_clearance_pub;
ros::Publisher obstacle_speed_limit_pub;
ros::Publisher obstacle_speed_state_pub;
ros::Publisher obstacle_speed_marker_pub;
ros::Publisher planned_speed_pub;
ros::Subscriber bspline_sub;
ros::Subscriber odom_sub;
ros::Subscriber reset_sub;
ros::Subscriber trajectory_reset_sub;
ros::Subscriber cancel_goal_sub;
ros::Subscriber occupancy_sub;
ros::Subscriber heading_alignment_sub;
ros::Timer cmd_timer;

bool receive_traj = false;
bool have_odom = false;
bool trajectory_rejected = false;
bool aligning_heading = false;
bool alignment_target_valid = false;
bool require_heading_alignment = false;
bool alignment_request_consumed = false;
bool alignment_replan_pending = false;
bool published_alignment_active = false;
bool tracking_error_latched = false;
bool heading_reference_valid = false;
bool first_control_sample = false;
std::vector<UniformBspline> traj;
double traj_duration = 0.0;
std::int64_t traj_id = -1;

Eigen::Vector3d odom_pos = Eigen::Vector3d::Zero();
Eigen::Vector3d odom_vel = Eigen::Vector3d::Zero();
double odom_yaw = 0.0;
double odom_planar_speed = 0.0;
double alignment_target_yaw = 0.0;
double heading_reference_yaw = 0.0;

double exec_time = 0.0;
ros::Time last_update_time;
ros::Time trajectory_receive_time;
ros::Time trajectory_start_time;
ros::Time last_tracking_trace_time;
ros::Time last_heading_reference_time;

double time_forward;
double heading_lookahead_distance;
double heading_cross_track_limit;
double max_heading_reference_rate;
double heading_error_threshold;
double rotate_only_heading_threshold;
double heading_release_threshold;
double minimum_heading_speed_scale;
double kp_pos;
double kp_yaw;
double max_vx;
double max_vy;
double max_vyaw;
double max_yaw_accel;
double finish_dist;
double max_trajectory_start_error;
double max_tracking_error;
double maximum_initial_tangent_error;
double initial_tangent_check_time;
double rejected_trajectory_replan_period;
double stationary_start_speed_threshold;
double moving_speed_threshold;
double stationary_confirm_time;
double no_progress_distance;
double no_progress_time;
double low_speed_initial_tangent_error;
double maximum_stationary_alignment_error;
bool adaptive_trajectory_clock;
double minimum_trajectory_time_scale;
double trajectory_clock_speed_epsilon;
int tracking_error_confirm_cycles;
int tracking_error_cycles = 0;
std::string body_pose_topic;

ros::Time stationary_since;
ros::Time progress_anchor_time;
Eigen::Vector2d progress_anchor_position = Eigen::Vector2d::Zero();

bool obstacle_speed_control_enabled;
bool have_obstacle_clearance = false;
bool obstacle_slow_active = false;
bool obstacle_critical = false;
bool obstacle_check_forward_only = true;
double obstacle_max_forward_speed;
double obstacle_min_forward_speed;
double obstacle_slow_distance;
double obstacle_critical_distance;
double obstacle_release_distance;
double obstacle_max_acceleration;
double obstacle_max_deceleration;
double obstacle_distance_filter_alpha;
double obstacle_double_cylinder_radius;
double obstacle_double_cylinder_offset;
double obstacle_query_z_below_body;
double obstacle_query_z_above_body;
double obstacle_critical_replan_period;
double obstacle_forward_sector_half_angle;
double obstacle_occupancy_timeout;
int obstacle_critical_confirm_frames;
int obstacle_critical_release_confirm_frames;
int obstacle_critical_cycles = 0;
int obstacle_clear_cycles = 0;
double raw_obstacle_clearance = std::numeric_limits<double>::infinity();
double filtered_obstacle_clearance = std::numeric_limits<double>::infinity();
double smoothed_obstacle_speed_limit = 0.0;
std::string obstacle_occupancy_topic;
std::string obstacle_frame_id;
std::string obstacle_speed_state = "NO_DATA";

double last_yaw_cmd = 0.0;
ros::Time last_yaw_cmd_time;
ros::Time last_rejected_trajectory_replan_time;
ros::Time last_critical_obstacle_replan_time;
ros::Time last_obstacle_speed_limit_time;
ros::Time last_obstacle_debug_time;
ros::Time last_obstacle_occupancy_time;

bool loadRequiredParam(const ros::NodeHandle &nh, const std::string &name, double &value)
{
  if (nh.getParam(name, value))
    return true;

  ROS_ERROR_STREAM("[closed_loop_controller] missing required private parameter ~" << name);
  return false;
}

bool loadParams(const ros::NodeHandle &nh)
{
  bool ok = true;
  ros::param::param<std::string>("/body_pose_topic", body_pose_topic, std::string("/quad_0/body_pose"));
  ok &= loadRequiredParam(nh, "time_forward", time_forward);
  ok &= loadRequiredParam(nh, "heading_lookahead_distance",
                          heading_lookahead_distance);
  ok &= loadRequiredParam(nh, "heading_cross_track_limit",
                          heading_cross_track_limit);
  ok &= loadRequiredParam(nh, "max_heading_reference_rate",
                          max_heading_reference_rate);
  ok &= loadRequiredParam(nh, "heading_error_threshold", heading_error_threshold);
  nh.param("rotate_only_heading_threshold",
           rotate_only_heading_threshold, 1.40);
  ok &= loadRequiredParam(nh, "heading_release_threshold",
                          heading_release_threshold);
  ok &= loadRequiredParam(nh, "minimum_heading_speed_scale",
                          minimum_heading_speed_scale);
  ok &= loadRequiredParam(nh, "kp_pos", kp_pos);
  ok &= loadRequiredParam(nh, "kp_yaw", kp_yaw);
  ok &= loadRequiredParam(nh, "max_vx", max_vx);
  ok &= loadRequiredParam(nh, "max_vy", max_vy);
  ok &= loadRequiredParam(nh, "max_vyaw", max_vyaw);
  ok &= loadRequiredParam(nh, "max_yaw_accel", max_yaw_accel);
  ok &= loadRequiredParam(nh, "finish_dist", finish_dist);
  ok &= loadRequiredParam(nh, "max_trajectory_start_error",
                          max_trajectory_start_error);
  ok &= loadRequiredParam(nh, "max_tracking_error", max_tracking_error);
  nh.param("maximum_initial_tangent_error",
           maximum_initial_tangent_error, 1.22);
  nh.param("initial_tangent_check_time",
           initial_tangent_check_time, 0.60);
  nh.param("tracking_error_confirm_cycles", tracking_error_confirm_cycles, 5);
  nh.param("rejected_trajectory_replan_period",
           rejected_trajectory_replan_period, 0.5);
  nh.param("stationary_start_speed_threshold",
           stationary_start_speed_threshold, 0.08);
  nh.param("moving_speed_threshold", moving_speed_threshold, 0.12);
  nh.param("stationary_confirm_time", stationary_confirm_time, 0.40);
  nh.param("no_progress_distance", no_progress_distance, 0.05);
  nh.param("no_progress_time", no_progress_time, 1.0);
  nh.param("low_speed_initial_tangent_error",
           low_speed_initial_tangent_error, 1.50);
  nh.param("maximum_stationary_alignment_error",
           maximum_stationary_alignment_error, M_PI);
  nh.param("adaptive_trajectory_clock", adaptive_trajectory_clock, true);
  nh.param("minimum_trajectory_time_scale",
           minimum_trajectory_time_scale, 0.15);
  nh.param("trajectory_clock_speed_epsilon",
           trajectory_clock_speed_epsilon, 0.05);
  nh.param("obstacle_speed_control/enable", obstacle_speed_control_enabled,
           true);
  nh.param("obstacle_speed_control/occupancy_topic",
           obstacle_occupancy_topic, std::string("/grid_map/occupancy"));
  nh.param("obstacle_speed_control/frame_id", obstacle_frame_id,
           std::string("odom"));
  nh.param("obstacle_speed_control/max_forward_speed",
           obstacle_max_forward_speed, 0.60);
  nh.param("obstacle_speed_control/min_forward_speed",
           obstacle_min_forward_speed, 0.15);
  nh.param("obstacle_speed_control/slow_distance", obstacle_slow_distance,
           0.20);
  nh.param("obstacle_speed_control/critical_distance",
           obstacle_critical_distance, 0.08);
  nh.param("obstacle_speed_control/release_distance",
           obstacle_release_distance, 0.24);
  nh.param("obstacle_speed_control/max_acceleration",
           obstacle_max_acceleration, 0.50);
  nh.param("obstacle_speed_control/max_deceleration",
           obstacle_max_deceleration, 0.60);
  nh.param("obstacle_speed_control/distance_filter_alpha",
           obstacle_distance_filter_alpha, 0.40);
  nh.param("obstacle_speed_control/double_cylinder_radius",
           obstacle_double_cylinder_radius, 0.17);
  nh.param("obstacle_speed_control/double_cylinder_offset",
           obstacle_double_cylinder_offset, 0.05);
  nh.param("obstacle_speed_control/query_z_below_body",
           obstacle_query_z_below_body, 0.30);
  nh.param("obstacle_speed_control/query_z_above_body",
           obstacle_query_z_above_body, 0.05);
  nh.param("obstacle_speed_control/critical_replan_period",
           obstacle_critical_replan_period, 0.50);
  nh.param("obstacle_speed_control/check_forward_only",
           obstacle_check_forward_only, true);
  nh.param("obstacle_speed_control/forward_sector_half_angle",
           obstacle_forward_sector_half_angle, 0.87);
  nh.param("obstacle_speed_control/occupancy_timeout",
           obstacle_occupancy_timeout, 0.50);
  nh.param("obstacle_speed_control/critical_confirm_frames",
           obstacle_critical_confirm_frames, 3);
  nh.param("obstacle_speed_control/critical_release_confirm_frames",
           obstacle_critical_release_confirm_frames, 2);
  if (ok && (!std::isfinite(time_forward) || time_forward < 0.0 ||
             !std::isfinite(heading_lookahead_distance) ||
             heading_lookahead_distance <= 0.0 ||
             !std::isfinite(heading_cross_track_limit) ||
             heading_cross_track_limit < 0.0 ||
             heading_cross_track_limit > M_PI_2 ||
             !std::isfinite(max_heading_reference_rate) ||
             max_heading_reference_rate <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] invalid spatial heading look-ahead parameters.");
    ok = false;
  }
  if (ok && tracking_error_confirm_cycles < 1)
  {
    ROS_ERROR("[closed_loop_controller] tracking_error_confirm_cycles must be >= 1.");
    ok = false;
  }
  if (ok && (!std::isfinite(max_trajectory_start_error) ||
             max_trajectory_start_error <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] max_trajectory_start_error must be positive.");
    ok = false;
  }
  if (ok && (!std::isfinite(max_tracking_error) ||
             max_tracking_error <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] max_tracking_error must be positive.");
    ok = false;
  }
  if (ok && (!std::isfinite(maximum_initial_tangent_error) ||
             maximum_initial_tangent_error < 0.35 ||
             maximum_initial_tangent_error > M_PI_2 ||
             !std::isfinite(initial_tangent_check_time) ||
             initial_tangent_check_time <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] invalid initial tangent guard parameters.");
    ok = false;
  }
  if (ok && (!std::isfinite(rejected_trajectory_replan_period) ||
             rejected_trajectory_replan_period <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] rejected_trajectory_replan_period must be positive.");
    ok = false;
  }
  if (ok && (!std::isfinite(stationary_start_speed_threshold) ||
             stationary_start_speed_threshold <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] stationary_start_speed_threshold must be positive.");
    ok = false;
  }
  if (ok && (!std::isfinite(moving_speed_threshold) ||
             moving_speed_threshold < stationary_start_speed_threshold ||
             !std::isfinite(stationary_confirm_time) ||
             stationary_confirm_time <= 0.0 ||
             !std::isfinite(no_progress_distance) ||
             no_progress_distance <= 0.0 ||
             !std::isfinite(no_progress_time) ||
             no_progress_time <= 0.0 ||
             !std::isfinite(low_speed_initial_tangent_error) ||
             low_speed_initial_tangent_error < maximum_initial_tangent_error ||
             low_speed_initial_tangent_error > M_PI_2 ||
             !std::isfinite(maximum_stationary_alignment_error) ||
             maximum_stationary_alignment_error < low_speed_initial_tangent_error ||
             maximum_stationary_alignment_error > M_PI ||
             !std::isfinite(minimum_trajectory_time_scale) ||
             minimum_trajectory_time_scale <= 0.0 ||
             minimum_trajectory_time_scale > 1.0 ||
             !std::isfinite(trajectory_clock_speed_epsilon) ||
             trajectory_clock_speed_epsilon <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] invalid adaptive stationary-recovery parameters.");
    ok = false;
  }
  if (ok && obstacle_speed_control_enabled &&
      (!std::isfinite(obstacle_max_forward_speed) ||
       !std::isfinite(obstacle_min_forward_speed) ||
       obstacle_min_forward_speed < 0.0 ||
       obstacle_max_forward_speed <= 0.0 ||
       obstacle_min_forward_speed > obstacle_max_forward_speed ||
       obstacle_max_forward_speed > max_vx + 1e-6 ||
       !std::isfinite(obstacle_critical_distance) ||
       !std::isfinite(obstacle_slow_distance) ||
       !std::isfinite(obstacle_release_distance) ||
       obstacle_critical_distance < 0.0 ||
       obstacle_slow_distance <= obstacle_critical_distance ||
       obstacle_release_distance <= obstacle_slow_distance ||
       !std::isfinite(obstacle_max_acceleration) ||
       !std::isfinite(obstacle_max_deceleration) ||
       obstacle_max_acceleration <= 0.0 ||
       obstacle_max_deceleration <= 0.0 ||
       !std::isfinite(obstacle_distance_filter_alpha) ||
       obstacle_distance_filter_alpha <= 0.0 ||
       obstacle_distance_filter_alpha > 1.0 ||
       !std::isfinite(obstacle_double_cylinder_radius) ||
       obstacle_double_cylinder_radius <= 0.0 ||
       !std::isfinite(obstacle_double_cylinder_offset) ||
       obstacle_double_cylinder_offset < 0.0 ||
       !std::isfinite(obstacle_query_z_below_body) ||
       !std::isfinite(obstacle_query_z_above_body) ||
       obstacle_query_z_below_body < 0.0 ||
       obstacle_query_z_above_body < 0.0 ||
       !std::isfinite(obstacle_critical_replan_period) ||
       obstacle_critical_replan_period <= 0.0 ||
       !std::isfinite(obstacle_forward_sector_half_angle) ||
       obstacle_forward_sector_half_angle <= 0.0 ||
       obstacle_forward_sector_half_angle > M_PI ||
       !std::isfinite(obstacle_occupancy_timeout) ||
       obstacle_occupancy_timeout <= 0.0 ||
       obstacle_critical_confirm_frames < 1 ||
       obstacle_critical_release_confirm_frames < 1))
  {
    ROS_ERROR("[closed_loop_controller] invalid obstacle_speed_control parameters.");
    ok = false;
  }
  if (ok && max_vyaw > kMaxVYawLimit)
  {
    ROS_WARN("[closed_loop_controller] cap max_vyaw %.3f to %.3f rad/s.", max_vyaw, kMaxVYawLimit);
    max_vyaw = kMaxVYawLimit;
  }
  if (ok && (heading_release_threshold < 0.0 ||
             heading_error_threshold <= heading_release_threshold ||
             rotate_only_heading_threshold <= heading_error_threshold ||
             rotate_only_heading_threshold > M_PI))
  {
    ROS_ERROR(
        "[closed_loop_controller] require 0 <= heading_release_threshold "
        "< heading_error_threshold < rotate_only_heading_threshold <= pi.");
    ok = false;
  }
  if (ok && (!std::isfinite(minimum_heading_speed_scale) ||
             minimum_heading_speed_scale < 0.0 ||
             minimum_heading_speed_scale > 1.0))
  {
    ROS_ERROR("[closed_loop_controller] minimum_heading_speed_scale must be in [0, 1].");
    ok = false;
  }
  if (ok && (!std::isfinite(max_yaw_accel) || max_yaw_accel <= 0.0))
  {
    ROS_ERROR("[closed_loop_controller] max_yaw_accel must be positive.");
    ok = false;
  }
  return ok;
}

double normalizeAngle(double angle)
{
  while (angle > M_PI)
    angle -= 2.0 * M_PI;
  while (angle < -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}

double clamp(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(max_value, value));
}

bool stationaryRecoveryActive(const ros::Time &now)
{
  if (!have_odom || stationary_since.isZero() ||
      progress_anchor_time.isZero() || now < stationary_since ||
      now < progress_anchor_time)
    return false;

  const bool stationary_confirmed =
      (now - stationary_since).toSec() >= stationary_confirm_time;
  const bool no_progress =
      (now - progress_anchor_time).toSec() >= no_progress_time;
  return stationary_confirmed && no_progress;
}

double adaptiveInitialTangentLimit()
{
  return odom_planar_speed <= moving_speed_threshold
             ? low_speed_initial_tangent_error
             : maximum_initial_tangent_error;
}

Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm)
{
  const double norm = value.norm();
  if (norm <= max_norm || norm < 1e-6)
    return value;
  return value / norm * max_norm;
}

double estimateRawDesiredYaw(double t_cur)
{
  const Eigen::Vector3d path_origin = traj[0].evaluateDeBoorT(t_cur);
  Eigen::Vector3d previous = path_origin;
  Eigen::Vector3d lookahead = path_origin;
  double accumulated_distance = 0.0;

  // A time-only look-ahead becomes almost coincident with the robot on a
  // slow/reparameterized spline.  The robot-to-point direction can then spin
  // through 2*pi when the A1 translates slightly during an in-place turn.
  // Walk along the spline until both the minimum time and minimum spatial
  // distance have been reached, so the reference direction stays geometric.
  const double sample_dt = 0.05;
  const double minimum_lookahead_time =
      std::min(traj_duration, t_cur + std::max(0.0, time_forward));
  for (double sample_time = std::min(traj_duration, t_cur + sample_dt);
       sample_time <= traj_duration + 1e-6;
       sample_time = std::min(traj_duration, sample_time + sample_dt))
  {
    lookahead = traj[0].evaluateDeBoorT(sample_time);
    accumulated_distance +=
        (lookahead.head<2>() - previous.head<2>()).norm();
    previous = lookahead;
    if (sample_time + 1e-6 >= minimum_lookahead_time &&
        accumulated_distance >= heading_lookahead_distance)
      break;
    if (sample_time >= traj_duration - 1e-6)
      break;
  }

  Eigen::Vector3d path_direction = lookahead - path_origin;
  if (path_direction.head<2>().squaredNorm() < 1e-4)
    path_direction = traj[1].evaluateDeBoorT(t_cur);
  if (path_direction.head<2>().squaredNorm() < 1e-4)
    return odom_yaw;

  const double path_yaw =
      std::atan2(path_direction(1), path_direction(0));

  // Retain cross-track correction for the non-holonomic A1 interface, but
  // bound it so a nearby look-ahead point can never reverse the path heading.
  const Eigen::Vector3d pursuit_direction = lookahead - odom_pos;
  if (pursuit_direction.head<2>().squaredNorm() < 1e-4)
    return path_yaw;

  const double pursuit_yaw =
      std::atan2(pursuit_direction(1), pursuit_direction(0));
  const double correction =
      clamp(normalizeAngle(pursuit_yaw - path_yaw),
            -heading_cross_track_limit, heading_cross_track_limit);
  return normalizeAngle(path_yaw + correction);
}

double stabilizeHeadingReference(double raw_yaw, const ros::Time &now)
{
  if (!heading_reference_valid || last_heading_reference_time.isZero())
  {
    heading_reference_yaw = raw_yaw;
    heading_reference_valid = true;
    last_heading_reference_time = now;
    return heading_reference_yaw;
  }

  double dt = (now - last_heading_reference_time).toSec();
  if (dt <= 0.0 || dt > 0.2)
    dt = 0.01;
  const double difference =
      normalizeAngle(raw_yaw - heading_reference_yaw);
  const double maximum_change = max_heading_reference_rate * dt;
  const double limited_change =
      clamp(difference, -maximum_change, maximum_change);
  if (std::abs(difference) > maximum_change + 1e-6)
  {
    ROS_WARN_STREAM_THROTTLE(
        1.0,
        "[closed_loop_controller] limit heading reference jump from "
            << heading_reference_yaw << " to " << raw_yaw << ".");
  }
  heading_reference_yaw =
      normalizeAngle(heading_reference_yaw + limited_change);
  last_heading_reference_time = now;
  return heading_reference_yaw;
}

void publishStop(double vyaw = 0.0)
{
  geometry_msgs::Twist cmd;
  cmd.angular.z = clamp(vyaw, -max_vyaw, max_vyaw);
  cmd_vel_pub.publish(cmd);
  last_yaw_cmd = cmd.angular.z;
  last_yaw_cmd_time = ros::Time::now();
}

double rateLimitedYawCommand(double target, const ros::Time &now)
{
  if (last_yaw_cmd_time.isZero())
    return 0.0;

  double dt = (now - last_yaw_cmd_time).toSec();
  if (dt <= 0.0 || dt > 0.2)
    dt = 0.01;
  const double maximum_change = max_yaw_accel * dt;
  return clamp(target, last_yaw_cmd - maximum_change,
               last_yaw_cmd + maximum_change);
}

void publishExecutionFrozen(bool frozen)
{
  std_msgs::Bool msg;
  msg.data = frozen;
  execution_frozen_pub.publish(msg);
}

void publishHeadingAlignmentActive(bool active)
{
  if (active == published_alignment_active)
    return;
  published_alignment_active = active;
  std_msgs::Bool msg;
  msg.data = active;
  heading_alignment_active_pub.publish(msg);
}

void headingAlignmentCallback(const std_msgs::BoolConstPtr &msg)
{
  if (!msg) return;
  require_heading_alignment = msg->data;
  if (!require_heading_alignment)
    alignment_request_consumed = false;
}

void requestRejectedTrajectoryReplan(const ros::Time &now, bool immediate)
{
  if (!immediate && !last_rejected_trajectory_replan_time.isZero())
  {
    const double elapsed =
        (now - last_rejected_trajectory_replan_time).toSec();
    if (elapsed >= 0.0 && elapsed < rejected_trajectory_replan_period)
      return;
  }

  force_replan_pub.publish(std_msgs::Empty());
  last_rejected_trajectory_replan_time = now;
  ROS_WARN_THROTTLE(
      1.0,
      "[closed_loop_controller] rejected trajectory; request a new truth-anchored trajectory.");
}

double obstacleSpeedLimitFromClearance(double clearance)
{
  if (clearance <= obstacle_critical_distance)
    return 0.0;
  if (clearance >= obstacle_slow_distance)
    return obstacle_max_forward_speed;

  const double ratio =
      (clearance - obstacle_critical_distance) /
      (obstacle_slow_distance - obstacle_critical_distance);
  return obstacle_min_forward_speed +
      ratio * (obstacle_max_forward_speed - obstacle_min_forward_speed);
}

void updateObstacleSpeedState()
{
  if (!have_obstacle_clearance)
  {
    obstacle_slow_active = false;
    obstacle_critical = false;
    obstacle_critical_cycles = 0;
    obstacle_clear_cycles = 0;
    obstacle_speed_state = "NO_DATA";
    return;
  }

  // Use the low-pass value for both entering and leaving CRITICAL.  The
  // previous min(raw, filtered) rule let one spurious/self point override the
  // filter and freeze the robot immediately.  A short temporal confirmation
  // makes the safety stop robust to a single bad occupancy voxel.
  const double effective_clearance = filtered_obstacle_clearance;
  if (effective_clearance <= obstacle_critical_distance)
  {
    ++obstacle_critical_cycles;
    obstacle_clear_cycles = 0;
    if (!obstacle_critical &&
        obstacle_critical_cycles >= obstacle_critical_confirm_frames)
      obstacle_critical = true;
  }
  else
  {
    obstacle_critical_cycles = 0;
    ++obstacle_clear_cycles;
    if (obstacle_critical &&
        obstacle_clear_cycles >= obstacle_critical_release_confirm_frames)
      obstacle_critical = false;
  }

  if (!obstacle_slow_active && effective_clearance < obstacle_slow_distance)
    obstacle_slow_active = true;
  else if (obstacle_slow_active &&
           filtered_obstacle_clearance > obstacle_release_distance)
    obstacle_slow_active = false;

  obstacle_speed_state = obstacle_critical
                             ? "CRITICAL"
                             : (obstacle_slow_active ? "SLOW" : "NORMAL");
}

void occupancyCallback(const sensor_msgs::PointCloud2ConstPtr &msg)
{
  if (!obstacle_speed_control_enabled || !have_odom)
    return;

  if (!msg->header.frame_id.empty() &&
      msg->header.frame_id != obstacle_frame_id)
  {
    ROS_ERROR_THROTTLE(
        1.0,
        "[closed_loop_controller] obstacle cloud frame '%s' does not match '%s'; ignore it.",
        msg->header.frame_id.c_str(), obstacle_frame_id.c_str());
    return;
  }

  const double c = std::cos(odom_yaw);
  const double s = std::sin(odom_yaw);
  const Eigen::Vector2d heading(c, s);
  const Eigen::Vector2d body_center = odom_pos.head<2>();
  const Eigen::Vector2d front_center =
      body_center + obstacle_double_cylinder_offset * heading;
  const Eigen::Vector2d rear_center =
      body_center - obstacle_double_cylinder_offset * heading;
  const double minimum_z = odom_pos.z() - obstacle_query_z_below_body;
  const double maximum_z = odom_pos.z() + obstacle_query_z_above_body;
  const double query_radius = obstacle_double_cylinder_radius +
      obstacle_double_cylinder_offset + obstacle_release_distance + 0.10;
  const double query_radius_sq = query_radius * query_radius;

  double nearest_clearance = std::numeric_limits<double>::infinity();
  try
  {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
    {
      const double x = *iter_x;
      const double y = *iter_y;
      const double z = *iter_z;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
          z < minimum_z || z > maximum_z)
        continue;

      const Eigen::Vector2d point(x, y);
      if ((point - body_center).squaredNorm() > query_radius_sq)
        continue;

      // The speed limiter is intended to protect forward motion.  Side and
      // rear returns (including the robot's own legs/links) must not freeze a
      // forward trajectory when they are outside the planned travel sector.
      if (obstacle_check_forward_only)
      {
        const Eigen::Vector2d relative = point - body_center;
        const double forward = relative.dot(heading);
        const double lateral = std::abs(relative.x() * heading.y() -
                                         relative.y() * heading.x());
        if (std::atan2(lateral, forward) > obstacle_forward_sector_half_angle)
          continue;
      }

      const double clearance = std::min(
          (point - front_center).norm(), (point - rear_center).norm()) -
          obstacle_double_cylinder_radius;
      nearest_clearance = std::min(nearest_clearance, clearance);
    }
  }

  catch (const std::runtime_error &error)
  {
    ROS_ERROR_THROTTLE(
        1.0,
        "[closed_loop_controller] invalid occupancy PointCloud2: %s",
        error.what());
    return;
  }

  last_obstacle_occupancy_time = ros::Time::now();

  // No relevant occupied voxel inside the bounded query area means that the
  // robot is safely outside the release zone.  Use a finite observation so
  // the low-pass filter recovers smoothly instead of jumping to infinity.
  if (!std::isfinite(nearest_clearance))
    nearest_clearance = obstacle_release_distance + 0.10;
  nearest_clearance = std::max(0.0, nearest_clearance);

  raw_obstacle_clearance = nearest_clearance;
  if (!have_obstacle_clearance ||
      !std::isfinite(filtered_obstacle_clearance))
  {
    filtered_obstacle_clearance = raw_obstacle_clearance;
    have_obstacle_clearance = true;
  }
  else
  {
    filtered_obstacle_clearance =
        obstacle_distance_filter_alpha * raw_obstacle_clearance +
        (1.0 - obstacle_distance_filter_alpha) *
            filtered_obstacle_clearance;
  }
  updateObstacleSpeedState();
}

void clearStaleObstacleObservation(const ros::Time &now)
{
  if (last_obstacle_occupancy_time.isZero())
    return;

  const double age = (now - last_obstacle_occupancy_time).toSec();
  if (age < 0.0 || age <= obstacle_occupancy_timeout)
    return;

  // Do not keep a previous critical stop forever if the occupancy publisher
  // has stopped or a floor/map transition replaced its data.
  have_obstacle_clearance = false;
  obstacle_slow_active = false;
  obstacle_critical = false;
  obstacle_critical_cycles = 0;
  obstacle_clear_cycles = 0;
  raw_obstacle_clearance = std::numeric_limits<double>::infinity();
  filtered_obstacle_clearance = std::numeric_limits<double>::infinity();
  obstacle_speed_state = "NO_DATA";
}

double updateSmoothedObstacleSpeedLimit(double target_limit,
                                        const ros::Time &now)
{
  if (last_obstacle_speed_limit_time.isZero())
  {
    last_obstacle_speed_limit_time = now;
    smoothed_obstacle_speed_limit = obstacle_max_forward_speed;
  }

  double dt = (now - last_obstacle_speed_limit_time).toSec();
  last_obstacle_speed_limit_time = now;
  if (dt <= 0.0 || dt > 0.2)
    dt = 0.01;

  const double rate = target_limit < smoothed_obstacle_speed_limit
                          ? obstacle_max_deceleration
                          : obstacle_max_acceleration;
  const double maximum_change = rate * dt;
  smoothed_obstacle_speed_limit = clamp(
      target_limit,
      smoothed_obstacle_speed_limit - maximum_change,
      smoothed_obstacle_speed_limit + maximum_change);
  return smoothed_obstacle_speed_limit;
}

void requestCriticalObstacleReplan(const ros::Time &now)
{
  if (!last_critical_obstacle_replan_time.isZero())
  {
    const double elapsed =
        (now - last_critical_obstacle_replan_time).toSec();
    if (elapsed >= 0.0 && elapsed < obstacle_critical_replan_period)
      return;
  }
  force_replan_pub.publish(std_msgs::Empty());
  last_critical_obstacle_replan_time = now;
  ROS_ERROR_THROTTLE(
      1.0,
      "[closed_loop_controller] obstacle clearance %.3f m is critical; stop translation and replan.",
      filtered_obstacle_clearance);
}

visualization_msgs::Marker makeClearanceCircle(
    int id, const Eigen::Vector2d &center, double radius,
    float red, float green, float blue, double z)
{
  visualization_msgs::Marker marker;
  marker.header.frame_id = obstacle_frame_id;
  marker.header.stamp = ros::Time::now();
  marker.ns = "obstacle_speed_control";
  marker.id = id;
  marker.type = visualization_msgs::Marker::LINE_STRIP;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.015;
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = 0.85;
  marker.lifetime = ros::Duration(0.25);
  constexpr int samples = 48;
  marker.points.reserve(samples + 1);
  for (int i = 0; i <= samples; ++i)
  {
    const double angle = 2.0 * M_PI * i / samples;
    geometry_msgs::Point point;
    point.x = center.x() + radius * std::cos(angle);
    point.y = center.y() + radius * std::sin(angle);
    point.z = z;
    marker.points.push_back(point);
  }
  return marker;
}

void publishObstacleSpeedDebug(const ros::Time &now, double speed_limit)
{
  if (!obstacle_speed_control_enabled ||
      (!last_obstacle_debug_time.isZero() &&
       (now - last_obstacle_debug_time).toSec() < 0.10))
    return;
  last_obstacle_debug_time = now;

  std_msgs::Float64 clearance_msg;
  clearance_msg.data = have_obstacle_clearance
                           ? filtered_obstacle_clearance
                           : std::numeric_limits<double>::infinity();
  obstacle_clearance_pub.publish(clearance_msg);
  std_msgs::Float64 limit_msg;
  limit_msg.data = speed_limit;
  obstacle_speed_limit_pub.publish(limit_msg);
  std_msgs::String state_msg;
  state_msg.data = obstacle_speed_state;
  obstacle_speed_state_pub.publish(state_msg);

  const Eigen::Vector2d heading(std::cos(odom_yaw), std::sin(odom_yaw));
  const Eigen::Vector2d center = odom_pos.head<2>();
  const Eigen::Vector2d front =
      center + obstacle_double_cylinder_offset * heading;
  const Eigen::Vector2d rear =
      center - obstacle_double_cylinder_offset * heading;
  visualization_msgs::MarkerArray markers;
  markers.markers.push_back(makeClearanceCircle(
      0, front, obstacle_double_cylinder_radius, 0.1f, 0.7f, 1.0f,
      odom_pos.z()));
  markers.markers.push_back(makeClearanceCircle(
      1, rear, obstacle_double_cylinder_radius, 0.1f, 0.7f, 1.0f,
      odom_pos.z()));
  markers.markers.push_back(makeClearanceCircle(
      2, front, obstacle_double_cylinder_radius + obstacle_critical_distance,
      1.0f, 0.1f, 0.1f, odom_pos.z()));
  markers.markers.push_back(makeClearanceCircle(
      3, rear, obstacle_double_cylinder_radius + obstacle_critical_distance,
      1.0f, 0.1f, 0.1f, odom_pos.z()));
  markers.markers.push_back(makeClearanceCircle(
      4, front, obstacle_double_cylinder_radius + obstacle_slow_distance,
      1.0f, 0.65f, 0.0f, odom_pos.z()));
  markers.markers.push_back(makeClearanceCircle(
      5, rear, obstacle_double_cylinder_radius + obstacle_slow_distance,
      1.0f, 0.65f, 0.0f, odom_pos.z()));

  visualization_msgs::Marker text_marker;
  text_marker.header.frame_id = obstacle_frame_id;
  text_marker.header.stamp = now;
  text_marker.ns = "obstacle_speed_control";
  text_marker.id = 6;
  text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
  text_marker.action = visualization_msgs::Marker::ADD;
  text_marker.pose.position.x = odom_pos.x();
  text_marker.pose.position.y = odom_pos.y();
  text_marker.pose.position.z = odom_pos.z() + 0.65;
  text_marker.pose.orientation.w = 1.0;
  text_marker.scale.z = 0.16;
  text_marker.color.r = obstacle_critical ? 1.0f : 0.9f;
  text_marker.color.g = obstacle_critical ? 0.1f : 1.0f;
  text_marker.color.b = 0.1f;
  text_marker.color.a = 1.0;
  text_marker.lifetime = ros::Duration(0.25);
  text_marker.text = obstacle_speed_state + "  clearance=" +
      (have_obstacle_clearance
           ? std::to_string(filtered_obstacle_clearance).substr(0, 5)
           : std::string("inf")) +
      "m  vmax=" + std::to_string(speed_limit).substr(0, 4);
  markers.markers.push_back(text_marker);
  obstacle_speed_marker_pub.publish(markers);
}

void bsplineCallback(const scan_planner::BsplineConstPtr &msg)
{
  if (msg->traj_id <= traj_id)
  {
    ROS_WARN_STREAM_THROTTLE(
        1.0,
        "[closed_loop_controller] ignore stale/duplicate trajectory id="
            << msg->traj_id << " (current=" << traj_id << ").");
    return;
  }
  if (msg->pos_pts.size() < static_cast<size_t>(msg->order + 1) ||
      msg->knots.empty())
  {
    ROS_ERROR_STREAM("[closed_loop_controller] reject malformed bspline id="
                     << msg->traj_id << ".");
    return;
  }

  Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
  Eigen::VectorXd knots(msg->knots.size());

  for (size_t i = 0; i < msg->knots.size(); ++i)
    knots(i) = msg->knots[i];

  for (size_t i = 0; i < msg->pos_pts.size(); ++i)
  {
    pos_pts(0, i) = msg->pos_pts[i].x;
    pos_pts(1, i) = msg->pos_pts[i].y;
    pos_pts(2, i) = msg->pos_pts[i].z;
  }

  UniformBspline pos_traj(pos_pts, msg->order, 0.1);
  pos_traj.setKnot(knots);

  const Eigen::Vector3d trajectory_start = pos_traj.evaluateDeBoorT(0.0);
  const Eigen::Vector3d trajectory_end =
      pos_traj.evaluateDeBoorT(pos_traj.getTimeSum());
  const bool stationary_trajectory =
      (trajectory_end.head<2>() - trajectory_start.head<2>()).norm() < 0.02;
  const ros::Time callback_time = ros::Time::now();
  const bool stationary_recovery =
      have_odom && stationaryRecoveryActive(callback_time);
  const bool explicit_alignment =
      require_heading_alignment && !alignment_request_consumed;
  bool align_before_translation = false;
  double accepted_alignment_heading = odom_yaw;

  if (have_odom && !stationary_trajectory)
  {
    const double check_time = std::min(
        initial_tangent_check_time, pos_traj.getTimeSum());
    const Eigen::Vector3d check_point =
        pos_traj.evaluateDeBoorT(check_time);
    const Eigen::Vector2d initial_direction =
        check_point.head<2>() - trajectory_start.head<2>();
    if (initial_direction.norm() >= 0.02)
    {
      const double tangent_heading =
          std::atan2(initial_direction.y(), initial_direction.x());
      const double execution_heading =
          stationary_recovery
              ? odom_yaw
              : (heading_reference_valid ? heading_reference_yaw : odom_yaw);
      const double tangent_error = std::abs(
          normalizeAngle(tangent_heading - execution_heading));
      const double tangent_limit = adaptiveInitialTangentLimit();
      if (explicit_alignment)
      {
        // The FSM has already checked the complete double-cylinder rotation
        // sweep.  Accept the reverse-tangent trajectory once, but keep its
        // translation frozen until the body heading is aligned.
        align_before_translation = true;
        accepted_alignment_heading = tangent_heading;
        alignment_request_consumed = true;
        ROS_WARN_STREAM(
            "[closed_loop_controller] accept explicit heading alignment for B-spline id="
            << msg->traj_id << ".");
      }
      else if (stationary_recovery &&
          tangent_error <= maximum_stationary_alignment_error)
      {
        // The FSM only publishes this recovery trajectory after checking its
        // tangent against the global path and collision-checking the complete
        // in-place rotation sweep.  Latch that tangent and rotate once before
        // advancing spline time.  A stationary A1 may therefore perform a
        // complete 180-degree alignment without accepting reverse translation.
        align_before_translation =
            tangent_error > heading_release_threshold;
        accepted_alignment_heading = tangent_heading;
        ROS_WARN_STREAM(
            "[closed_loop_controller] accept stationary-recovery B-spline id="
            << msg->traj_id << " with heading change " << tangent_error
            << " rad; align before translation.");
      }
      else if (tangent_error > tangent_limit)
      {
        const bool keep_previous =
            !stationary_recovery && receive_traj && !traj.empty() &&
            exec_time < traj_duration - 0.15;
        traj_id = msg->traj_id;
        trajectory_rejected = true;
        requestRejectedTrajectoryReplan(callback_time, true);
        if (keep_previous)
        {
          ROS_ERROR_STREAM(
              "[closed_loop_controller] reject near-reversed B-spline id="
              << msg->traj_id << ": initial tangent differs by "
              << tangent_error << " rad; keep executing previous trajectory.");
          return;
        }

        receive_traj = false;
        aligning_heading = false;
        publishHeadingAlignmentActive(false);
        alignment_target_valid = false;
        heading_reference_valid = false;
        last_heading_reference_time = ros::Time();
        tracking_error_cycles = 0;
        traj.clear();
        publishExecutionFrozen(true);
        publishStop();
        ROS_ERROR_STREAM(
            "[closed_loop_controller] reject near-reversed B-spline id="
            << msg->traj_id << ": initial tangent differs by "
            << tangent_error << " rad (adaptive limit " << tangent_limit
            << ", stationary recovery=" << stationary_recovery
            << ") and no usable previous trajectory remains.");
        return;
      }
    }
  }

  if (have_odom)
  {
    const double start_error =
        (trajectory_start.head<2>() - odom_pos.head<2>()).norm();
    if (start_error > max_trajectory_start_error)
    {
      const ros::Time now = ros::Time::now();
      const bool keep_previous =
          !stationaryRecoveryActive(now) && receive_traj && !traj.empty() &&
          exec_time < traj_duration - 0.15;
      traj_id = msg->traj_id;
      trajectory_rejected = true;
      requestRejectedTrajectoryReplan(now, true);
      if (keep_previous)
      {
        ROS_ERROR_STREAM(
            "[closed_loop_controller] reject trajectory id=" << msg->traj_id
            << ": start is " << start_error
            << " m from truth odometry; keep executing previous trajectory.");
        return;
      }

      receive_traj = false;
      aligning_heading = false;
      publishHeadingAlignmentActive(false);
      alignment_target_valid = false;
      heading_reference_valid = false;
      last_heading_reference_time = ros::Time();
      tracking_error_cycles = 0;
      traj.clear();
      publishExecutionFrozen(true);
      publishStop();
      ROS_ERROR_STREAM(
          "[closed_loop_controller] reject trajectory id=" << msg->traj_id
          << ": start is " << start_error
          << " m from truth odometry (limit "
          << max_trajectory_start_error << " m).");
      return;
    }
  }

  traj.clear();
  traj.push_back(pos_traj);
  traj.push_back(traj[0].getDerivative());
  traj.push_back(traj[1].getDerivative());

  traj_duration = traj[0].getTimeSum();
  traj_id = msg->traj_id;
  const ros::Time now = ros::Time::now();
  trajectory_receive_time = now;
  trajectory_start_time = msg->start_time;
  exec_time = msg->start_time.isZero()
                  ? 0.0
                  : clamp((now - msg->start_time).toSec(), 0.0,
                          traj_duration);
  first_control_sample = true;
  last_update_time = now;
  receive_traj = true;
  trajectory_rejected = false;
  alignment_replan_pending = false;
  tracking_error_latched = false;
  tracking_error_cycles = 0;
  last_rejected_trajectory_replan_time = ros::Time();
  if (stationary_trajectory)
  {
    // EmergencyStop publishes a stationary B-spline.  It must cancel any
    // previously latched turn target instead of continuing to rotate.
    aligning_heading = false;
    alignment_target_valid = false;
    heading_reference_valid = false;
    last_heading_reference_time = ros::Time();
  }
  else if (align_before_translation)
  {
    aligning_heading = true;
    alignment_target_valid = true;
    alignment_target_yaw = accepted_alignment_heading;
    heading_reference_yaw = accepted_alignment_heading;
    heading_reference_valid = true;
    last_heading_reference_time = now;
  }
  publishHeadingAlignmentActive(aligning_heading);

  ROS_WARN_STREAM("[closed_loop_controller] received bspline traj_id="
                  << traj_id << " duration=" << traj_duration);
}

void odomCallback(const nav_msgs::OdometryConstPtr &msg)
{
  odom_pos(0) = msg->pose.pose.position.x;
  odom_pos(1) = msg->pose.pose.position.y;
  odom_pos(2) = msg->pose.pose.position.z;
  odom_vel(0) = msg->twist.twist.linear.x;
  odom_vel(1) = msg->twist.twist.linear.y;
  odom_vel(2) = msg->twist.twist.linear.z;
  odom_yaw = tf::getYaw(msg->pose.pose.orientation);
  odom_planar_speed = std::hypot(msg->twist.twist.linear.x,
                                 msg->twist.twist.linear.y);
  const ros::Time now = ros::Time::now();
  if (odom_planar_speed <= stationary_start_speed_threshold)
  {
    if (stationary_since.isZero() || now < stationary_since)
      stationary_since = now;
  }
  else
  {
    stationary_since = ros::Time();
  }

  const Eigen::Vector2d current_position = odom_pos.head<2>();
  if (progress_anchor_time.isZero() || now < progress_anchor_time)
  {
    progress_anchor_time = now;
    progress_anchor_position = current_position;
  }
  else if ((current_position - progress_anchor_position).norm() >=
           no_progress_distance)
  {
    progress_anchor_time = now;
    progress_anchor_position = current_position;
  }
  have_odom = true;
}

void resetCallback(const std_msgs::EmptyConstPtr &)
{
  receive_traj = false;
  trajectory_rejected = false;
  aligning_heading = false;
  alignment_target_valid = false;
  alignment_request_consumed = false;
  alignment_replan_pending = false;
  publishHeadingAlignmentActive(false);
  tracking_error_latched = false;
  heading_reference_valid = false;
  tracking_error_cycles = 0;
  last_rejected_trajectory_replan_time = ros::Time();
  last_critical_obstacle_replan_time = ros::Time();
  last_obstacle_speed_limit_time = ros::Time();
  have_obstacle_clearance = false;
  obstacle_slow_active = false;
  obstacle_critical = false;
  obstacle_critical_cycles = 0;
  obstacle_clear_cycles = 0;
  obstacle_speed_state = "NO_DATA";
  raw_obstacle_clearance = std::numeric_limits<double>::infinity();
  filtered_obstacle_clearance = std::numeric_limits<double>::infinity();
  smoothed_obstacle_speed_limit = obstacle_max_forward_speed;
  last_obstacle_occupancy_time = ros::Time();
  traj.clear();
  traj_duration = 0.0;
  exec_time = 0.0;
  traj_id = -1;
  first_control_sample = false;
  trajectory_receive_time = ros::Time();
  trajectory_start_time = ros::Time();
  last_tracking_trace_time = ros::Time();
  stationary_since = ros::Time();
  progress_anchor_time = ros::Time();
  progress_anchor_position = odom_pos.head<2>();
  publishExecutionFrozen(false);
  publishStop();
  ROS_WARN("[closed_loop_controller] active trajectory cleared by recovery/reset.");
}

void cmdCallback(const ros::TimerEvent &)
{
  const ros::Time now = ros::Time::now();
  clearStaleObstacleObservation(now);

  if (!receive_traj || !have_odom)
  {
    std_msgs::Float64 planned_speed_message;
    planned_speed_message.data = 0.0;
    planned_speed_pub.publish(planned_speed_message);
    if (trajectory_rejected && have_odom)
      requestRejectedTrajectoryReplan(now, false);
    publishExecutionFrozen(trajectory_rejected);
    publishStop();
    if (have_odom)
      publishObstacleSpeedDebug(now, smoothed_obstacle_speed_limit);
    return;
  }

  double dt = (now - last_update_time).toSec();
  if (dt < 0.0 || dt > 0.2)
    dt = 0.0;

  const double t_eval = std::min(exec_time, traj_duration);
  Eigen::Vector3d pos_des = traj[0].evaluateDeBoorT(t_eval);
  Eigen::Vector3d vel_des = traj[1].evaluateDeBoorT(t_eval);
  std_msgs::Float64 planned_speed_message;
  planned_speed_message.data = vel_des.head<2>().norm();
  planned_speed_pub.publish(planned_speed_message);

  const double tracking_error =
      (pos_des.head<2>() - odom_pos.head<2>()).norm();
  if (tracking_error > max_tracking_error)
  {
    ++tracking_error_cycles;
    if (tracking_error_cycles >= tracking_error_confirm_cycles)
    {
      publishExecutionFrozen(true);
      publishStop();
      last_update_time = now;
      if (!tracking_error_latched)
      {
        force_replan_pub.publish(std_msgs::Empty());
        tracking_error_latched = true;
        ROS_ERROR_STREAM(
            "[closed_loop_controller] tracking error " << tracking_error
            << " m exceeds " << max_tracking_error << " m for "
            << tracking_error_cycles
            << " cycles; stop and force a truth-anchored replan.");
      }
      return;
    }
  }
  else
    tracking_error_cycles = 0;

  const double raw_yaw_des = estimateRawDesiredYaw(t_eval);
  const double dynamic_yaw_des =
      aligning_heading && alignment_target_valid
          ? alignment_target_yaw
          : stabilizeHeadingReference(raw_yaw_des, now);
  double yaw_err = normalizeAngle(dynamic_yaw_des - odom_yaw);
  double abs_yaw_err = std::abs(yaw_err);

  // Hysteresis prevents rapid switching between rotate-only and walking.
  // Enter alignment at the larger threshold and leave it only after the
  // heading error has settled below the smaller release threshold.  The
  // target yaw is latched while rotating so a newly arriving reference path
  // cannot make the A1 chase a moving tangent and turn a full circle.
  if (aligning_heading)
  {
    if (!alignment_target_valid)
    {
      alignment_target_yaw = dynamic_yaw_des;
      alignment_target_valid = true;
    }
    yaw_err = normalizeAngle(alignment_target_yaw - odom_yaw);
    abs_yaw_err = std::abs(yaw_err);
    if (abs_yaw_err <= heading_release_threshold)
    {
      aligning_heading = false;
      publishHeadingAlignmentActive(false);
      alignment_target_valid = false;
      heading_reference_yaw = alignment_target_yaw;
      heading_reference_valid = true;
      last_heading_reference_time = now;
      alignment_replan_pending = true;
      force_replan_pub.publish(std_msgs::Empty());
      ROS_INFO("[closed_loop_controller] heading alignment completed.");
    }
  }
  else if (abs_yaw_err >= rotate_only_heading_threshold)
  {
    aligning_heading = true;
    alignment_target_valid = true;
    alignment_target_yaw = dynamic_yaw_des;
    yaw_err = normalizeAngle(alignment_target_yaw - odom_yaw);
    abs_yaw_err = std::abs(yaw_err);
    ROS_INFO("[closed_loop_controller] lock heading target at %.3f rad (error %.3f rad).",
             alignment_target_yaw, yaw_err);
  }

  const double target_vyaw = clamp(kp_yaw * yaw_err, -max_vyaw, max_vyaw);
  const double vyaw_cmd = rateLimitedYawCommand(target_vyaw, now);

  if (aligning_heading)
  {
    publishHeadingAlignmentActive(true);
    publishExecutionFrozen(true);
    publishStop(vyaw_cmd);
    publishObstacleSpeedDebug(now, smoothed_obstacle_speed_limit);
    last_update_time = now; // freeze exec_time while rotating in place
    return;
  }

  if (alignment_replan_pending)
  {
    // Do not resume the pre-rotation spline.  The FSM will publish a new
    // truth-anchored trajectory through /planning/force_replan.
    publishExecutionFrozen(false);
    publishStop();
    publishObstacleSpeedDebug(now, smoothed_obstacle_speed_limit);
    last_update_time = now;
    return;
  }

  publishHeadingAlignmentActive(false);

  double obstacle_speed_limit = obstacle_max_forward_speed;
  if (obstacle_speed_control_enabled && have_obstacle_clearance)
  {
    const double effective_clearance = filtered_obstacle_clearance;
    const double target_limit = obstacle_slow_active
                                    ? obstacleSpeedLimitFromClearance(
                                          effective_clearance)
                                    : obstacle_max_forward_speed;
    if (obstacle_critical)
    {
      smoothed_obstacle_speed_limit = 0.0;
      last_obstacle_speed_limit_time = now;
      requestCriticalObstacleReplan(now);
      publishExecutionFrozen(true);
      publishStop(vyaw_cmd);
      publishObstacleSpeedDebug(now, 0.0);
      last_update_time = now;
      return;
    }
    obstacle_speed_limit =
        updateSmoothedObstacleSpeedLimit(target_limit, now);
    last_critical_obstacle_replan_time = ros::Time();
  }

  publishExecutionFrozen(false);
  double trajectory_time_scale = 1.0;
  const double planned_planar_speed = vel_des.head<2>().norm();
  if (adaptive_trajectory_clock &&
      planned_planar_speed > trajectory_clock_speed_epsilon)
  {
    // The B-spline clock must not run persistently faster than the physical
    // A1.  Feed-forward velocity still starts the gait, while this bounded
    // clock scale keeps the nominal position close enough for feedback and
    // preserves the tracking-error guard for a genuinely immobile robot.
    trajectory_time_scale = clamp(
        odom_planar_speed / planned_planar_speed,
        minimum_trajectory_time_scale, 1.0);
  }
  exec_time = std::min(
      traj_duration, exec_time + dt * trajectory_time_scale);
  last_update_time = now;

  pos_des = traj[0].evaluateDeBoorT(exec_time);
  vel_des = traj[1].evaluateDeBoorT(exec_time);

  if (first_control_sample)
  {
    const Eigen::Vector3d spline_pos_0 = traj[0].evaluateDeBoorT(0.0);
    const Eigen::Vector3d spline_vel_0 = traj[1].evaluateDeBoorT(0.0);
    const double dist_start =
        (spline_pos_0.head<2>() - odom_pos.head<2>()).norm();
    const double dist_first =
        (pos_des.head<2>() - odom_pos.head<2>()).norm();
    const double vel_err_first =
        (vel_des.head<2>() - odom_vel.head<2>()).norm();
    const double receive_delay = trajectory_start_time.isZero()
                                     ? 0.0
                                     : (trajectory_receive_time -
                                        trajectory_start_time)
                                           .toSec();
    ROS_WARN_STREAM(
        "\n========== FIRST TRAJ SAMPLE =========="
        << "\ntraj_id        = " << traj_id
        << "\nfirst_eval_t   = " << exec_time
        << "\nstart_to_recv  = " << receive_delay
        << "\nodom_pos       = " << odom_pos.transpose()
        << "\nodom_vel       = " << odom_vel.transpose()
        << "\nspline_pos_0   = " << spline_pos_0.transpose()
        << "\nspline_vel_0   = " << spline_vel_0.transpose()
        << "\nspline_pos_t   = " << pos_des.transpose()
        << "\nspline_vel_t   = " << vel_des.transpose()
        << "\ndist_start     = " << dist_start
        << "\ndist_first     = " << dist_first
        << "\nvel_err_first  = " << vel_err_first
        << "\n=======================================");
    first_control_sample = false;
  }

  Eigen::Vector2d pos_err(pos_des(0) - odom_pos(0), pos_des(1) - odom_pos(1));
  Eigen::Vector2d vel_ff(vel_des(0), vel_des(1));
  Eigen::Vector2d vel_world = clampNorm(vel_ff + kp_pos * pos_err, std::max(max_vx, max_vy));

  const double c = std::cos(odom_yaw);
  const double s = std::sin(odom_yaw);
  geometry_msgs::Twist cmd;
  cmd.linear.x = clamp(c * vel_world(0) + s * vel_world(1), -max_vx, max_vx);
  cmd.linear.y = clamp(-s * vel_world(0) + c * vel_world(1), -max_vy, max_vy);
  cmd.angular.z = vyaw_cmd;

  // A normal corner must remain a moving turn.  heading_error_threshold is
  // only where translational slowdown starts; rotate-only is reserved for a
  // genuinely near-reversed reference.  This removes the old hard stop at
  // about 40 degrees while still protecting A1 at a U-turn.
  const double heading_band =
      rotate_only_heading_threshold - heading_error_threshold;
  const double normalized_heading_scale =
      abs_yaw_err <= heading_error_threshold
          ? 1.0
          : clamp((rotate_only_heading_threshold - abs_yaw_err) /
                      heading_band,
                  0.0, 1.0);
  const double heading_scale = minimum_heading_speed_scale +
      (1.0 - minimum_heading_speed_scale) * normalized_heading_scale;
  cmd.linear.x *= heading_scale;
  cmd.linear.y *= heading_scale;

  if (obstacle_speed_control_enabled)
    cmd.linear.x = clamp(cmd.linear.x, -obstacle_speed_limit,
                         obstacle_speed_limit);

  if (exec_time >= traj_duration && pos_err.norm() < finish_dist)
    cmd = geometry_msgs::Twist();

  // Low-rate diagnostic trace only.  This does not feed back into control;
  // it separates longitudinal tracking loss from lateral/heading drift.
  if (last_tracking_trace_time.isZero() ||
      (now - last_tracking_trace_time).toSec() >= 0.10)
  {
    const Eigen::Vector2d ref_tangent = vel_des.head<2>();
    const double ref_speed = ref_tangent.norm();
    double e_long = 0.0;
    double e_lat = 0.0;
    double ref_yaw = odom_yaw;
    if (ref_speed > 1e-4)
    {
      const Eigen::Vector2d tangent = ref_tangent / ref_speed;
      e_long = pos_err.dot(tangent);
      e_lat = tangent.x() * pos_err.y() - tangent.y() * pos_err.x();
      ref_yaw = std::atan2(ref_tangent.y(), ref_tangent.x());
    }
    ROS_INFO_STREAM(
        "[TRACK TRACE] traj_id=" << traj_id
        << " traj_t=" << exec_time
        << " tracking_error=" << pos_err.norm()
        << " e_long=" << e_long
        << " e_lat=" << e_lat
        << " ref_speed=" << ref_speed
        << " odom_speed=" << odom_vel.head<2>().norm()
        << " cmd_speed=" << std::hypot(cmd.linear.x, cmd.linear.y)
        << " ref_yaw=" << ref_yaw
        << " odom_yaw=" << odom_yaw
        << " yaw_error=" << normalizeAngle(ref_yaw - odom_yaw)
        << " cmd_wz=" << cmd.angular.z);
    last_tracking_trace_time = now;
  }

  cmd_vel_pub.publish(cmd);
  publishObstacleSpeedDebug(now, obstacle_speed_limit);
  last_yaw_cmd = cmd.angular.z;
  last_yaw_cmd_time = now;
}
} // namespace

int main(int argc, char **argv)
{
  ros::init(argc, argv, "closed_loop_controller");
  ros::NodeHandle node;
  ros::NodeHandle nh("~");
  std::string cancel_goal_topic;
  nh.param("cancel_goal_topic", cancel_goal_topic,
           std::string("/competition_navigation/cancel_goal"));

  if (!loadParams(nh))
    return 1;

  bspline_sub = node.subscribe("planning/bspline", 10, bsplineCallback);
  odom_sub = node.subscribe(body_pose_topic, 20, odomCallback, ros::TransportHints().tcpNoDelay());
  reset_sub = node.subscribe("/planning/reset", 2, resetCallback);
  trajectory_reset_sub =
      node.subscribe("/planning/reset_trajectory", 2, resetCallback);
  cancel_goal_sub = node.subscribe(
      cancel_goal_topic, 2, resetCallback);
  heading_alignment_sub = node.subscribe(
      "/competition_navigation/require_heading_alignment", 2,
      headingAlignmentCallback);
  if (obstacle_speed_control_enabled)
    occupancy_sub = node.subscribe(obstacle_occupancy_topic, 1,
                                   occupancyCallback,
                                   ros::TransportHints().tcpNoDelay());
  cmd_vel_pub = node.advertise<geometry_msgs::Twist>("cmd_vel", 20);
  execution_frozen_pub = node.advertise<std_msgs::Bool>("planning/execution_frozen", 10);
  heading_alignment_active_pub = node.advertise<std_msgs::Bool>(
      "planning/heading_alignment_active", 2, true);
  force_replan_pub = node.advertise<std_msgs::Empty>("planning/force_replan", 2);
  obstacle_clearance_pub =
      node.advertise<std_msgs::Float64>("scan_planner/obstacle_clearance", 10);
  obstacle_speed_limit_pub =
      node.advertise<std_msgs::Float64>("scan_planner/speed_limit", 10);
  obstacle_speed_state_pub =
      node.advertise<std_msgs::String>("scan_planner/speed_state", 10);
  planned_speed_pub =
      node.advertise<std_msgs::Float64>("scan_planner/planned_speed", 20);
  obstacle_speed_marker_pub =
      node.advertise<visualization_msgs::MarkerArray>(
          "scan_planner/obstacle_speed_control", 2);
  cmd_timer = node.createTimer(ros::Duration(0.01), cmdCallback);

  last_update_time = ros::Time::now();
  last_yaw_cmd_time = last_update_time;
  smoothed_obstacle_speed_limit = obstacle_max_forward_speed;
  last_obstacle_speed_limit_time = last_update_time;
  std_msgs::Bool alignment_inactive;
  alignment_inactive.data = false;
  heading_alignment_active_pub.publish(alignment_inactive);
  ROS_WARN("[closed_loop_controller] ready.");

  ros::spin();
  return 0;
}
