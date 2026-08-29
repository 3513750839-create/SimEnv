#include <competition_control/a1_kinematics.h>
#include <competition_control/centroidal_mpc.h>
#include <competition_control/grf_qp.h>
#include <competition_control/terrain_model.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/WrenchStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <unitree_legged_msgs/MotorCmd.h>
#include <unitree_legged_msgs/MotorState.h>
#include <visualization_msgs/Marker.h>

#include <Eigen/Geometry>
#include <boost/function.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace competition_control {
namespace {

constexpr int kLegCount = 4;
constexpr int kJointCount = 12;
constexpr unsigned int kPmsmMode = 10;
constexpr double kPi = 3.14159265358979323846;

const char* const kLegNames[kLegCount] = {"FR", "FL", "RR", "RL"};
const char* const kJointNames[3] = {"hip", "thigh", "calf"};

Eigen::Vector3d nominalFoot(const A1Kinematics& kinematics, int leg) {
  return kinematics.nominalFeetBody().col(leg);
}

Eigen::Vector3d fixedStandJointTarget(int /*leg*/) {
  // 与 unitree_guide State_FixedStand 的 A1 仿真目标一致。启动阶段
  // 先使用这组经过 Gazebo PID 验证的姿态，落脚高度随后由实测足端建立。
  return Eigen::Vector3d(0.0, 0.9, -1.8);
}

double clampValue(double value, double minimum, double maximum) {
  return std::max(minimum, std::min(maximum, value));
}

double smoothStep(double value) {
  value = clampValue(value, 0.0, 1.0);
  return value * value * (3.0 - 2.0 * value);
}

Eigen::Vector3d cubicSwing(const Eigen::Vector3d& start,
                           const Eigen::Vector3d& target,
                           double phase, double clearance) {
  const double s = smoothStep(phase);
  Eigen::Vector3d result = start + s * (target - start);
  const double arc = 4.0 * s * (1.0 - s);
  result.z() = std::max(start.z(), target.z()) + clearance * arc;
  return result;
}

}  // namespace

class TerrainQpController {
 public:
  TerrainQpController()
      : private_node_handle_("~"),
        transform_listener_(transform_buffer_),
        kinematics_(),
        mpc_(),
        qp_(),
        terrain_() {
    private_node_handle_.param("auto_step", auto_step_, true);
    private_node_handle_.param("shadow_mode", shadow_mode_, false);
    private_node_handle_.param("control_rate", control_rate_, 500.0);
    private_node_handle_.param("contact_threshold", contact_threshold_, 3.0);
    private_node_handle_.param("approach_speed", approach_speed_, 0.08);
    private_node_handle_.param("swing_duration", swing_duration_, 0.62);
    private_node_handle_.param("swing_clearance", swing_clearance_, 0.06);
    private_node_handle_.param("landing_inset", landing_inset_, 0.15);
    private_node_handle_.param<std::string>(
        "cmd_vel_topic", cmd_vel_topic_, std::string("/cmd_vel"));
    private_node_handle_.param("cmd_vel_timeout", cmd_vel_timeout_, 0.35);
    private_node_handle_.param("maximum_cmd_linear_x", maximum_cmd_linear_x_,
                               0.35);
    private_node_handle_.param("maximum_cmd_linear_y", maximum_cmd_linear_y_,
                               0.20);
    private_node_handle_.param("maximum_cmd_angular_z", maximum_cmd_angular_z_,
                               0.80);
    private_node_handle_.param<std::string>(
        "elevation_topic", elevation_topic_,
        std::string("/competition_slam/local_elevation/map"));
    private_node_handle_.param<std::string>(
        "odometry_topic", odometry_topic_,
        std::string("/competition_slam/fastlio/odometry"));
    private_node_handle_.param<std::string>("imu_topic", imu_topic_,
                                            std::string("/trunk_imu"));
    private_node_handle_.param<std::string>("imu_frame", imu_frame_,
                                            std::string("livox_imu_link"));
    private_node_handle_.param<std::string>("base_frame", base_frame_,
                                            std::string("base"));
    private_node_handle_.param("imu_transform_timeout", imu_transform_timeout_,
                               0.0);

    GrfQpConfig qp_config;
    private_node_handle_.param("robot_mass", qp_config.robot_mass, 13.4);
    private_node_handle_.param("friction_coefficient",
                               qp_config.friction_coefficient, 0.45);
    private_node_handle_.param("maximum_normal_force",
                               qp_config.maximum_normal_force, 80.0);
    qp_.setConfig(qp_config);

    ready_publisher_ = node_handle_.advertise<std_msgs::Bool>(
        "/competition_control/ready", 1, true);
    phase_publisher_ = node_handle_.advertise<std_msgs::Bool>(
        "/competition_control/autonomous_step_active", 1, true);
    marker_publisher_ = node_handle_.advertise<visualization_msgs::Marker>(
        "/competition_control/step_marker", 1, true);

    for (int leg = 0; leg < kLegCount; ++leg) {
      for (int joint = 0; joint < 3; ++joint) {
        const std::string prefix = std::string("/a1_gazebo/") +
                                    kLegNames[leg] + "_" +
                                    kJointNames[joint] + "_controller";
        command_publishers_[3 * leg + joint] = node_handle_.advertise<
            unitree_legged_msgs::MotorCmd>(prefix + "/command", 1);
        boost::function<void(const unitree_legged_msgs::MotorState::ConstPtr&)>
            callback = [this, leg, joint](
                const unitree_legged_msgs::MotorState::ConstPtr& message) {
              motorStateCallback(leg, joint, *message);
            };
        state_subscribers_[3 * leg + joint] = node_handle_.subscribe<
            unitree_legged_msgs::MotorState>(prefix + "/state", 1, callback);
      }
    }

    imu_subscriber_ = node_handle_.subscribe(
        imu_topic_, 10, &TerrainQpController::imuCallback, this);
    odometry_subscriber_ = node_handle_.subscribe(
        odometry_topic_, 5, &TerrainQpController::odometryCallback, this);
    cmd_vel_subscriber_ = node_handle_.subscribe(
        cmd_vel_topic_, 5, &TerrainQpController::cmdVelCallback, this);
    elevation_subscriber_ = node_handle_.subscribe(
        elevation_topic_, 2, &TerrainQpController::elevationCallback, this);

    contact_subscribers_[0] = node_handle_.subscribe(
        "/visual/FR_foot_contact/the_force", 2,
        &TerrainQpController::frContactCallback, this);
    contact_subscribers_[1] = node_handle_.subscribe(
        "/visual/FL_foot_contact/the_force", 2,
        &TerrainQpController::flContactCallback, this);
    contact_subscribers_[2] = node_handle_.subscribe(
        "/visual/RR_foot_contact/the_force", 2,
        &TerrainQpController::rrContactCallback, this);
    contact_subscribers_[3] = node_handle_.subscribe(
        "/visual/RL_foot_contact/the_force", 2,
        &TerrainQpController::rlContactCallback, this);

    timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / std::max(50.0, control_rate_)),
        &TerrainQpController::controlCallback, this);

    for (int leg = 0; leg < kLegCount; ++leg) {
      placed_body_targets_[leg] = nominalFoot(kinematics_, leg);
      swing_start_body_[leg] = placed_body_targets_[leg];
      swing_target_body_[leg] = placed_body_targets_[leg];
      contact_[leg] = true;
    }
    q_target_.setZero();
    q_initial_.setZero();
    q_.setZero();
    dq_.setZero();
    ROS_INFO("competition_control 已启动：轻量质心 MPC + GRF-QP + WBC-lite，"
             "键盘速度话题=%s，台阶检测自动抬腿，"
             "不与 junior_ctrl 共用命令发布器。shadow_mode=%s。",
             cmd_vel_topic_.c_str(), shadow_mode_ ? "true" : "false");
  }

 private:
  enum class Phase {
    kWaitFeedback,
    kStandRamp,
    kWaitTerrain,
    kApproach,
    kCrossStep,
    kHold,
    kFailsafe,
  };

  void motorStateCallback(int leg, int joint,
                          const unitree_legged_msgs::MotorState& message) {
    const int index = 3 * leg + joint;
    if (index < 0 || index >= kJointCount || !std::isfinite(message.q) ||
        !std::isfinite(message.dq)) {
      return;
    }
    q_(index) = message.q;
    dq_(index) = message.dq;
    feedback_received_[index] = true;
    last_feedback_time_ = ros::Time::now();
  }

  void imuCallback(const sensor_msgs::Imu::ConstPtr& message) {
    Eigen::Vector3d angular(message->angular_velocity.x,
                            message->angular_velocity.y,
                            message->angular_velocity.z);
    if (angular.allFinite()) {
      // /livox/imu 的角速度在雷达 IMU 坐标系中。控制器内部使用机身
      // 坐标系，因此通过 URDF 中的静态 TF 转换；查不到 TF 时保守置零，
      // 不把带 45° 安装俯仰的传感器轴直接送入 GRF-QP。
      try {
        const geometry_msgs::TransformStamped transform =
            transform_buffer_.lookupTransform(
                base_frame_, imu_frame_, message->header.stamp,
                ros::Duration(std::max(0.0, imu_transform_timeout_)));
        tf2::Quaternion q_imu_to_base;
        tf2::fromMsg(transform.transform.rotation, q_imu_to_base);
        const tf2::Vector3 angular_in_imu(angular.x(), angular.y(),
                                          angular.z());
        const tf2::Vector3 angular_in_base =
            tf2::quatRotate(q_imu_to_base, angular_in_imu);
        angular_velocity_body_ = Eigen::Vector3d(
            angular_in_base.x(), angular_in_base.y(), angular_in_base.z());
      } catch (const tf2::TransformException&) {
        angular_velocity_body_.setZero();
      }
    }
  }

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& message) {
    const auto& p = message->pose.pose.position;
    Eigen::Vector3d position(p.x, p.y, p.z);
    if (!position.allFinite()) {
      return;
    }
    base_position_world_ = position;
    const auto& velocity = message->twist.twist.linear;
    if (std::isfinite(velocity.x) && std::isfinite(velocity.y) &&
        std::isfinite(velocity.z)) {
      base_velocity_world_ = Eigen::Vector3d(velocity.x, velocity.y,
                                             velocity.z);
    } else {
      base_velocity_world_.setZero();
    }
    have_odometry_ = true;

    const auto& q = message->pose.pose.orientation;
    if (std::isfinite(q.w) && std::isfinite(q.x) &&
        std::isfinite(q.y) && std::isfinite(q.z)) {
      Eigen::Quaterniond quaternion(q.w, q.x, q.y, q.z);
      if (quaternion.norm() >= 1e-6) {
        // 只使用 odom->base 的已校正机身姿态。Fast-LIO 适配器在这里
        // 已经吸收了 livox_imu_link 相对 base 的固定 45° 安装外参。
        rotation_world_from_body_ = quaternion.normalized().toRotationMatrix();
        have_odometry_orientation_ = true;
        if (!desired_pose_initialized_) {
          desired_orientation_rpy_ = rotation().eulerAngles(0, 1, 2);
          desired_pose_initialized_ = true;
        }
      }
    }
  }

  void cmdVelCallback(const geometry_msgs::Twist::ConstPtr& message) {
    if (message == nullptr) {
      return;
    }
    if (!std::isfinite(message->linear.x) ||
        !std::isfinite(message->linear.y) ||
        !std::isfinite(message->angular.z)) {
      return;
    }
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    cmd_vel_.linear.x = clampValue(message->linear.x,
                                    -maximum_cmd_linear_x_,
                                    maximum_cmd_linear_x_);
    cmd_vel_.linear.y = clampValue(message->linear.y,
                                    -maximum_cmd_linear_y_,
                                    maximum_cmd_linear_y_);
    cmd_vel_.angular.z = clampValue(message->angular.z,
                                    -maximum_cmd_angular_z_,
                                    maximum_cmd_angular_z_);
    cmd_vel_stamp_ = ros::Time::now();
  }

  geometry_msgs::Twist currentCommand(const ros::Time& now) const {
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    geometry_msgs::Twist command = cmd_vel_;
    if (cmd_vel_stamp_.isZero() || now.isZero() ||
        (now - cmd_vel_stamp_).toSec() > cmd_vel_timeout_) {
      command = geometry_msgs::Twist();
    }
    return command;
  }

  void contactCallback(int leg, const geometry_msgs::WrenchStamped& message) {
    const auto& force = message.wrench.force;
    const double norm = std::sqrt(force.x * force.x + force.y * force.y +
                                  force.z * force.z);
    if (!std::isfinite(norm)) {
      return;
    }
    contact_sensor_seen_[leg] = true;
    contact_measurement_[leg] = norm >= contact_threshold_;
    contact_time_[leg] = ros::Time::now();
  }

  void frContactCallback(const geometry_msgs::WrenchStamped::ConstPtr& m) {
    contactCallback(0, *m);
  }
  void flContactCallback(const geometry_msgs::WrenchStamped::ConstPtr& m) {
    contactCallback(1, *m);
  }
  void rrContactCallback(const geometry_msgs::WrenchStamped::ConstPtr& m) {
    contactCallback(2, *m);
  }
  void rlContactCallback(const geometry_msgs::WrenchStamped::ConstPtr& m) {
    contactCallback(3, *m);
  }

  bool allFeedback() const {
    for (bool received : feedback_received_) {
      if (!received) {
        return false;
      }
    }
    return true;
  }

  Eigen::Matrix3d rotation() const {
    return have_odometry_orientation_ ? rotation_world_from_body_
                     : Eigen::Matrix3d::Identity();
  }

  Eigen::Vector3d bodyFootWorld(int leg) const {
    return base_position_world_ + rotation() *
        kinematics_.forwardBody(static_cast<LegId>(leg), q_.segment<3>(3 * leg));
  }

  double supportPlaneHeight() const {
    double sum = 0.0;
    int count = 0;
    for (int leg = 0; leg < kLegCount; ++leg) {
      if (!contact_[leg]) {
        continue;
      }
      const Eigen::Vector3d foot =
          kinematics_.forwardBody(static_cast<LegId>(leg),
                                  q_.segment<3>(3 * leg));
      if (foot.allFinite()) {
        // 高程图中的 z 是 odom/world 高度，不能直接与机身坐标系的
        // 足端 z 相减。之前这里混用了两个坐标系，导致平地被当成
        // 3~8 cm 台阶或真实台阶被过滤掉。
        sum += base_position_world_.z() + (rotation() * foot).z();
        ++count;
      }
    }
    return count > 0 ? sum / static_cast<double>(count) : -0.318;
  }

  void elevationCallback(const sensor_msgs::PointCloud2::ConstPtr& message) {
    if (!allFeedback()) {
      return;
    }
    const Eigen::Matrix3d rwb = rotation();
    std::vector<ElevationSample> samples;
    samples.reserve(message->width * std::max<std::size_t>(1, message->height));
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*message, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*message, "z");
      sensor_msgs::PointCloud2ConstIterator<float> roughness(*message,
                                                              "roughness");
      sensor_msgs::PointCloud2ConstIterator<float> confidence(*message,
                                                                "confidence");
      sensor_msgs::PointCloud2ConstIterator<float> age(*message, "age");
      sensor_msgs::PointCloud2ConstIterator<float> source(*message, "source");
      for (; x != x.end(); ++x, ++y, ++z, ++roughness, ++confidence, ++age,
             ++source) {
        const Eigen::Vector3d world(*x, *y, *z);
        if (!world.allFinite()) {
          continue;
        }
        const Eigen::Vector3d body = rwb.transpose() *
                                     (world - base_position_world_);
        ElevationSample sample;
        sample.x = body.x();
        sample.y = body.y();
        sample.height = body.z();
        sample.roughness = *roughness;
        sample.confidence = *confidence;
        sample.age = *age;
        sample.source = static_cast<int>(*source + 0.5F);
        samples.push_back(sample);
      }
    } catch (const std::runtime_error& exception) {
      ROS_WARN_THROTTLE(2.0, "高程图字段不完整：%s", exception.what());
      return;
    }
    detection_ = terrain_.update(samples, supportPlaneHeight());
    if (detection_.valid && !terrain_ready_) {
      terrain_ready_ = true;
      ROS_INFO("已连续确认出生台阶：边缘 %.2f m，高度 %.3f m，宽度 %.2f m。",
               detection_.edge_x, detection_.height, detection_.width);
    } else if (!detection_.valid) {
      std::size_t realtime_samples = 0;
      std::size_t geometric_candidates = 0;
      double minimum_relative_height = std::numeric_limits<double>::infinity();
      double maximum_relative_height = -std::numeric_limits<double>::infinity();
      const double support_height = supportPlaneHeight();
      for (const ElevationSample& sample : samples) {
        if (sample.source == 1 || sample.source == 2) {
          ++realtime_samples;
        }
        if (sample.x >= 0.30 && sample.x < 1.50 &&
            sample.y >= -0.35 && sample.y < 0.35) {
          const double relative_height = sample.height - support_height;
          minimum_relative_height =
              std::min(minimum_relative_height, relative_height);
          maximum_relative_height =
              std::max(maximum_relative_height, relative_height);
          if ((sample.source == 1 || sample.source == 2) &&
              relative_height >= 0.035 && relative_height <= 0.18) {
            ++geometric_candidates;
          }
        }
      }
      ROS_INFO_THROTTLE(
          5.0,
          "台阶尚未确认：高程样本=%zu(实时=%zu)，候选=%zu，"
          "检测区相对高度=[%.3f,%.3f]，支撑平面=%.3f，FR腿z=%.3f。",
          samples.size(), realtime_samples, geometric_candidates,
          minimum_relative_height, maximum_relative_height, support_height,
          kinematics_.forwardBody(LegId::kFrontRight,
                                  q_.segment<3>(0)).z());
    }
    publishMarker();
  }

  void publishMarker() {
    visualization_msgs::Marker marker;
    marker.header.stamp = ros::Time::now();
    marker.header.frame_id = "base";
    marker.ns = "competition_control";
    marker.id = 1;
    marker.type = visualization_msgs::Marker::CUBE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = detection_.edge_x + 0.5 *
                             std::max(0.12, detection_.landing_x -
                                             detection_.edge_x);
    marker.pose.position.z = supportPlaneHeight() +
                             0.5 * std::max(0.0, detection_.height);
    marker.scale.x = std::max(0.04, detection_.landing_x - detection_.edge_x);
    marker.scale.y = std::max(0.04, detection_.width);
    marker.scale.z = std::max(0.005, detection_.height);
    marker.color.r = 1.0F;
    marker.color.g = detection_.valid ? 0.85F : 0.2F;
    marker.color.b = 0.1F;
    marker.color.a = detection_.valid ? 0.55F : 0.0F;
    marker.lifetime = ros::Duration(0.3);
    marker_publisher_.publish(marker);
  }

  void startPhase(Phase phase, const ros::Time& now) {
    phase_ = phase;
    phase_start_ = now;
    if (phase == Phase::kCrossStep) {
      swing_leg_ = 0;
      beginSwing(now);
    }
  }

  void beginSwing(const ros::Time& now) {
    if (swing_leg_ >= kLegCount) {
      startPhase(Phase::kHold, now);
      return;
    }
    for (int leg = 0; leg < kLegCount; ++leg) {
      contact_[leg] = leg != swing_leg_;
    }
    const int leg = swing_leg_;
    swing_start_body_[leg] =
        kinematics_.forwardBody(static_cast<LegId>(leg), q_.segment<3>(3 * leg));
    const double edge = detection_.valid ? detection_.edge_x : 0.3;
    const double landing_x = detection_.valid
                                 ? detection_.landing_x
                                 : edge + landing_inset_;
    swing_target_body_[leg] = nominalFoot(kinematics_, leg);
    swing_target_body_[leg].x() = std::max(
        swing_target_body_[leg].x() + 0.08, landing_x);
    const TerrainHeight landing = terrain_.heightAt(
        swing_target_body_[leg].x(), swing_target_body_[leg].y());
    if (landing.valid) {
      // TerrainHeight::height 在 odom/world 坐标系，摆腿目标在 base
      // 坐标系。先构造同一 x/y 的世界点，再变回机身坐标，避免把
      // 世界高度直接当成关节逆解的局部 z。
      Eigen::Vector3d landing_world =
          base_position_world_ + rotation() * swing_target_body_[leg];
      landing_world.z() = landing.height;
      swing_target_body_[leg] =
          rotation().transpose() * (landing_world - base_position_world_);
      swing_target_body_[leg].z() -= 0.008;
    } else {
      swing_target_body_[leg].z() =
          swing_start_body_[leg].z() + std::max(0.04, detection_.height);
    }
    if (!have_odometry_) {
      swing_target_world_[leg] = swing_target_body_[leg];
    } else {
      swing_target_world_[leg] = base_position_world_ +
                                 rotation() * swing_target_body_[leg];
    }
    phase_start_ = now;
    ROS_INFO("跨台阶：抬第 %d 条腿，目标前向 %.2f m、落脚高度 %.3f m。",
             leg, swing_target_body_[leg].x(), swing_target_body_[leg].z());
  }

  void updatePhase(const ros::Time& now, double dt) {
    if (phase_ == Phase::kWaitFeedback) {
      if (allFeedback()) {
        q_initial_ = q_;
        phase_start_ = now;
        startPhase(Phase::kStandRamp, now);
      }
      return;
    }
    if (phase_ == Phase::kStandRamp) {
      const double elapsed = (now - phase_start_).toSec();
      if (elapsed > 2.5) {
        desired_position_world_ = base_position_world_;
        desired_position_world_.z() = base_position_world_.z();
        have_desired_position_ = true;
        startPhase(Phase::kWaitTerrain, now);
        ROS_INFO("站立目标已完成，等待高程图确认台阶。");
      }
      return;
    }
    if (phase_ == Phase::kWaitTerrain) {
      const geometry_msgs::Twist command = currentCommand(now);
      advanceDesiredPose(dt, command);
      if (auto_step_ && detection_.valid) {
        initialisePlacedFeet();
        startPhase(Phase::kApproach, now);
        ROS_INFO("开始接近台阶，目标边缘距离 %.2f m。", detection_.edge_x);
      }
      return;
    }
    if (phase_ == Phase::kApproach) {
      if (!detection_.valid) {
        return;
      }
      const geometry_msgs::Twist command = currentCommand(now);
      // 检测到台阶后仍自动缓慢接近；横向/转向指令保留给键盘，
      // 负向前速度可作为安全停止信号。
      const double forward_speed = command.linear.x < -0.01
                                       ? 0.0
                                       : approach_speed_;
      advanceDesiredPose(dt, command, forward_speed);
      if (detection_.edge_x <= 0.38) {
        startPhase(Phase::kCrossStep, now);
      }
      return;
    }
    if (phase_ == Phase::kCrossStep) {
      const geometry_msgs::Twist command = currentCommand(now);
      advanceDesiredPose(dt, command, 0.045);
      const double elapsed = (now - phase_start_).toSec();
      if (elapsed >= swing_duration_) {
        const int leg = swing_leg_;
        placed_world_[leg] = swing_target_world_[leg];
        placed_valid_[leg] = true;
        contact_[leg] = true;
        ++swing_leg_;
        if (swing_leg_ >= kLegCount) {
          startPhase(Phase::kHold, now);
        } else {
          beginSwing(now);
        }
      }
      return;
    }
    if (phase_ == Phase::kHold) {
      for (bool& contact : contact_) {
        contact = true;
      }
      advanceDesiredPose(dt, currentCommand(now));
      return;
    }
  }

  void initialisePlacedFeet() {
    const Eigen::Matrix3d rwb = rotation();
    for (int leg = 0; leg < kLegCount; ++leg) {
      placed_body_targets_[leg] = kinematics_.forwardBody(
          static_cast<LegId>(leg), q_.segment<3>(3 * leg));
      placed_world_[leg] = base_position_world_ +
                           rwb * placed_body_targets_[leg];
      placed_valid_[leg] = true;
      contact_[leg] = true;
    }
  }

  void advanceDesiredPose(double dt, const geometry_msgs::Twist& command,
                          double forced_forward_speed =
                              std::numeric_limits<double>::quiet_NaN()) {
    if (!have_desired_position_ || !std::isfinite(dt) || dt <= 0.0) {
      return;
    }
    const double forward_speed = std::isfinite(forced_forward_speed)
                                     ? forced_forward_speed
                                     : command.linear.x;
    const Eigen::Vector3d body_velocity(forward_speed, command.linear.y, 0.0);
    desired_position_world_ += rotation() * body_velocity *
                               clampValue(dt, 0.0, 0.01);
    desired_orientation_rpy_.z() += command.angular.z *
                                    clampValue(dt, 0.0, 0.01);
    while (desired_orientation_rpy_.z() > kPi) {
      desired_orientation_rpy_.z() -= 2.0 * kPi;
    }
    while (desired_orientation_rpy_.z() < -kPi) {
      desired_orientation_rpy_.z() += 2.0 * kPi;
    }
  }

  Eigen::Vector3d footTargetBody(int leg) const {
    if (phase_ == Phase::kStandRamp || phase_ == Phase::kWaitFeedback) {
      return nominalFoot(kinematics_, leg);
    }
    if (phase_ == Phase::kCrossStep && leg == swing_leg_) {
      const double phase = clampValue(
          (ros::Time::now() - phase_start_).toSec() /
              std::max(0.1, swing_duration_), 0.0, 1.0);
      const Eigen::Vector3d target_world = swing_target_world_[leg];
      const Eigen::Vector3d target_body =
          rotation().transpose() * (target_world - base_position_world_);
      return cubicSwing(swing_start_body_[leg], target_body, phase,
                        swing_clearance_);
    }
    if (placed_valid_[leg] && have_odometry_) {
      return rotation().transpose() *
             (placed_world_[leg] - base_position_world_);
    }
    return placed_body_targets_[leg];
  }

  void sendCommands(const Eigen::Matrix<double, 12, 1>& target_q,
                    const Eigen::Matrix<double, 12, 1>& target_dq,
                    const Eigen::Matrix<double, 12, 1>& tau,
                    bool swing) {
    if (shadow_mode_) {
      return;
    }
    for (int index = 0; index < kJointCount; ++index) {
      unitree_legged_msgs::MotorCmd command;
      command.mode = kPmsmMode;
      command.q = static_cast<float>(target_q(index));
      command.dq = static_cast<float>(target_dq(index));
      command.tau = static_cast<float>(clampValue(tau(index), -18.0, 18.0));
      const int joint = index % 3;
      const bool standing = phase_ == Phase::kStandRamp;
      command.Kp = static_cast<float>(
          standing ? (joint == 2 ? 120.0 : 80.0)
                   : (joint == 0 ? 45.0 : (swing ? 65.0 : 80.0)));
      command.Kd = static_cast<float>(
          standing ? (joint == 2 ? 7.0 : 5.0)
                   : (joint == 0 ? 3.0 : (swing ? 4.0 : 5.0)));
      command_publishers_[index].publish(command);
    }
  }

  void controlCallback(const ros::TimerEvent& event) {
    const ros::Time now = event.current_expected;
    if (now.isZero()) {
      return;
    }
    double dt = last_control_time_.isZero()
                    ? 1.0 / std::max(50.0, control_rate_)
                    : (now - last_control_time_).toSec();
    if (!std::isfinite(dt) || dt < 0.0 || dt > 0.1) {
      dt = 1.0 / std::max(50.0, control_rate_);
    }
    last_control_time_ = now;
    if (phase_ == Phase::kWaitFeedback && !allFeedback()) {
      return;
    }
    if (phase_ == Phase::kWaitFeedback && allFeedback()) {
      q_initial_ = q_;
      startPhase(Phase::kStandRamp, now);
    }
    updatePhase(now, dt);

    Eigen::Matrix<double, 12, 1> desired_q = q_;
    Eigen::Matrix<double, 12, 1> desired_dq =
        Eigen::Matrix<double, 12, 1>::Zero();
    for (int leg = 0; leg < kLegCount; ++leg) {
      Eigen::Vector3d target_body = footTargetBody(leg);
      Eigen::Vector3d target_q;
      bool reachable = true;
      if (phase_ == Phase::kStandRamp || phase_ == Phase::kWaitFeedback ||
          phase_ == Phase::kWaitTerrain) {
        target_q = fixedStandJointTarget(leg);
      } else {
        reachable = kinematics_.inverseBody(
            static_cast<LegId>(leg), target_body, &target_q);
      }
      if (!reachable || !target_q.allFinite()) {
        target_q = q_.segment<3>(3 * leg);
      }
      // Gazebo remains paused while the node is launched. Once joint state
      // feedback starts, command the reachable normal A1 stand immediately;
      // interpolating from the reset q=0 pose lets gravity pull the body down
      // before the legs can support it.
      desired_q.segment<3>(3 * leg) = target_q;
    }

    Eigen::Matrix<double, 12, 1> tau =
        Eigen::Matrix<double, 12, 1>::Zero();
    if (phase_ != Phase::kStandRamp && have_desired_position_) {
      CentroidalState state;
      state.position_world = base_position_world_;
      state.velocity_world = base_velocity_world_;
      state.orientation_rpy = rotation().eulerAngles(0, 1, 2);
      state.angular_velocity_world = angular_velocity_body_;
      CentroidalReference reference;
      reference.position_world = desired_position_world_;
      reference.orientation_rpy = desired_orientation_rpy_;
      const geometry_msgs::Twist command = currentCommand(now);
      reference.velocity_world =
          rotation() * Eigen::Vector3d(command.linear.x, command.linear.y,
                                       0.0);
      reference.angular_velocity_world =
          rotation() * Eigen::Vector3d(0.0, 0.0, command.angular.z);
      const CentroidalMpcResult mpc_result = mpc_.solve(state, reference);

      GrfQpInput qp_input;
      qp_input.desired_linear_acceleration_world =
          mpc_result.linear_acceleration_world;
      qp_input.desired_angular_acceleration_body =
          mpc_result.angular_acceleration_world;
      qp_input.rotation_world_from_body = rotation();
      qp_input.angular_velocity_body = angular_velocity_body_;
      for (int leg = 0; leg < kLegCount; ++leg) {
        const Eigen::Vector3d foot =
            kinematics_.forwardBody(static_cast<LegId>(leg),
                                    q_.segment<3>(3 * leg));
        qp_input.foot_positions_world_from_com.col(leg) = rotation() * foot;
        qp_input.contact[leg] = contact_[leg];
      }
      const GrfQpResult qp_result = qp_.solve(qp_input);
      if (qp_result.valid) {
        for (int leg = 0; leg < kLegCount; ++leg) {
          const Eigen::Vector3d force_body =
              rotation().transpose() * qp_result.forces_world.col(leg);
          tau.segment<3>(3 * leg) =
              kinematics_.jointTorqueFromFootForce(
                  static_cast<LegId>(leg), q_.segment<3>(3 * leg), force_body);
        }
      }
    }
    const bool swing = phase_ == Phase::kCrossStep;
    sendCommands(desired_q, desired_dq, tau, swing);

    std_msgs::Bool ready;
    ready.data = phase_ != Phase::kWaitFeedback && phase_ != Phase::kStandRamp;
    ready_publisher_.publish(ready);
    std_msgs::Bool active;
    active.data = phase_ == Phase::kCrossStep || phase_ == Phase::kApproach;
    phase_publisher_.publish(active);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  tf2_ros::Buffer transform_buffer_;
  tf2_ros::TransformListener transform_listener_;
  ros::Timer timer_;
  std::array<ros::Publisher, kJointCount> command_publishers_;
  std::array<ros::Subscriber, kJointCount> state_subscribers_;
  std::array<ros::Subscriber, kLegCount> contact_subscribers_;
  ros::Subscriber imu_subscriber_;
  ros::Subscriber odometry_subscriber_;
  ros::Subscriber cmd_vel_subscriber_;
  ros::Subscriber elevation_subscriber_;
  ros::Publisher ready_publisher_;
  ros::Publisher phase_publisher_;
  ros::Publisher marker_publisher_;

  A1Kinematics kinematics_;
  CentroidalMpc mpc_;
  GrfQp qp_;
  TerrainModel terrain_;
  TerrainDetection detection_;
  Phase phase_ = Phase::kWaitFeedback;

  Eigen::Matrix<double, 12, 1> q_;
  Eigen::Matrix<double, 12, 1> dq_;
  Eigen::Matrix<double, 12, 1> q_initial_;
  Eigen::Matrix<double, 12, 1> q_target_;
  std::array<bool, kJointCount> feedback_received_{{false}};
  std::array<bool, kLegCount> contact_{{true, true, true, true}};
  std::array<bool, kLegCount> contact_sensor_seen_{{false}};
  std::array<bool, kLegCount> contact_measurement_{{true, true, true, true}};
  std::array<ros::Time, kLegCount> contact_time_;
  std::array<bool, kLegCount> placed_valid_{{false, false, false, false}};
  std::array<Eigen::Vector3d, kLegCount> placed_world_;
  std::array<Eigen::Vector3d, kLegCount> placed_body_targets_;
  std::array<Eigen::Vector3d, kLegCount> swing_start_body_;
  std::array<Eigen::Vector3d, kLegCount> swing_target_body_;
  std::array<Eigen::Vector3d, kLegCount> swing_target_world_;

  Eigen::Matrix3d rotation_world_from_body_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d angular_velocity_body_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d base_position_world_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d base_velocity_world_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d desired_position_world_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d desired_orientation_rpy_ = Eigen::Vector3d::Zero();
  bool have_odometry_orientation_ = false;
  bool have_odometry_ = false;
  bool have_desired_position_ = false;
  bool desired_pose_initialized_ = false;
  bool terrain_ready_ = false;
  bool auto_step_ = true;
  bool shadow_mode_ = false;
  double control_rate_ = 500.0;
  double contact_threshold_ = 3.0;
  double approach_speed_ = 0.08;
  double swing_duration_ = 0.62;
  double swing_clearance_ = 0.06;
  double landing_inset_ = 0.15;
  double cmd_vel_timeout_ = 0.35;
  double maximum_cmd_linear_x_ = 0.35;
  double maximum_cmd_linear_y_ = 0.20;
  double maximum_cmd_angular_z_ = 0.80;
  double imu_transform_timeout_ = 0.0;
  double phase_start_unused_ = 0.0;
  int swing_leg_ = 0;
  ros::Time phase_start_;
  ros::Time last_control_time_;
  ros::Time last_feedback_time_;
  std::string elevation_topic_;
  std::string odometry_topic_;
  std::string cmd_vel_topic_;
  std::string imu_topic_;
  std::string imu_frame_;
  std::string base_frame_;
  mutable std::mutex cmd_vel_mutex_;
  geometry_msgs::Twist cmd_vel_;
  ros::Time cmd_vel_stamp_;
};

}  // namespace competition_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "terrain_qp_controller");
  try {
    competition_control::TerrainQpController controller;
    ros::spin();
  } catch (const std::exception& exception) {
    ROS_FATAL("terrain_qp_controller 启动失败：%s", exception.what());
    return 1;
  }
  return 0;
}
