#ifndef COMPETITION_CONTROL_GRF_QP_H_
#define COMPETITION_CONTROL_GRF_QP_H_

#include <Eigen/Core>

#include <array>

namespace competition_control {

struct GrfQpConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  GrfQpConfig();

  double robot_mass;
  Eigen::Matrix3d body_inertia;
  double gravity;
  double friction_coefficient;
  double minimum_normal_force;
  double maximum_normal_force;
  Eigen::Vector3d force_tracking_weight;
  Eigen::Vector3d torque_tracking_weight;
  double force_regularization;
  double force_rate_regularization;
  int maximum_iterations;
  double convergence_tolerance;
  double gradient_step_scale;
};

struct GrfQpInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  GrfQpInput();

  Eigen::Vector3d desired_linear_acceleration_world;
  Eigen::Vector3d desired_angular_acceleration_body;
  Eigen::Matrix3d rotation_world_from_body;
  Eigen::Vector3d angular_velocity_body;
  // Each column is the vector COM -> foot, expressed in world coordinates.
  Eigen::Matrix<double, 3, 4> foot_positions_world_from_com;
  std::array<bool, 4> contact;

  bool allFinite() const;
};

struct GrfQpResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  GrfQpResult();

  // Ground reaction forces acting on the robot, expressed in world frame.
  Eigen::Matrix<double, 3, 4> forces_world;
  Eigen::Matrix<double, 6, 1> desired_wrench_world;
  Eigen::Matrix<double, 6, 1> achieved_wrench_world;
  double objective;
  double wrench_error_norm;
  int iterations;
  bool valid;
  bool converged;
  bool used_fallback;
};

// Small 12-variable convex GRF-QP solved with deterministic projected-gradient
// iterations. It enforces zero force on swing legs, normal-force bounds and a
// circular Coulomb friction cone for each stance leg.
class GrfQp {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit GrfQp(const GrfQpConfig& config = GrfQpConfig());

  const GrfQpConfig& config() const { return config_; }
  bool setConfig(const GrfQpConfig& config);
  void resetWarmStart();

  GrfQpResult solve(const GrfQpInput& input);

  // Direct-wrench entry point useful for testing and for an outer controller
  // that already computes gravity/gyroscopic compensation.
  GrfQpResult solveWrench(
      const Eigen::Matrix<double, 6, 1>& desired_wrench_world,
      const Eigen::Matrix<double, 3, 4>& foot_positions_world_from_com,
      const std::array<bool, 4>& contact);

 private:
  bool configIsValid(const GrfQpConfig& config) const;
  Eigen::Vector3d projectForce(const Eigen::Vector3d& force,
                               bool contact) const;
  GrfQpResult fallback(
      const std::array<bool, 4>& contact,
      const Eigen::Matrix<double, 6, 1>* desired_wrench) const;

  GrfQpConfig config_;
  Eigen::Matrix<double, 12, 1> previous_forces_;
};

}  // namespace competition_control

#endif  // COMPETITION_CONTROL_GRF_QP_H_
