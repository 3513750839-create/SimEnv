#include "competition_control/grf_qp.h"

#include <Eigen/Geometry>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>

namespace competition_control {
namespace {

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Vector12d = Eigen::Matrix<double, 12, 1>;
using Matrix6x12d = Eigen::Matrix<double, 6, 12>;
using Matrix12d = Eigen::Matrix<double, 12, 12>;

Eigen::Matrix3d skew(const Eigen::Vector3d& vector) {
  Eigen::Matrix3d result;
  result << 0.0, -vector.z(), vector.y(),
      vector.z(), 0.0, -vector.x(),
      -vector.y(), vector.x(), 0.0;
  return result;
}

int contactCount(const std::array<bool, 4>& contact) {
  int count = 0;
  for (bool value : contact) {
    count += value ? 1 : 0;
  }
  return count;
}

bool positiveFinite(const Eigen::Vector3d& vector) {
  return vector.allFinite() && (vector.array() > 0.0).all();
}

}  // namespace

GrfQpConfig::GrfQpConfig()
    : robot_mass(13.4),
      body_inertia(Eigen::Vector3d(0.132, 0.3475, 0.3775).asDiagonal()),
      gravity(9.81),
      friction_coefficient(0.5),
      minimum_normal_force(2.0),
      maximum_normal_force(180.0),
      force_tracking_weight(1.0, 1.0, 3.0),
      torque_tracking_weight(25.0, 25.0, 10.0),
      force_regularization(1e-4),
      force_rate_regularization(2e-3),
      maximum_iterations(80),
      convergence_tolerance(1e-6),
      gradient_step_scale(0.9) {}

GrfQpInput::GrfQpInput()
    : desired_linear_acceleration_world(Eigen::Vector3d::Zero()),
      desired_angular_acceleration_body(Eigen::Vector3d::Zero()),
      rotation_world_from_body(Eigen::Matrix3d::Identity()),
      angular_velocity_body(Eigen::Vector3d::Zero()),
      foot_positions_world_from_com(
          Eigen::Matrix<double, 3, 4>::Zero()),
      contact{{true, true, true, true}} {}

bool GrfQpInput::allFinite() const {
  return desired_linear_acceleration_world.allFinite() &&
         desired_angular_acceleration_body.allFinite() &&
         rotation_world_from_body.allFinite() &&
         angular_velocity_body.allFinite() &&
         foot_positions_world_from_com.allFinite();
}

GrfQpResult::GrfQpResult()
    : forces_world(Eigen::Matrix<double, 3, 4>::Zero()),
      desired_wrench_world(Vector6d::Zero()),
      achieved_wrench_world(Vector6d::Zero()),
      objective(std::numeric_limits<double>::infinity()),
      wrench_error_norm(std::numeric_limits<double>::infinity()),
      iterations(0),
      valid(false),
      converged(false),
      used_fallback(false) {}

GrfQp::GrfQp(const GrfQpConfig& config)
    : config_(configIsValid(config) ? config : GrfQpConfig()),
      previous_forces_(Vector12d::Zero()) {}

bool GrfQp::configIsValid(const GrfQpConfig& config) const {
  return std::isfinite(config.robot_mass) && config.robot_mass > 0.0 &&
         config.body_inertia.allFinite() &&
         config.body_inertia.determinant() > 1e-12 &&
         std::isfinite(config.gravity) && config.gravity > 0.0 &&
         std::isfinite(config.friction_coefficient) &&
         config.friction_coefficient >= 0.0 &&
         std::isfinite(config.minimum_normal_force) &&
         config.minimum_normal_force >= 0.0 &&
         std::isfinite(config.maximum_normal_force) &&
         config.maximum_normal_force > config.minimum_normal_force &&
         positiveFinite(config.force_tracking_weight) &&
         positiveFinite(config.torque_tracking_weight) &&
         std::isfinite(config.force_regularization) &&
         config.force_regularization > 0.0 &&
         std::isfinite(config.force_rate_regularization) &&
         config.force_rate_regularization >= 0.0 &&
         config.maximum_iterations >= 1 && config.maximum_iterations <= 1000 &&
         std::isfinite(config.convergence_tolerance) &&
         config.convergence_tolerance > 0.0 &&
         std::isfinite(config.gradient_step_scale) &&
         config.gradient_step_scale > 0.0 && config.gradient_step_scale <= 1.0;
}

bool GrfQp::setConfig(const GrfQpConfig& config) {
  if (!configIsValid(config)) {
    return false;
  }
  config_ = config;
  resetWarmStart();
  return true;
}

void GrfQp::resetWarmStart() {
  previous_forces_.setZero();
}

Eigen::Vector3d GrfQp::projectForce(const Eigen::Vector3d& force,
                                    bool contact) const {
  if (!contact || !force.allFinite()) {
    return Eigen::Vector3d::Zero();
  }
  Eigen::Vector3d projected = force;
  projected.z() = std::max(config_.minimum_normal_force,
                           std::min(config_.maximum_normal_force,
                                    projected.z()));
  const double maximum_tangent =
      config_.friction_coefficient * projected.z();
  const double tangent_norm = projected.head<2>().norm();
  if (tangent_norm > maximum_tangent && tangent_norm > 1e-12) {
    projected.head<2>() *= maximum_tangent / tangent_norm;
  }
  return projected;
}

GrfQpResult GrfQp::fallback(
    const std::array<bool, 4>& contact,
    const Vector6d* desired_wrench) const {
  GrfQpResult result;
  result.used_fallback = true;
  if (desired_wrench != nullptr && desired_wrench->allFinite()) {
    result.desired_wrench_world = *desired_wrench;
  }
  const int count = contactCount(contact);
  if (count == 0) {
    result.objective = 0.0;
    result.wrench_error_norm = result.desired_wrench_world.norm();
    return result;
  }
  const double support_force = std::max(
      config_.minimum_normal_force,
      std::min(config_.maximum_normal_force,
               config_.robot_mass * config_.gravity / count));
  for (int leg = 0; leg < 4; ++leg) {
    if (contact[leg]) {
      result.forces_world(2, leg) = support_force;
    }
  }
  result.achieved_wrench_world.head<3>() =
      result.forces_world.rowwise().sum();
  result.objective = 0.0;
  result.wrench_error_norm =
      (result.achieved_wrench_world - result.desired_wrench_world).norm();
  return result;
}

GrfQpResult GrfQp::solve(const GrfQpInput& input) {
  if (!input.allFinite() || !configIsValid(config_) ||
      std::abs(input.rotation_world_from_body.determinant()) < 0.5) {
    return fallback(input.contact, nullptr);
  }

  Vector6d desired_wrench = Vector6d::Zero();
  desired_wrench.head<3>() =
      config_.robot_mass *
      (input.desired_linear_acceleration_world +
       Eigen::Vector3d(0.0, 0.0, config_.gravity));
  const Eigen::Vector3d angular_momentum_body =
      config_.body_inertia * input.angular_velocity_body;
  const Eigen::Vector3d torque_body =
      config_.body_inertia * input.desired_angular_acceleration_body +
      input.angular_velocity_body.cross(angular_momentum_body);
  desired_wrench.tail<3>() = input.rotation_world_from_body * torque_body;
  if (!desired_wrench.allFinite()) {
    return fallback(input.contact, nullptr);
  }
  return solveWrench(desired_wrench, input.foot_positions_world_from_com,
                     input.contact);
}

GrfQpResult GrfQp::solveWrench(
    const Vector6d& desired_wrench_world,
    const Eigen::Matrix<double, 3, 4>& foot_positions_world_from_com,
    const std::array<bool, 4>& contact) {
  if (!desired_wrench_world.allFinite() ||
      !foot_positions_world_from_com.allFinite() ||
      !configIsValid(config_) || contactCount(contact) == 0) {
    return fallback(contact, &desired_wrench_world);
  }

  Matrix6x12d wrench_map = Matrix6x12d::Zero();
  for (int leg = 0; leg < 4; ++leg) {
    wrench_map.block<3, 3>(0, 3 * leg) = Eigen::Matrix3d::Identity();
    wrench_map.block<3, 3>(3, 3 * leg) =
        skew(foot_positions_world_from_com.col(leg));
  }
  Vector6d wrench_weights;
  wrench_weights.head<3>() = config_.force_tracking_weight;
  wrench_weights.tail<3>() = config_.torque_tracking_weight;
  const Eigen::DiagonalMatrix<double, 6> weighting(wrench_weights);

  const Matrix12d hessian =
      wrench_map.transpose() * weighting * wrench_map +
      (config_.force_regularization + config_.force_rate_regularization) *
          Matrix12d::Identity();
  const Vector12d right_hand_side =
      wrench_map.transpose() * weighting * desired_wrench_world +
      config_.force_rate_regularization * previous_forces_;
  if (!hessian.allFinite() || !right_hand_side.allFinite()) {
    return fallback(contact, &desired_wrench_world);
  }

  // The maximum absolute row sum bounds the largest eigenvalue for this
  // symmetric positive-definite Hessian and gives a safe fixed step size.
  const double lipschitz_bound =
      hessian.cwiseAbs().rowwise().sum().maxCoeff();
  if (!std::isfinite(lipschitz_bound) || lipschitz_bound <= 1e-12) {
    return fallback(contact, &desired_wrench_world);
  }
  const double step_size = config_.gradient_step_scale / lipschitz_bound;

  Vector12d forces = previous_forces_;
  for (int leg = 0; leg < 4; ++leg) {
    forces.segment<3>(3 * leg) =
        projectForce(forces.segment<3>(3 * leg), contact[leg]);
  }
  bool converged = false;
  int completed_iterations = 0;
  for (int iteration = 0; iteration < config_.maximum_iterations;
       ++iteration) {
    const Vector12d gradient = hessian * forces - right_hand_side;
    Vector12d next = forces - step_size * gradient;
    for (int leg = 0; leg < 4; ++leg) {
      next.segment<3>(3 * leg) =
          projectForce(next.segment<3>(3 * leg), contact[leg]);
    }
    completed_iterations = iteration + 1;
    if (!next.allFinite()) {
      return fallback(contact, &desired_wrench_world);
    }
    const double update_norm = (next - forces).norm();
    forces = next;
    if (update_norm <=
        config_.convergence_tolerance * (1.0 + forces.norm())) {
      converged = true;
      break;
    }
  }

  GrfQpResult result;
  result.desired_wrench_world = desired_wrench_world;
  for (int leg = 0; leg < 4; ++leg) {
    result.forces_world.col(leg) = forces.segment<3>(3 * leg);
  }
  result.achieved_wrench_world = wrench_map * forces;
  const Vector6d wrench_error =
      result.achieved_wrench_world - desired_wrench_world;
  const Vector12d force_delta = forces - previous_forces_;
  result.objective =
      0.5 * wrench_error.dot(weighting * wrench_error) +
      0.5 * config_.force_regularization * forces.squaredNorm() +
      0.5 * config_.force_rate_regularization * force_delta.squaredNorm();
  result.wrench_error_norm = wrench_error.norm();
  result.iterations = completed_iterations;
  result.valid = result.forces_world.allFinite() &&
                 result.achieved_wrench_world.allFinite() &&
                 std::isfinite(result.objective);
  result.converged = converged;
  result.used_fallback = false;
  if (!result.valid) {
    return fallback(contact, &desired_wrench_world);
  }
  previous_forces_ = forces;
  return result;
}

}  // namespace competition_control
