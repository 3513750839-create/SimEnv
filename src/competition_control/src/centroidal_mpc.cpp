#include "competition_control/centroidal_mpc.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <limits>

namespace competition_control {
namespace {

constexpr int kStateSize = 12;
constexpr int kInputSize = 6;
constexpr double kPi = 3.14159265358979323846;
using StateVector = Eigen::Matrix<double, kStateSize, 1>;
using InputVector = Eigen::Matrix<double, kInputSize, 1>;
using StateMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;
using InputMatrix = Eigen::Matrix<double, kInputSize, kInputSize>;
using DynamicsInputMatrix = Eigen::Matrix<double, kStateSize, kInputSize>;
using FeedbackMatrix = Eigen::Matrix<double, kInputSize, kStateSize>;

double wrapAngle(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

Eigen::Vector3d shortestOrientationTarget(const Eigen::Vector3d& current,
                                          const Eigen::Vector3d& target) {
  Eigen::Vector3d adjusted = current;
  for (int axis = 0; axis < 3; ++axis) {
    adjusted(axis) += wrapAngle(target(axis) - current(axis));
  }
  return adjusted;
}

StateVector stateVector(const CentroidalState& state) {
  StateVector result;
  result.segment<3>(0) = state.position_world;
  result.segment<3>(3) = state.velocity_world;
  result.segment<3>(6) = state.orientation_rpy;
  result.segment<3>(9) = state.angular_velocity_world;
  return result;
}

CentroidalState unpackState(const StateVector& vector) {
  CentroidalState result;
  result.position_world = vector.segment<3>(0);
  result.velocity_world = vector.segment<3>(3);
  result.orientation_rpy = vector.segment<3>(6);
  result.angular_velocity_world = vector.segment<3>(9);
  return result;
}

StateVector referenceVector(const CentroidalReference& reference,
                            const Eigen::Vector3d& adjusted_orientation,
                            double time) {
  StateVector result;
  const double half_time_squared = 0.5 * time * time;
  result.segment<3>(0) =
      reference.position_world + time * reference.velocity_world +
      half_time_squared * reference.linear_acceleration_feedforward_world;
  result.segment<3>(3) =
      reference.velocity_world +
      time * reference.linear_acceleration_feedforward_world;
  result.segment<3>(6) =
      adjusted_orientation + time * reference.angular_velocity_world +
      half_time_squared * reference.angular_acceleration_feedforward_world;
  result.segment<3>(9) =
      reference.angular_velocity_world +
      time * reference.angular_acceleration_feedforward_world;
  return result;
}

InputVector clampInput(const InputVector& input,
                       const CentroidalMpcConfig& config) {
  InputVector result = input;
  for (int axis = 0; axis < 3; ++axis) {
    result(axis) = std::max(-config.maximum_linear_acceleration(axis),
                            std::min(config.maximum_linear_acceleration(axis),
                                     result(axis)));
    result(axis + 3) =
        std::max(-config.maximum_angular_acceleration(axis),
                 std::min(config.maximum_angular_acceleration(axis),
                          result(axis + 3)));
  }
  return result;
}

bool positiveFinite(const Eigen::Vector3d& vector) {
  return vector.allFinite() && (vector.array() > 0.0).all();
}

bool nonnegativeFinite(const Eigen::Vector3d& vector) {
  return vector.allFinite() && (vector.array() >= 0.0).all();
}

}  // namespace

CentroidalState::CentroidalState()
    : position_world(Eigen::Vector3d::Zero()),
      velocity_world(Eigen::Vector3d::Zero()),
      orientation_rpy(Eigen::Vector3d::Zero()),
      angular_velocity_world(Eigen::Vector3d::Zero()) {}

bool CentroidalState::allFinite() const {
  return position_world.allFinite() && velocity_world.allFinite() &&
         orientation_rpy.allFinite() && angular_velocity_world.allFinite();
}

CentroidalReference::CentroidalReference()
    : position_world(Eigen::Vector3d::Zero()),
      velocity_world(Eigen::Vector3d::Zero()),
      orientation_rpy(Eigen::Vector3d::Zero()),
      angular_velocity_world(Eigen::Vector3d::Zero()),
      linear_acceleration_feedforward_world(Eigen::Vector3d::Zero()),
      angular_acceleration_feedforward_world(Eigen::Vector3d::Zero()) {}

bool CentroidalReference::allFinite() const {
  return position_world.allFinite() && velocity_world.allFinite() &&
         orientation_rpy.allFinite() && angular_velocity_world.allFinite() &&
         linear_acceleration_feedforward_world.allFinite() &&
         angular_acceleration_feedforward_world.allFinite();
}

CentroidalMpcConfig::CentroidalMpcConfig()
    : horizon_steps(15),
      time_step(0.02),
      terminal_weight_scale(6.0),
      position_weight(35.0, 35.0, 90.0),
      velocity_weight(8.0, 8.0, 15.0),
      orientation_weight(120.0, 120.0, 40.0),
      angular_velocity_weight(12.0, 12.0, 8.0),
      linear_acceleration_weight(0.9, 0.9, 1.2),
      angular_acceleration_weight(0.7, 0.7, 1.0),
      maximum_linear_acceleration(3.0, 3.0, 6.0),
      maximum_angular_acceleration(8.0, 8.0, 5.0),
      fallback_position_kp(5.0, 5.0, 12.0),
      fallback_velocity_kd(3.5, 3.5, 5.0),
      fallback_orientation_kp(12.0, 12.0, 7.0),
      fallback_angular_velocity_kd(3.5, 3.5, 2.5) {}

CentroidalMpcResult::CentroidalMpcResult()
    : linear_acceleration_world(Eigen::Vector3d::Zero()),
      angular_acceleration_world(Eigen::Vector3d::Zero()),
      objective(std::numeric_limits<double>::infinity()),
      valid(false),
      used_fallback(false) {}

CentroidalMpc::CentroidalMpc(const CentroidalMpcConfig& config)
    : config_(configIsValid(config) ? config : CentroidalMpcConfig()) {}

bool CentroidalMpc::configIsValid(const CentroidalMpcConfig& config) const {
  return config.horizon_steps >= 1 && config.horizon_steps <= 100 &&
         std::isfinite(config.time_step) && config.time_step > 0.0 &&
         std::isfinite(config.terminal_weight_scale) &&
         config.terminal_weight_scale > 0.0 &&
         nonnegativeFinite(config.position_weight) &&
         nonnegativeFinite(config.velocity_weight) &&
         nonnegativeFinite(config.orientation_weight) &&
         nonnegativeFinite(config.angular_velocity_weight) &&
         positiveFinite(config.linear_acceleration_weight) &&
         positiveFinite(config.angular_acceleration_weight) &&
         positiveFinite(config.maximum_linear_acceleration) &&
         positiveFinite(config.maximum_angular_acceleration) &&
         nonnegativeFinite(config.fallback_position_kp) &&
         nonnegativeFinite(config.fallback_velocity_kd) &&
         nonnegativeFinite(config.fallback_orientation_kp) &&
         nonnegativeFinite(config.fallback_angular_velocity_kd);
}

bool CentroidalMpc::setConfig(const CentroidalMpcConfig& config) {
  if (!configIsValid(config)) {
    return false;
  }
  config_ = config;
  return true;
}

CentroidalMpcResult CentroidalMpc::fallback(
    const CentroidalState& state,
    const CentroidalReference& reference) const {
  CentroidalMpcResult result;
  result.used_fallback = true;
  if (!state.allFinite() || !reference.allFinite()) {
    return result;
  }

  const Eigen::Vector3d orientation_target =
      shortestOrientationTarget(state.orientation_rpy,
                                reference.orientation_rpy);
  InputVector input = InputVector::Zero();
  input.head<3>() =
      config_.fallback_position_kp.cwiseProduct(reference.position_world -
                                                state.position_world) +
      config_.fallback_velocity_kd.cwiseProduct(reference.velocity_world -
                                                state.velocity_world) +
      reference.linear_acceleration_feedforward_world;
  input.tail<3>() =
      config_.fallback_orientation_kp.cwiseProduct(
          orientation_target - state.orientation_rpy) +
      config_.fallback_angular_velocity_kd.cwiseProduct(
          reference.angular_velocity_world - state.angular_velocity_world) +
      reference.angular_acceleration_feedforward_world;
  input = clampInput(input, config_);
  if (!input.allFinite()) {
    return result;
  }
  result.linear_acceleration_world = input.head<3>();
  result.angular_acceleration_world = input.tail<3>();
  result.predicted_states.push_back(state);
  return result;
}

CentroidalMpcResult CentroidalMpc::solve(
    const CentroidalState& state,
    const CentroidalReference& reference) const {
  if (!state.allFinite() || !reference.allFinite() ||
      !configIsValid(config_)) {
    return fallback(state, reference);
  }

  const int horizon = config_.horizon_steps;
  const double dt = config_.time_step;
  StateMatrix dynamics = StateMatrix::Identity();
  DynamicsInputMatrix input_dynamics = DynamicsInputMatrix::Zero();
  dynamics.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
  dynamics.block<3, 3>(6, 9) = dt * Eigen::Matrix3d::Identity();
  input_dynamics.block<3, 3>(0, 0) =
      0.5 * dt * dt * Eigen::Matrix3d::Identity();
  input_dynamics.block<3, 3>(3, 0) =
      dt * Eigen::Matrix3d::Identity();
  input_dynamics.block<3, 3>(6, 3) =
      0.5 * dt * dt * Eigen::Matrix3d::Identity();
  input_dynamics.block<3, 3>(9, 3) =
      dt * Eigen::Matrix3d::Identity();

  StateMatrix state_weight = StateMatrix::Zero();
  state_weight.diagonal().segment<3>(0) = config_.position_weight;
  state_weight.diagonal().segment<3>(3) = config_.velocity_weight;
  state_weight.diagonal().segment<3>(6) = config_.orientation_weight;
  state_weight.diagonal().segment<3>(9) =
      config_.angular_velocity_weight;
  InputMatrix input_weight = InputMatrix::Zero();
  input_weight.diagonal().head<3>() = config_.linear_acceleration_weight;
  input_weight.diagonal().tail<3>() = config_.angular_acceleration_weight;

  const Eigen::Vector3d orientation_target =
      shortestOrientationTarget(state.orientation_rpy,
                                reference.orientation_rpy);
  StateMatrix value_hessian =
      config_.terminal_weight_scale * state_weight;
  StateVector value_linear =
      -value_hessian * referenceVector(reference, orientation_target,
                                       horizon * dt);

  std::vector<FeedbackMatrix, Eigen::aligned_allocator<FeedbackMatrix>> gains(
      horizon);
  std::vector<InputVector, Eigen::aligned_allocator<InputVector>> offsets(
      horizon);

  for (int step = horizon - 1; step >= 0; --step) {
    const InputMatrix control_hessian =
        input_weight + input_dynamics.transpose() * value_hessian *
                           input_dynamics;
    Eigen::LDLT<InputMatrix> decomposition(control_hessian);
    if (decomposition.info() != Eigen::Success ||
        !decomposition.vectorD().allFinite() ||
        decomposition.vectorD().minCoeff() <= 1e-12) {
      return fallback(state, reference);
    }

    const FeedbackMatrix input_state_term =
        input_dynamics.transpose() * value_hessian * dynamics;
    const InputVector input_linear_term =
        input_dynamics.transpose() * value_linear;
    gains[step] = -decomposition.solve(input_state_term);
    offsets[step] = -decomposition.solve(input_linear_term);
    if (!gains[step].allFinite() || !offsets[step].allFinite()) {
      return fallback(state, reference);
    }

    const StateMatrix previous_hessian = value_hessian;
    const StateVector previous_linear = value_linear;
    value_hessian =
        state_weight + dynamics.transpose() * previous_hessian * dynamics -
        input_state_term.transpose() * decomposition.solve(input_state_term);
    const StateVector stage_linear =
        -state_weight * referenceVector(reference, orientation_target,
                                        step * dt);
    value_linear =
        stage_linear + dynamics.transpose() * previous_linear -
        input_state_term.transpose() * decomposition.solve(input_linear_term);
    value_hessian = 0.5 * (value_hessian + value_hessian.transpose());
    if (!value_hessian.allFinite() || !value_linear.allFinite()) {
      return fallback(state, reference);
    }
  }

  CentroidalMpcResult result;
  result.objective = 0.0;
  result.predicted_states.reserve(static_cast<std::size_t>(horizon + 1));
  StateVector predicted = stateVector(state);
  result.predicted_states.push_back(unpackState(predicted));
  InputVector first_input = InputVector::Zero();
  for (int step = 0; step < horizon; ++step) {
    InputVector input = clampInput(gains[step] * predicted + offsets[step],
                                   config_);
    if (!input.allFinite()) {
      return fallback(state, reference);
    }
    if (step == 0) {
      first_input = input;
    }
    const StateVector desired = referenceVector(
        reference, orientation_target, static_cast<double>(step) * dt);
    const StateVector error = predicted - desired;
    result.objective += error.dot(state_weight * error) +
                        input.dot(input_weight * input);
    predicted = dynamics * predicted + input_dynamics * input;
    if (!predicted.allFinite()) {
      return fallback(state, reference);
    }
    result.predicted_states.push_back(unpackState(predicted));
  }
  const StateVector terminal_error =
      predicted - referenceVector(reference, orientation_target, horizon * dt);
  result.objective += terminal_error.dot(
      config_.terminal_weight_scale * state_weight * terminal_error);
  if (!std::isfinite(result.objective)) {
    return fallback(state, reference);
  }

  result.linear_acceleration_world = first_input.head<3>();
  result.angular_acceleration_world = first_input.tail<3>();
  result.valid = true;
  result.used_fallback = false;
  return result;
}

}  // namespace competition_control
