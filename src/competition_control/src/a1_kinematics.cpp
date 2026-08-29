#include "competition_control/a1_kinematics.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace competition_control {
namespace {

constexpr double kPi = 3.14159265358979323846;

double clamp(double value, double lower, double upper) {
  return std::max(lower, std::min(upper, value));
}

}  // namespace

A1Geometry::A1Geometry()
    : abad_length(0.0838), thigh_length(0.2), calf_length(0.2) {
  hip_offsets_body << 0.1805, 0.1805, -0.1805, -0.1805,
      -0.047, 0.047, -0.047, 0.047,
      0.0, 0.0, 0.0, 0.0;
}

A1Kinematics::A1Kinematics(const A1Geometry& geometry)
    : geometry_(geometry) {}

bool A1Kinematics::isValidLeg(LegId leg) {
  const int index = static_cast<int>(leg);
  return index >= 0 && index < 4;
}

int A1Kinematics::legIndex(LegId leg) {
  return isValidLeg(leg) ? static_cast<int>(leg) : -1;
}

double A1Kinematics::sideSign(LegId leg) const {
  const int index = legIndex(leg);
  if (index < 0) {
    return 0.0;
  }
  return (index == 0 || index == 2) ? -1.0 : 1.0;
}

Vector3d A1Kinematics::forwardHip(LegId leg,
                                  const Vector3d& joints) const {
  if (!isValidLeg(leg) || !joints.allFinite()) {
    return Vector3d::Zero();
  }

  const double l1 = sideSign(leg) * geometry_.abad_length;
  const double l2 = -geometry_.thigh_length;
  const double l3 = -geometry_.calf_length;
  const double q1 = joints.x();
  const double q2 = joints.y();
  const double q3 = joints.z();
  const double s1 = std::sin(q1);
  const double c1 = std::cos(q1);
  const double s2 = std::sin(q2);
  const double c2 = std::cos(q2);
  const double s23 = std::sin(q2 + q3);
  const double c23 = std::cos(q2 + q3);

  Vector3d result;
  result.x() = l3 * s23 + l2 * s2;
  result.y() = -l3 * s1 * c23 + l1 * c1 - l2 * c2 * s1;
  result.z() = l3 * c1 * c23 + l1 * s1 + l2 * c1 * c2;
  return result;
}

Vector3d A1Kinematics::forwardBody(LegId leg,
                                   const Vector3d& joints) const {
  const int index = legIndex(leg);
  if (index < 0) {
    return Vector3d::Zero();
  }
  return geometry_.hip_offsets_body.col(index) + forwardHip(leg, joints);
}

Matrix34d A1Kinematics::forwardAllBody(const Vector12d& joints) const {
  Matrix34d result = Matrix34d::Zero();
  if (!joints.allFinite()) {
    return result;
  }
  for (int leg = 0; leg < 4; ++leg) {
    result.col(leg) = forwardBody(static_cast<LegId>(leg),
                                  joints.segment<3>(3 * leg));
  }
  return result;
}

bool A1Kinematics::inverseHip(LegId leg, const Vector3d& foot_position,
                              Vector3d* joints) const {
  if (joints == nullptr) {
    return false;
  }
  joints->setZero();
  if (!isValidLeg(leg) || !foot_position.allFinite() ||
      !(geometry_.abad_length > 0.0) ||
      !(geometry_.thigh_length > 0.0) ||
      !(geometry_.calf_length > 0.0)) {
    return false;
  }

  const double px = foot_position.x();
  const double py = foot_position.y();
  const double pz = foot_position.z();
  const double abad_signed = sideSign(leg) * geometry_.abad_length;
  const double radial_squared = py * py + pz * pz;
  const double sagittal_squared = radial_squared -
                                  geometry_.abad_length * geometry_.abad_length;
  const double sagittal_distance =
      std::sqrt(std::max(0.0, sagittal_squared));
  const double shoulder_to_foot_squared =
      px * px + py * py + pz * pz -
      geometry_.abad_length * geometry_.abad_length;
  const double shoulder_to_foot =
      std::sqrt(std::max(0.0, shoulder_to_foot_squared));

  const double minimum_reach =
      std::abs(geometry_.thigh_length - geometry_.calf_length);
  const double maximum_reach = geometry_.thigh_length + geometry_.calf_length;
  const double reach_epsilon = 1e-9;
  const bool exactly_reachable =
      sagittal_squared >= -reach_epsilon &&
      shoulder_to_foot >= minimum_reach - reach_epsilon &&
      shoulder_to_foot <= maximum_reach + reach_epsilon;

  const double q1 = std::atan2(
      pz * abad_signed + py * sagittal_distance,
      py * abad_signed - pz * sagittal_distance);

  const double bounded_reach =
      clamp(shoulder_to_foot, minimum_reach, maximum_reach);
  // Unitree's A1 branch uses b (the sagittal distance after the abad link)
  // in the cosine rule and returns q3=-(pi-acos(temp)).  Using the seemingly
  // equivalent direct 3-D cosine rule selects the wrong knee branch for the
  // normal standing pose (it drives q2 close to zero and collapses the leg).
  const double knee_cosine = clamp(
      (geometry_.thigh_length * geometry_.thigh_length +
       geometry_.calf_length * geometry_.calf_length -
       bounded_reach * bounded_reach) /
          (2.0 * geometry_.thigh_length * geometry_.calf_length),
      -1.0, 1.0);
  const double q3 = -(kPi - std::acos(knee_cosine));

  // This is the same bent-knee analytic branch used by Unitree's A1 model.
  const double a1 = py * std::sin(q1) - pz * std::cos(q1);
  const double a2 = px;
  const double b3z = -geometry_.thigh_length;
  const double b4z = -geometry_.calf_length;
  const double m1 = b4z * std::sin(q3);
  const double m2 = b3z + b4z * std::cos(q3);
  const double q2 = std::atan2(m1 * a1 + m2 * a2,
                               m1 * a2 - m2 * a1);

  (*joints) << q1, q2, q3;
  if (!joints->allFinite()) {
    joints->setZero();
    return false;
  }
  return exactly_reachable;
}

bool A1Kinematics::inverseBody(LegId leg, const Vector3d& foot_position,
                               Vector3d* joints) const {
  const int index = legIndex(leg);
  if (index < 0 || !foot_position.allFinite()) {
    if (joints != nullptr) {
      joints->setZero();
    }
    return false;
  }
  return inverseHip(leg, foot_position - geometry_.hip_offsets_body.col(index),
                    joints);
}

bool A1Kinematics::inverseAllBody(const Matrix34d& foot_positions,
                                  Vector12d* joints) const {
  if (joints == nullptr) {
    return false;
  }
  joints->setZero();
  if (!foot_positions.allFinite()) {
    return false;
  }
  bool all_reachable = true;
  for (int leg = 0; leg < 4; ++leg) {
    Vector3d leg_joints = Vector3d::Zero();
    const bool reachable = inverseBody(static_cast<LegId>(leg),
                                       foot_positions.col(leg), &leg_joints);
    joints->segment<3>(3 * leg) = leg_joints;
    all_reachable = all_reachable && reachable;
  }
  return all_reachable;
}

Matrix3d A1Kinematics::jacobianHip(LegId leg,
                                   const Vector3d& joints) const {
  Matrix3d jacobian = Matrix3d::Zero();
  if (!isValidLeg(leg) || !joints.allFinite()) {
    return jacobian;
  }

  const double l1 = sideSign(leg) * geometry_.abad_length;
  const double l2 = -geometry_.thigh_length;
  const double l3 = -geometry_.calf_length;
  const double q1 = joints.x();
  const double q2 = joints.y();
  const double q3 = joints.z();
  const double s1 = std::sin(q1);
  const double c1 = std::cos(q1);
  const double s2 = std::sin(q2);
  const double c2 = std::cos(q2);
  const double s23 = std::sin(q2 + q3);
  const double c23 = std::cos(q2 + q3);

  jacobian(0, 0) = 0.0;
  jacobian(1, 0) = -l3 * c1 * c23 - l2 * c1 * c2 - l1 * s1;
  jacobian(2, 0) = -l3 * s1 * c23 - l2 * c2 * s1 + l1 * c1;
  jacobian(0, 1) = l3 * c23 + l2 * c2;
  jacobian(1, 1) = l3 * s1 * s23 + l2 * s1 * s2;
  jacobian(2, 1) = -l3 * c1 * s23 - l2 * c1 * s2;
  jacobian(0, 2) = l3 * c23;
  jacobian(1, 2) = l3 * s1 * s23;
  jacobian(2, 2) = -l3 * c1 * s23;
  return jacobian;
}

Vector3d A1Kinematics::footVelocityHip(
    LegId leg, const Vector3d& joints,
    const Vector3d& joint_velocity) const {
  if (!joint_velocity.allFinite()) {
    return Vector3d::Zero();
  }
  return jacobianHip(leg, joints) * joint_velocity;
}

Vector3d A1Kinematics::jointTorqueFromFootForce(
    LegId leg, const Vector3d& joints,
    const Vector3d& foot_force) const {
  if (!foot_force.allFinite()) {
    return Vector3d::Zero();
  }
  return jacobianHip(leg, joints).transpose() * foot_force;
}

Matrix34d A1Kinematics::nominalFeetBody(double body_height) const {
  Matrix34d feet = geometry_.hip_offsets_body;
  feet.row(1) << -0.1308, 0.1308, -0.1308, 0.1308;
  feet.row(2).setConstant(-std::abs(body_height));
  return feet;
}

}  // namespace competition_control
