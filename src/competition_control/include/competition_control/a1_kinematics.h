#ifndef COMPETITION_CONTROL_A1_KINEMATICS_H_
#define COMPETITION_CONTROL_A1_KINEMATICS_H_

#include <Eigen/Core>

#include <cstddef>

namespace competition_control {

using Vector3d = Eigen::Vector3d;
using Matrix3d = Eigen::Matrix3d;
using Matrix34d = Eigen::Matrix<double, 3, 4>;
using Vector12d = Eigen::Matrix<double, 12, 1>;

// Joint/leg ordering matches the Unitree A1 low-level interface.
enum class LegId : int {
  kFrontRight = 0,
  kFrontLeft = 1,
  kRearRight = 2,
  kRearLeft = 3,
};

struct A1Geometry {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  A1Geometry();

  double abad_length;
  double thigh_length;
  double calf_length;
  Matrix34d hip_offsets_body;
};

// Analytic A1 leg kinematics. Frames use x forward, y left, z up.
// Joint order is abad, hip, knee; the normal bent-knee branch has knee < 0.
class A1Kinematics {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit A1Kinematics(const A1Geometry& geometry = A1Geometry());

  const A1Geometry& geometry() const { return geometry_; }

  Vector3d forwardHip(LegId leg, const Vector3d& joints) const;
  Vector3d forwardBody(LegId leg, const Vector3d& joints) const;
  Matrix34d forwardAllBody(const Vector12d& joints) const;

  // Returns true only when the requested point is exactly reachable. For a
  // finite but unreachable point, a finite nearest-boundary solution is still
  // written to joints so a caller can fail safely instead of propagating NaN.
  bool inverseHip(LegId leg, const Vector3d& foot_position,
                  Vector3d* joints) const;
  bool inverseBody(LegId leg, const Vector3d& foot_position,
                   Vector3d* joints) const;
  bool inverseAllBody(const Matrix34d& foot_positions,
                      Vector12d* joints) const;

  Matrix3d jacobianHip(LegId leg, const Vector3d& joints) const;
  Vector3d footVelocityHip(LegId leg, const Vector3d& joints,
                           const Vector3d& joint_velocity) const;
  Vector3d jointTorqueFromFootForce(LegId leg, const Vector3d& joints,
                                    const Vector3d& foot_force) const;

  Matrix34d nominalFeetBody(double body_height = 0.318) const;

  static bool isValidLeg(LegId leg);
  static int legIndex(LegId leg);

 private:
  double sideSign(LegId leg) const;

  A1Geometry geometry_;
};

}  // namespace competition_control

#endif  // COMPETITION_CONTROL_A1_KINEMATICS_H_
