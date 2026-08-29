#ifndef COMPETITION_CONTROL_CENTROIDAL_MPC_H_
#define COMPETITION_CONTROL_CENTROIDAL_MPC_H_

#include <Eigen/Core>
#include <Eigen/StdVector>

#include <vector>

namespace competition_control {

// World-aligned small-angle centroidal state used by the lightweight MPC.
// This is intentionally not advertised as a full nonlinear rigid-body MPC.
struct CentroidalState {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  CentroidalState();

  Eigen::Vector3d position_world;
  Eigen::Vector3d velocity_world;
  Eigen::Vector3d orientation_rpy;
  Eigen::Vector3d angular_velocity_world;

  bool allFinite() const;
};

struct CentroidalReference {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  CentroidalReference();

  Eigen::Vector3d position_world;
  Eigen::Vector3d velocity_world;
  Eigen::Vector3d orientation_rpy;
  Eigen::Vector3d angular_velocity_world;
  Eigen::Vector3d linear_acceleration_feedforward_world;
  Eigen::Vector3d angular_acceleration_feedforward_world;

  bool allFinite() const;
};

struct CentroidalMpcConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  CentroidalMpcConfig();

  int horizon_steps;
  double time_step;
  double terminal_weight_scale;

  Eigen::Vector3d position_weight;
  Eigen::Vector3d velocity_weight;
  Eigen::Vector3d orientation_weight;
  Eigen::Vector3d angular_velocity_weight;
  Eigen::Vector3d linear_acceleration_weight;
  Eigen::Vector3d angular_acceleration_weight;

  Eigen::Vector3d maximum_linear_acceleration;
  Eigen::Vector3d maximum_angular_acceleration;

  // Used only if the finite-horizon solve becomes numerically invalid.
  Eigen::Vector3d fallback_position_kp;
  Eigen::Vector3d fallback_velocity_kd;
  Eigen::Vector3d fallback_orientation_kp;
  Eigen::Vector3d fallback_angular_velocity_kd;
};

struct CentroidalMpcResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  CentroidalMpcResult();

  Eigen::Vector3d linear_acceleration_world;
  Eigen::Vector3d angular_acceleration_world;
  std::vector<CentroidalState, Eigen::aligned_allocator<CentroidalState>>
      predicted_states;
  double objective;
  bool valid;
  bool used_fallback;
};

// Finite-horizon linear centroidal MPC. It predicts translation as a double
// integrator and roll/pitch/yaw with angular-rate double integrators. The first
// optimal acceleration is passed to the GRF-QP. Joint/foot tasks remain the
// responsibility of the WBC-lite layer in the control node.
class CentroidalMpc {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit CentroidalMpc(
      const CentroidalMpcConfig& config = CentroidalMpcConfig());

  const CentroidalMpcConfig& config() const { return config_; }
  bool setConfig(const CentroidalMpcConfig& config);

  CentroidalMpcResult solve(const CentroidalState& state,
                            const CentroidalReference& reference) const;

 private:
  bool configIsValid(const CentroidalMpcConfig& config) const;
  CentroidalMpcResult fallback(const CentroidalState& state,
                               const CentroidalReference& reference) const;

  CentroidalMpcConfig config_;
};

}  // namespace competition_control

#endif  // COMPETITION_CONTROL_CENTROIDAL_MPC_H_
