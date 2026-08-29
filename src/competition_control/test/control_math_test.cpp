#include <competition_control/a1_kinematics.h>
#include <competition_control/centroidal_mpc.h>
#include <competition_control/grf_qp.h>

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

namespace competition_control {
namespace {

TEST(A1KinematicsTest, ForwardInverseRoundTripAllLegs) {
  A1Kinematics kinematics;
  for (int index = 0; index < 4; ++index) {
    const LegId leg = static_cast<LegId>(index);
    const Vector3d joints(0.05 * ((index % 2 == 0) ? -1.0 : 1.0),
                          0.78, -1.55);
    const Vector3d expected_foot = kinematics.forwardBody(leg, joints);
    Vector3d recovered_joints;
    ASSERT_TRUE(kinematics.inverseBody(leg, expected_foot,
                                       &recovered_joints));
    EXPECT_TRUE(recovered_joints.allFinite());
    EXPECT_NEAR((kinematics.forwardBody(leg, recovered_joints) -
                 expected_foot).norm(),
                0.0, 1e-9);
  }
}

TEST(A1KinematicsTest, AnalyticJacobianMatchesFiniteDifference) {
  A1Kinematics kinematics;
  constexpr double kStep = 1e-7;
  for (int index = 0; index < 4; ++index) {
    const LegId leg = static_cast<LegId>(index);
    const Vector3d joints(0.08, 0.72, -1.42);
    Matrix3d numeric = Matrix3d::Zero();
    for (int joint = 0; joint < 3; ++joint) {
      Vector3d positive = joints;
      Vector3d negative = joints;
      positive(joint) += kStep;
      negative(joint) -= kStep;
      numeric.col(joint) =
          (kinematics.forwardHip(leg, positive) -
           kinematics.forwardHip(leg, negative)) /
          (2.0 * kStep);
    }
    EXPECT_NEAR((kinematics.jacobianHip(leg, joints) - numeric).norm(),
                0.0, 1e-8);
  }
}

TEST(A1KinematicsTest, UnreachableRequestNeverProducesNan) {
  A1Kinematics kinematics;
  Vector3d joints;
  EXPECT_FALSE(kinematics.inverseHip(LegId::kFrontRight,
                                     Vector3d(2.0, 0.0, 0.0), &joints));
  EXPECT_TRUE(joints.allFinite());

  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(kinematics.inverseHip(LegId::kFrontRight,
                                     Vector3d(nan, 0.0, 0.0), &joints));
  EXPECT_TRUE(joints.allFinite());
}

TEST(A1KinematicsTest, NominalFeetHaveExpectedA1Symmetry) {
  A1Kinematics kinematics;
  const Matrix34d feet = kinematics.nominalFeetBody(0.318);
  EXPECT_NEAR(feet(0, 0), feet(0, 1), 1e-12);
  EXPECT_NEAR(feet(0, 2), feet(0, 3), 1e-12);
  EXPECT_NEAR(feet(1, 0), -feet(1, 1), 1e-12);
  EXPECT_NEAR(feet(1, 2), -feet(1, 3), 1e-12);
  EXPECT_NEAR(feet.row(2).maxCoeff(), -0.318, 1e-12);
}

TEST(CentroidalMpcTest, PredictsForwardMotionTowardReference) {
  CentroidalMpc mpc;
  CentroidalState state;
  CentroidalReference reference;
  reference.position_world.x() = 1.0;

  const CentroidalMpcResult result = mpc.solve(state, reference);

  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.used_fallback);
  EXPECT_GT(result.linear_acceleration_world.x(), 0.0);
  EXPECT_LE(std::abs(result.linear_acceleration_world.x()),
            mpc.config().maximum_linear_acceleration.x() + 1e-12);
  ASSERT_EQ(static_cast<std::size_t>(mpc.config().horizon_steps + 1),
            result.predicted_states.size());
  EXPECT_GT(result.predicted_states.back().position_world.x(), 0.0);
  EXPECT_TRUE(std::isfinite(result.objective));
}

TEST(CentroidalMpcTest, CorrectsRollAndHonorsAccelerationLimit) {
  CentroidalMpcConfig config;
  config.maximum_angular_acceleration.x() = 1.25;
  CentroidalMpc mpc(config);
  CentroidalState state;
  state.orientation_rpy.x() = 0.3;
  CentroidalReference reference;

  const CentroidalMpcResult result = mpc.solve(state, reference);

  ASSERT_TRUE(result.valid);
  EXPECT_LT(result.angular_acceleration_world.x(), 0.0);
  EXPECT_LE(std::abs(result.angular_acceleration_world.x()), 1.25 + 1e-12);
  EXPECT_LT(std::abs(result.predicted_states.back().orientation_rpy.x()),
            std::abs(state.orientation_rpy.x()));
}

TEST(CentroidalMpcTest, NonFiniteInputReturnsSafeInvalidResult) {
  CentroidalMpc mpc;
  CentroidalState state;
  CentroidalReference reference;
  state.position_world.x() = std::numeric_limits<double>::quiet_NaN();

  const CentroidalMpcResult result = mpc.solve(state, reference);

  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(result.used_fallback);
  EXPECT_TRUE(result.linear_acceleration_world.allFinite());
  EXPECT_TRUE(result.angular_acceleration_world.allFinite());
  EXPECT_NEAR(result.linear_acceleration_world.norm(), 0.0, 1e-12);
}

Eigen::Matrix<double, 3, 4> NominalFeetFromCom() {
  A1Kinematics kinematics;
  return kinematics.nominalFeetBody(0.318);
}

TEST(GrfQpTest, BalancesStaticWeightAcrossFourFeet) {
  GrfQp qp;
  GrfQpInput input;
  input.foot_positions_world_from_com = NominalFeetFromCom();

  const GrfQpResult result = qp.solve(input);

  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.used_fallback);
  EXPECT_NEAR(result.forces_world.row(0).norm(), 0.0, 1e-6);
  EXPECT_NEAR(result.forces_world.row(1).norm(), 0.0, 1e-6);
  EXPECT_NEAR(result.forces_world.row(2).sum(),
              qp.config().robot_mass * qp.config().gravity, 0.2);
  EXPECT_NEAR(result.forces_world(2, 0), result.forces_world(2, 1), 0.2);
  EXPECT_NEAR(result.forces_world(2, 2), result.forces_world(2, 3), 0.2);
}

TEST(GrfQpTest, SwingLegIsZeroAndStanceForcesRespectCones) {
  GrfQp qp;
  GrfQpInput input;
  input.foot_positions_world_from_com = NominalFeetFromCom();
  input.contact = {{false, true, true, true}};
  input.desired_linear_acceleration_world.x() = 20.0;

  const GrfQpResult result = qp.solve(input);

  ASSERT_TRUE(result.valid);
  EXPECT_NEAR(result.forces_world.col(0).norm(), 0.0, 1e-12);
  for (int leg = 1; leg < 4; ++leg) {
    const double fz = result.forces_world(2, leg);
    EXPECT_GE(fz, qp.config().minimum_normal_force - 1e-12);
    EXPECT_LE(fz, qp.config().maximum_normal_force + 1e-12);
    EXPECT_LE(result.forces_world.col(leg).head<2>().norm(),
              qp.config().friction_coefficient * fz + 1e-9);
  }
}

TEST(GrfQpTest, NonFiniteDemandFallsBackToFiniteVerticalSupport) {
  GrfQp qp;
  GrfQpInput input;
  input.foot_positions_world_from_com = NominalFeetFromCom();
  input.desired_linear_acceleration_world.x() =
      std::numeric_limits<double>::quiet_NaN();

  const GrfQpResult result = qp.solve(input);

  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(result.used_fallback);
  EXPECT_TRUE(result.forces_world.allFinite());
  EXPECT_NEAR(result.forces_world.row(0).norm(), 0.0, 1e-12);
  EXPECT_NEAR(result.forces_world.row(1).norm(), 0.0, 1e-12);
  EXPECT_GT(result.forces_world.row(2).sum(), 0.0);
}

TEST(GrfQpTest, NoContactsReturnsZeroInvalidFallback) {
  GrfQp qp;
  GrfQpInput input;
  input.foot_positions_world_from_com = NominalFeetFromCom();
  input.contact = {{false, false, false, false}};

  const GrfQpResult result = qp.solve(input);

  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(result.used_fallback);
  EXPECT_NEAR(result.forces_world.norm(), 0.0, 1e-12);
}

}  // namespace
}  // namespace competition_control

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
