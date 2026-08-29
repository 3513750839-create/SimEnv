#include <gtest/gtest.h>

#include <bspline_opt/uniform_bspline.h>

#include <algorithm>
#include <vector>

namespace scan_planner
{
namespace
{

TEST(PlanarBsplineTest, ConstantHeightProducesZeroVerticalMotion)
{
  constexpr double planar_z = -0.28;
  constexpr double interval = 0.20;

  std::vector<Eigen::Vector3d> samples;
  for (int index = 0; index < 8; ++index)
    samples.emplace_back(0.12 * index, 0.03 * index, planar_z);

  std::vector<Eigen::Vector3d> derivatives{
      Eigen::Vector3d(0.55, 0.0, 0.0),
      Eigen::Vector3d(0.55, 0.0, 0.0),
      Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero()};

  Eigen::MatrixXd control_points;
  UniformBspline::parameterizeToBspline(
      interval, samples, derivatives, control_points);
  ASSERT_EQ(control_points.rows(), 3);
  ASSERT_GT(control_points.cols(), 3);
  EXPECT_NEAR(control_points.row(2).minCoeff(), planar_z, 1e-10);
  EXPECT_NEAR(control_points.row(2).maxCoeff(), planar_z, 1e-10);

  UniformBspline position(control_points, 3, interval);
  UniformBspline velocity = position.getDerivative();
  UniformBspline acceleration = velocity.getDerivative();
  const double duration = position.getTimeSum();
  for (int index = 0; index <= 50; ++index)
  {
    const double time = duration * index / 50.0;
    EXPECT_NEAR(position.evaluateDeBoorT(time).z(), planar_z, 1e-10);
    EXPECT_NEAR(velocity.evaluateDeBoorT(time).z(), 0.0, 1e-10);
    EXPECT_NEAR(acceleration.evaluateDeBoorT(time).z(), 0.0, 1e-10);
  }
}

}  // namespace
}  // namespace scan_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
