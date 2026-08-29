#include <competition_slam/gazebo_truth_pose_mapping.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace competition_slam {
namespace {

ros::Time timeFromSec(const double seconds) {
  ros::Time stamp;
  stamp.fromSec(seconds);
  return stamp;
}

Eigen::Isometry3d translation(const double x, const double y, const double z) {
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = Eigen::Vector3d(x, y, z);
  return result;
}

Eigen::Isometry3d pose(const double x, const double y, const double z,
                       const double yaw) {
  Eigen::Isometry3d result = translation(x, y, z);
  result.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return result;
}

}  // namespace

TEST(GazeboTruthPoseMapping, ComposesTruthFromFastLioPose) {
  const Eigen::Isometry3d truth_from_base = translation(10.0, 2.0, 0.4);
  const Eigen::Isometry3d fast_from_imu = translation(1.0, 0.0, 0.0);
  const Eigen::Isometry3d imu_from_base = translation(0.2, 0.0, 0.1);
  Eigen::Isometry3d truth_from_fast = Eigen::Isometry3d::Identity();

  ASSERT_TRUE(composeTruthFromFastLio(
      truth_from_base, fast_from_imu, imu_from_base, &truth_from_fast));
  const Eigen::Vector3d point_in_fast(1.2, 3.0, 0.5);
  const Eigen::Vector3d point_in_truth = truth_from_fast * point_in_fast;
  EXPECT_NEAR(10.0, point_in_truth.x(), 1e-9);
  EXPECT_NEAR(5.0, point_in_truth.y(), 1e-9);
  EXPECT_NEAR(0.8, point_in_truth.z(), 1e-9);
}

TEST(GazeboTruthPoseMapping,
     RebasesBirthPoseToIdentityWithAxesAlignedToInitialBase) {
  const Eigen::Isometry3d map_from_birth =
      pose(0.0, -3.2, 0.6, M_PI_2);
  Eigen::Isometry3d odom_from_base = Eigen::Isometry3d::Identity();

  ASSERT_TRUE(rebasePoseToInitialBase(
      map_from_birth, map_from_birth, &odom_from_base));
  EXPECT_NEAR(0.0, odom_from_base.translation().norm(), 1e-12);
  EXPECT_TRUE(odom_from_base.linear().isApprox(
      Eigen::Matrix3d::Identity(), 1e-12));

  // 出生朝向为 world +Y，因此之后沿 world +Y 前进 1 m 对应 odom +X。
  const Eigen::Isometry3d map_from_moved_base =
      pose(0.0, -2.2, 0.6, M_PI_2);
  ASSERT_TRUE(rebasePoseToInitialBase(
      map_from_birth, map_from_moved_base, &odom_from_base));
  EXPECT_NEAR(1.0, odom_from_base.translation().x(), 1e-12);
  EXPECT_NEAR(0.0, odom_from_base.translation().y(), 1e-12);
  EXPECT_NEAR(0.0, odom_from_base.translation().z(), 1e-12);
}

TEST(GazeboTruthPoseMapping, RejectsInvalidTransform) {
  Eigen::Isometry3d invalid = Eigen::Isometry3d::Identity();
  invalid.matrix()(0, 0) = std::numeric_limits<double>::quiet_NaN();
  Eigen::Isometry3d output = Eigen::Isometry3d::Identity();
  EXPECT_FALSE(composeTruthFromFastLio(
      invalid, Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity(),
      &output));
}

TEST(GazeboTruthPoseMapping, ChoosesNearestSimulationTimestamp) {
  std::deque<PoseSample> samples;
  samples.push_back({timeFromSec(10.00), translation(1.0, 0.0, 0.0)});
  samples.push_back({timeFromSec(10.04), translation(2.0, 0.0, 0.0)});
  samples.push_back({timeFromSec(10.20), translation(3.0, 0.0, 0.0)});
  PoseSample result;
  ASSERT_TRUE(chooseNearestPose(samples, timeFromSec(10.03), 0.05, &result));
  EXPECT_DOUBLE_EQ(2.0, result.pose.translation().x());
  EXPECT_FALSE(chooseNearestPose(samples, timeFromSec(10.30), 0.05, &result));
}

TEST(GazeboTruthPoseMapping, SelfFilterUsesBaseFrameBoundingBox) {
  const AxisAlignedBox box;
  EXPECT_TRUE(validAxisAlignedBox(box));
  EXPECT_TRUE(pointInsideAxisAlignedBox(
      Eigen::Vector3d(0.20, 0.10, -0.20), box));
  EXPECT_TRUE(pointInsideAxisAlignedBox(
      Eigen::Vector3d(box.maximum_x, box.maximum_y, box.maximum_z), box));
  EXPECT_FALSE(pointInsideAxisAlignedBox(
      Eigen::Vector3d(1.01, 0.0, 0.0), box));
  EXPECT_FALSE(pointInsideAxisAlignedBox(
      Eigen::Vector3d(0.0, 0.81, 0.0), box));
  EXPECT_FALSE(pointInsideAxisAlignedBox(
      Eigen::Vector3d(0.0, 0.0, 0.46), box));
}

TEST(GazeboTruthPoseMapping, RejectsInvalidSelfFilterBox) {
  AxisAlignedBox box;
  box.minimum_x = box.maximum_x;
  EXPECT_FALSE(validAxisAlignedBox(box));
  EXPECT_FALSE(pointInsideAxisAlignedBox(Eigen::Vector3d::Zero(), box));
}

TEST(GazeboTruthPoseMapping, BoundsVoxelMapAndDeduplicatesPoints) {
  TruthVoxelMap map;
  const std::vector<Eigen::Vector4f> points = {
      Eigen::Vector4f(0.01F, 0.01F, 0.01F, 1.0F),
      Eigen::Vector4f(0.02F, 0.02F, 0.02F, 2.0F),
      Eigen::Vector4f(0.11F, 0.01F, 0.01F, 3.0F),
      Eigen::Vector4f(0.21F, 0.01F, 0.01F, 4.0F)};
  map.insert(points, 0.1, 2);
  EXPECT_EQ(2U, map.size());
  EXPECT_EQ(2U, map.snapshot().size());
}

}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
