#include <gtest/gtest.h>

#include <competition_slam/odometry_frame_adapter.h>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/Vector3.h>

#include <limits>

namespace competition_slam {
namespace {

TEST(OdometryFrameAdapterTest, AlignsInitialTiltedImuPoseToLevelBaseFrame) {
  geometry_msgs::Pose fast_world_from_imu;
  fast_world_from_imu.orientation.w = 1.0;

  geometry_msgs::Transform odom_from_fast_world;
  odom_from_fast_world.translation.x = 1.0;
  odom_from_fast_world.rotation.y = 0.7071067811865475;
  odom_from_fast_world.rotation.w = 0.7071067811865476;

  geometry_msgs::Transform imu_from_base;
  imu_from_base.translation.z = -1.0;
  imu_from_base.rotation.y = -0.7071067811865475;
  imu_from_base.rotation.w = 0.7071067811865476;

  const auto world_from_base =
      OdometryFrameAdapter::composeBasePose(
          fast_world_from_imu, odom_from_fast_world, imu_from_base);

  EXPECT_NEAR(0.0, world_from_base.position.x, 1e-12);
  EXPECT_NEAR(0.0, world_from_base.position.y, 1e-12);
  EXPECT_NEAR(0.0, world_from_base.position.z, 1e-12);
  EXPECT_NEAR(0.0, world_from_base.orientation.x, 1e-12);
  EXPECT_NEAR(0.0, world_from_base.orientation.y, 1e-12);
  EXPECT_NEAR(0.0, world_from_base.orientation.z, 1e-12);
  EXPECT_NEAR(1.0, world_from_base.orientation.w, 1e-12);
}

TEST(OdometryFrameAdapterTest,
     UsesImuExtrinsicWhenCalculatingGravityAlignedInitialPose) {
  geometry_msgs::Vector3 acceleration_in_imu;
  acceleration_in_imu.x = -6.936717523;
  acceleration_in_imu.z = 6.936717523;
  geometry_msgs::Transform imu_from_base;
  imu_from_base.rotation.y = -0.3826834324;
  imu_from_base.rotation.w = 0.9238795325;
  geometry_msgs::Pose initial_base_pose;

  ASSERT_TRUE(OdometryFrameAdapter::calculateGravityAlignedInitialBasePose(
      acceleration_in_imu, imu_from_base, &initial_base_pose));

  EXPECT_NEAR(0.0, initial_base_pose.orientation.x, 1e-8);
  EXPECT_NEAR(0.0, initial_base_pose.orientation.y, 1e-8);
  EXPECT_NEAR(0.0, initial_base_pose.orientation.z, 1e-8);
  EXPECT_NEAR(1.0, initial_base_pose.orientation.w, 1e-8);
}

TEST(OdometryFrameAdapterTest,
     PreservesPhysicalBasePitchWhileMakingGravityVertical) {
  geometry_msgs::Vector3 acceleration_in_imu;
  acceleration_in_imu.x = -1.703488623;
  acceleration_in_imu.z = 9.660964057;
  geometry_msgs::Transform imu_from_base;
  imu_from_base.rotation.w = 1.0;
  geometry_msgs::Pose initial_base_pose;

  ASSERT_TRUE(OdometryFrameAdapter::calculateGravityAlignedInitialBasePose(
      acceleration_in_imu, imu_from_base, &initial_base_pose));

  EXPECT_NEAR(0.0, initial_base_pose.orientation.x, 1e-8);
  EXPECT_NEAR(0.087155743, initial_base_pose.orientation.y, 1e-8);
  EXPECT_NEAR(0.0, initial_base_pose.orientation.z, 1e-8);
  EXPECT_NEAR(0.996194698, initial_base_pose.orientation.w, 1e-8);
}

TEST(OdometryFrameAdapterTest,
     UsesAbsoluteImuOrientationAndExtrinsicForInitialBasePose) {
  // world <- imu = Rz(90 deg) * Ry(45 deg), while imu <- base removes the
  // 45-degree sensor mounting pitch. The resulting base yaw must remain 90
  // degrees in the Gazebo/world axes.
  geometry_msgs::Quaternion world_from_imu;
  world_from_imu.x = -0.2705980501;
  world_from_imu.y = 0.2705980501;
  world_from_imu.z = 0.6532814824;
  world_from_imu.w = 0.6532814824;
  geometry_msgs::Transform imu_from_base;
  imu_from_base.rotation.y = -0.3826834324;
  imu_from_base.rotation.w = 0.9238795325;
  geometry_msgs::Pose initial_base_pose;

  ASSERT_TRUE(OdometryFrameAdapter::calculateAbsoluteInitialBasePose(
      world_from_imu, imu_from_base, &initial_base_pose));

  EXPECT_NEAR(0.0, initial_base_pose.orientation.x, 1e-8);
  EXPECT_NEAR(0.0, initial_base_pose.orientation.y, 1e-8);
  EXPECT_NEAR(0.7071067812, initial_base_pose.orientation.z, 1e-8);
  EXPECT_NEAR(0.7071067812, initial_base_pose.orientation.w, 1e-8);
}

TEST(OdometryFrameAdapterTest, RejectsInvalidAbsoluteImuOrientation) {
  geometry_msgs::Quaternion world_from_imu;
  geometry_msgs::Transform imu_from_base;
  imu_from_base.rotation.w = 1.0;
  geometry_msgs::Pose initial_base_pose;

  EXPECT_FALSE(OdometryFrameAdapter::calculateAbsoluteInitialBasePose(
      world_from_imu, imu_from_base, &initial_base_pose));
  world_from_imu.w = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(OdometryFrameAdapter::calculateAbsoluteInitialBasePose(
      world_from_imu, imu_from_base, &initial_base_pose));
}

TEST(OdometryFrameAdapterTest, RejectsDegenerateGravityAlignmentInputs) {
  geometry_msgs::Vector3 acceleration_in_imu;
  geometry_msgs::Transform imu_from_base;
  imu_from_base.rotation.w = 1.0;
  geometry_msgs::Pose initial_base_pose;

  EXPECT_FALSE(OdometryFrameAdapter::calculateGravityAlignedInitialBasePose(
      acceleration_in_imu, imu_from_base, &initial_base_pose));
  acceleration_in_imu.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(OdometryFrameAdapter::calculateGravityAlignedInitialBasePose(
      acceleration_in_imu, imu_from_base, &initial_base_pose));
}

TEST(OdometryFrameAdapterTest, ReanchorsFastWorldToAStationaryBasePose) {
  geometry_msgs::Pose fast_world_from_imu;
  fast_world_from_imu.position.y = -3.0;
  fast_world_from_imu.orientation.w = 1.0;
  geometry_msgs::Transform imu_from_base;
  imu_from_base.translation.x = -0.2;
  imu_from_base.rotation.w = 1.0;
  geometry_msgs::Pose desired_odom_from_base;
  desired_odom_from_base.position.x = 2.0;
  desired_odom_from_base.position.y = 1.0;
  desired_odom_from_base.orientation.w = 1.0;

  const auto alignment =
      OdometryFrameAdapter::calculateAlignmentForBasePose(
          fast_world_from_imu, imu_from_base, desired_odom_from_base);
  const auto output = OdometryFrameAdapter::composeBasePose(
      fast_world_from_imu, alignment, imu_from_base);

  EXPECT_NEAR(2.0, output.position.x, 1e-12);
  EXPECT_NEAR(1.0, output.position.y, 1e-12);
  EXPECT_NEAR(0.0, output.position.z, 1e-12);
}

TEST(OdometryFrameAdapterTest, DetectsFixedStandAndStationaryImu) {
  const std::vector<std::string> joint_names = {
      "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
      "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
      "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
      "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};
  const std::vector<double> fixed_stand = {
      0.0, 0.9, -1.8, 0.0, 0.9, -1.8,
      0.0, 0.9, -1.8, 0.0, 0.9, -1.8};
  geometry_msgs::Vector3 angular_velocity;
  geometry_msgs::Vector3 acceleration;
  acceleration.z = 9.81;

  EXPECT_TRUE(OdometryFrameAdapter::jointsInFixedStand(
      joint_names, fixed_stand, 0.15));
  EXPECT_TRUE(OdometryFrameAdapter::imuIsStationary(
      angular_velocity, acceleration, 0.05, 9.81, 1.0));

  auto moving_stand = fixed_stand;
  moving_stand[1] = 0.4;
  angular_velocity.z = 0.2;
  EXPECT_FALSE(OdometryFrameAdapter::jointsInFixedStand(
      joint_names, moving_stand, 0.15));
  EXPECT_FALSE(OdometryFrameAdapter::imuIsStationary(
      angular_velocity, acceleration, 0.05, 9.81, 1.0));
}

TEST(OdometryFrameAdapterTest, DetectsLowJointVelocityInAnyStandPose) {
  const std::vector<double> stationary = {0.0, 0.01, -0.02};
  std::vector<double> moving = {0.0, 0.01, 0.35};

  EXPECT_TRUE(OdometryFrameAdapter::jointsAreStationary(stationary, 0.5));
  EXPECT_TRUE(OdometryFrameAdapter::jointsAreStationary(moving, 0.5));
  moving[2] = 0.8;
  EXPECT_FALSE(OdometryFrameAdapter::jointsAreStationary(moving, 0.5));
  EXPECT_FALSE(OdometryFrameAdapter::jointsAreStationary({}, 0.5));
}

TEST(StationaryPoseStabilizerTest, HoldsFirstStationaryPoseAgainstDrift) {
  StationaryPoseStabilizer stabilizer;
  geometry_msgs::Pose initial;
  initial.position.x = 1.0;
  initial.position.y = 2.0;
  initial.orientation.w = 1.0;
  geometry_msgs::Pose drifted = initial;
  drifted.position.x = 1.12;
  drifted.position.y = 1.95;

  const geometry_msgs::Pose held = stabilizer.update(initial, true);
  const geometry_msgs::Pose output = stabilizer.update(drifted, true);

  EXPECT_TRUE(stabilizer.locked());
  EXPECT_DOUBLE_EQ(initial.position.x, held.position.x);
  EXPECT_DOUBLE_EQ(initial.position.x, output.position.x);
  EXPECT_DOUBLE_EQ(initial.position.y, output.position.y);
}

TEST(StationaryPoseStabilizerTest, ReleasesImmediatelyWhenMotionStarts) {
  StationaryPoseStabilizer stabilizer;
  geometry_msgs::Pose stationary;
  stationary.orientation.w = 1.0;
  ASSERT_TRUE(stabilizer.update(stationary, true).orientation.w == 1.0);
  geometry_msgs::Pose moving = stationary;
  moving.position.x = 0.25;

  const geometry_msgs::Pose output = stabilizer.update(moving, false);

  EXPECT_FALSE(stabilizer.locked());
  EXPECT_DOUBLE_EQ(0.25, output.position.x);
}

TEST(StationaryPoseStabilizerTest, RelocksAtNewPoseAfterStopping) {
  StationaryPoseStabilizer stabilizer;
  geometry_msgs::Pose first;
  first.orientation.w = 1.0;
  stabilizer.update(first, true);
  geometry_msgs::Pose moving = first;
  moving.position.y = 3.0;
  stabilizer.update(moving, false);

  const geometry_msgs::Pose stopped = stabilizer.update(moving, true);

  EXPECT_TRUE(stabilizer.locked());
  EXPECT_DOUBLE_EQ(3.0, stopped.position.y);
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
