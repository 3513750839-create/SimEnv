#include <gtest/gtest.h>

#include <competition_slam/mapping_keyframe_selector.h>

#include <geometry_msgs/Pose.h>

#include <cmath>

namespace competition_slam {
namespace {

geometry_msgs::Pose pose(const double x, const double y,
                         const double yaw_degrees) {
  geometry_msgs::Pose output;
  output.position.x = x;
  output.position.y = y;
  const double half_yaw = yaw_degrees * M_PI / 360.0;
  output.orientation.z = std::sin(half_yaw);
  output.orientation.w = std::cos(half_yaw);
  return output;
}

TEST(MappingKeyframeSelectorTest, AcceptsExactlyTwoBootstrapKeyframes) {
  MappingKeyframeSelector selector(2, 0.15, 3.0 * M_PI / 180.0, 0.5);

  EXPECT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_FALSE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_EQ(2, selector.acceptedKeyframeCount());
}

TEST(MappingKeyframeSelectorTest, UsesTranslationAndYawThresholds) {
  MappingKeyframeSelector selector(0, 0.15, 3.0 * M_PI / 180.0, 0.5);

  EXPECT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_FALSE(selector.shouldAccept(pose(0.149, 0.0, 0.0), 0.1));
  EXPECT_TRUE(selector.shouldAccept(pose(0.15, 0.0, 0.0), 0.1));
  EXPECT_FALSE(selector.shouldAccept(pose(0.15, 0.0, 2.9), 0.1));
  EXPECT_TRUE(selector.shouldAccept(pose(0.15, 0.0, 3.0), 0.1));
}

TEST(MappingKeyframeSelectorTest,
     RejectedFastRotationDoesNotAdvanceAcceptedPose) {
  MappingKeyframeSelector selector(0, 0.15, 3.0 * M_PI / 180.0, 0.5);

  EXPECT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_FALSE(selector.shouldAccept(pose(0.20, 0.0, 0.0), 0.51));
  EXPECT_TRUE(selector.shouldAccept(pose(0.20, 0.0, 0.0), 0.10));
  EXPECT_EQ(2, selector.acceptedKeyframeCount());
}

TEST(MappingKeyframeSelectorTest,
     CandidateCheckDoesNotAdvanceStateUntilCommitted) {
  MappingKeyframeSelector selector(2, 0.15, 3.0 * M_PI / 180.0, 0.5);

  EXPECT_TRUE(selector.isCandidate(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_TRUE(selector.isCandidate(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_EQ(0, selector.acceptedKeyframeCount());

  EXPECT_TRUE(selector.commitAccepted(pose(0.0, 0.0, 0.0)));
  EXPECT_EQ(1, selector.acceptedKeyframeCount());
}

TEST(MappingKeyframeSelectorTest,
     AllowsOnlySmallStableRefreshWithoutAdvancingMotionAnchor) {
  MappingKeyframeSelector selector(2, 0.15, 3.0 * M_PI / 180.0, 0.5);
  ASSERT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  ASSERT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));

  EXPECT_TRUE(selector.isStationaryRefreshCandidate(
      pose(0.04, 0.0, 0.5), 0.1));
  EXPECT_FALSE(selector.isStationaryRefreshCandidate(
      pose(0.08, 0.0, 0.5), 0.1));
  EXPECT_FALSE(selector.isStationaryRefreshCandidate(
      pose(0.04, 0.0, 0.5), 0.51));
  EXPECT_EQ(2, selector.acceptedKeyframeCount());
}

TEST(MappingKeyframeSelectorTest, ClearRestartsBootstrapSequence) {
  MappingKeyframeSelector selector(2, 0.15, 3.0 * M_PI / 180.0, 0.5);
  ASSERT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  ASSERT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));

  selector.clear();

  EXPECT_EQ(0, selector.acceptedKeyframeCount());
  EXPECT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
  EXPECT_TRUE(selector.shouldAccept(pose(0.0, 0.0, 0.0), 0.1));
}

TEST(MappingKeyframeSelectorTest, RejectsInvalidPoseAndAngularSpeed) {
  MappingKeyframeSelector selector(2, 0.15, 3.0 * M_PI / 180.0, 0.5);
  geometry_msgs::Pose invalid_pose;

  EXPECT_FALSE(selector.shouldAccept(invalid_pose, 0.1));
  EXPECT_FALSE(selector.shouldAccept(pose(0.0, 0.0, 0.0), NAN));
  EXPECT_EQ(0, selector.acceptedKeyframeCount());
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
