#include <gtest/gtest.h>

#include <competition_slam/imu_angular_speed_window.h>

#include <geometry_msgs/Vector3.h>

#include <cmath>

namespace competition_slam {
namespace {

geometry_msgs::Vector3 angularVelocity(const double x, const double y,
                                       const double z) {
  geometry_msgs::Vector3 output;
  output.x = x;
  output.y = y;
  output.z = z;
  return output;
}

TEST(ImuAngularSpeedWindowTest, ComputesRmsInsideSimulationTimeWindow) {
  ImuAngularSpeedWindow window(2.0, 0.05);
  EXPECT_EQ(ImuSampleResult::kAccepted,
            window.addSample(ros::Time(9, 800000000),
                             angularVelocity(0.0, 0.0, 1.0)));
  EXPECT_EQ(ImuSampleResult::kAccepted,
            window.addSample(ros::Time(9, 900000000),
                             angularVelocity(0.0, 2.0, 0.0)));
  EXPECT_EQ(ImuSampleResult::kAccepted,
            window.addSample(ros::Time(10, 0),
                             angularVelocity(3.0, 0.0, 0.0)));

  double rms = 0.0;
  ASSERT_TRUE(window.calculateRms(ros::Time(10, 0), 0.2, &rms));
  EXPECT_NEAR(std::sqrt((1.0 + 4.0 + 9.0) / 3.0), rms, 1e-12);
}

TEST(ImuAngularSpeedWindowTest, RejectsAWindowWhoseLatestSampleIsStale) {
  ImuAngularSpeedWindow window(2.0, 0.05);
  ASSERT_EQ(ImuSampleResult::kAccepted,
            window.addSample(ros::Time(10, 0),
                             angularVelocity(0.0, 0.0, 0.1)));

  double rms = 0.0;
  EXPECT_FALSE(
      window.calculateRms(ros::Time(10, 60000000), 0.2, &rms));
}

TEST(ImuAngularSpeedWindowTest, ClearsOldEpochWhenSimulationTimeRollsBack) {
  ImuAngularSpeedWindow window(2.0, 0.05);
  ASSERT_EQ(ImuSampleResult::kAccepted,
            window.addSample(ros::Time(20, 0),
                             angularVelocity(0.0, 0.0, 1.0)));
  EXPECT_EQ(ImuSampleResult::kTimeRollback,
            window.addSample(ros::Time(5, 0),
                             angularVelocity(0.0, 0.0, 0.2)));

  double rms = 0.0;
  ASSERT_TRUE(window.calculateRms(ros::Time(5, 0), 0.2, &rms));
  EXPECT_NEAR(0.2, rms, 1e-12);
  EXPECT_EQ(1U, window.sampleCount());
}

TEST(ImuAngularSpeedWindowTest, RejectsInvalidSamplesAndArguments) {
  ImuAngularSpeedWindow window(2.0, 0.05);
  EXPECT_EQ(ImuSampleResult::kInvalid,
            window.addSample(ros::Time(),
                             angularVelocity(NAN, 0.0, 0.0)));
  double rms = 0.0;
  EXPECT_FALSE(window.calculateRms(ros::Time(1, 0), 0.0, &rms));
}

}  // namespace
}  // namespace competition_slam

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
