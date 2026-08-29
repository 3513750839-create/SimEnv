#include <gtest/gtest.h>

#include <limits>

#include <plan_manage/speed_planning_utils.h>

namespace scan_planner
{
  TEST(SpeedPlanningUtilsTest, AcceptsConfiguredScaleRange)
  {
    EXPECT_TRUE(validInitialTimeScale(1.0));
    EXPECT_TRUE(validInitialTimeScale(1.05));
    EXPECT_TRUE(validInitialTimeScale(2.0));
  }

  TEST(SpeedPlanningUtilsTest, RejectsInvalidScale)
  {
    EXPECT_FALSE(validInitialTimeScale(0.99));
    EXPECT_FALSE(validInitialTimeScale(2.01));
    EXPECT_FALSE(validInitialTimeScale(
        std::numeric_limits<double>::infinity()));
    EXPECT_FALSE(validInitialTimeScale(
        std::numeric_limits<double>::quiet_NaN()));
  }

  TEST(SpeedPlanningUtilsTest, ComputesExpectedNominalInterval)
  {
    EXPECT_DOUBLE_EQ(0.20, initialTrajectoryInterval(0.12, 0.60, 1.0));
    EXPECT_DOUBLE_EQ(0.24, initialTrajectoryInterval(0.12, 0.60, 1.2));
  }
} // namespace scan_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
