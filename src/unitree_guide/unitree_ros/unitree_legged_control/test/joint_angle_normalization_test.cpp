#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "unitree_joint_control_tool.h"

TEST(JointAngleNormalization, MapsWrappedCalfAngleIntoUrdfLimits)
{
    const double raw = 3.586643934249878;
    const double lower = -2.69653369433;
    const double upper = -0.916297857297;

    EXPECT_DOUBLE_EQ(lower,
                     normalizePositionToLimits(raw, lower, upper));
}

TEST(JointAngleNormalization, PreservesPositionAlreadyInsideLimits)
{
    EXPECT_DOUBLE_EQ(-1.8,
                     normalizePositionToLimits(-1.8, -2.7, -0.9));
}

TEST(JointAngleNormalization, AddsOneTurnWhenEquivalentAngleIsInsideLimits)
{
    EXPECT_NEAR(0.5,
                normalizePositionToLimits(-5.783185307179586, 0.2, 1.0),
                1e-12);
}

TEST(JointAngleNormalization, PreservesValueWithoutEquivalentInsideLimits)
{
    EXPECT_DOUBLE_EQ(1.5,
                     normalizePositionToLimits(1.5, -0.2, 0.2));
}

TEST(JointAngleNormalization, PreservesNonFiniteInputOrLimits)
{
    const double infinity = std::numeric_limits<double>::infinity();

    EXPECT_EQ(infinity,
              normalizePositionToLimits(infinity, -1.0, 1.0));
    EXPECT_DOUBLE_EQ(0.5,
                     normalizePositionToLimits(0.5, -infinity, 1.0));
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
