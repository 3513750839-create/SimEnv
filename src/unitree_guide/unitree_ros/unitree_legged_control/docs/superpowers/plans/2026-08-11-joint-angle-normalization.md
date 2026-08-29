# Joint Angle Normalization Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prevent equivalent `2*pi` joint-angle representations from producing incorrect velocity and torque commands in the Unitree Gazebo joint controller.

**Architecture:** Add one allocation-free pure normalization helper to the existing controller utility module. Call it at both joint-position ingestion points for limited revolute joints, leaving command clamping and all non-revolute behavior unchanged.

**Tech Stack:** ROS Noetic, catkin, C++11-compatible C++, GoogleTest, Gazebo Classic 11.

## Global Constraints

- Limit source changes to `unitree_legged_control`.
- Normalize only URDF joints of type `REVOLUTE` with finite lower and upper limits.
- Do not alter prismatic or continuous joint behavior.
- Perform no allocation, logging, or ROS calls in the real-time update path.
- Preserve existing command, velocity, and effort limit enforcement.

---

### Task 1: Add the angle-normalization regression tests and helper

**Files:**
- Create: `src/unitree_guide/unitree_ros/unitree_legged_control/test/joint_angle_normalization_test.cpp`
- Modify: `src/unitree_guide/unitree_ros/unitree_legged_control/CMakeLists.txt`
- Modify: `src/unitree_guide/unitree_ros/unitree_legged_control/include/unitree_joint_control_tool.h`
- Modify: `src/unitree_guide/unitree_ros/unitree_legged_control/src/unitree_joint_control_tool.cpp`

**Interfaces:**
- Consumes: finite raw joint position and URDF lower/upper limits as `double` values.
- Produces: `double normalizePositionToLimits(double position, double lower_limit, double upper_limit)`.

- [ ] **Step 1: Register a package-local gtest and write the failing regression cases**

Add this test target inside `if(CATKIN_ENABLE_TESTING)`:

```cmake
catkin_add_gtest(joint_angle_normalization_test
    test/joint_angle_normalization_test.cpp
    src/unitree_joint_control_tool.cpp
)
if(TARGET joint_angle_normalization_test)
    target_link_libraries(joint_angle_normalization_test ${catkin_LIBRARIES})
endif()
```

The test file must call the wished-for public helper directly:

```cpp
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
    EXPECT_DOUBLE_EQ(-1.8, normalizePositionToLimits(-1.8, -2.7, -0.9));
}

TEST(JointAngleNormalization, AddsOneTurnWhenEquivalentAngleIsInsideLimits)
{
    EXPECT_NEAR(0.5,
                normalizePositionToLimits(0.5 - 6.28318530717958647692,
                                          0.2, 1.0),
                1e-12);
}

TEST(JointAngleNormalization, PreservesValueWithoutEquivalentInsideLimits)
{
    EXPECT_DOUBLE_EQ(1.5, normalizePositionToLimits(1.5, -0.2, 0.2));
}

TEST(JointAngleNormalization, PreservesNonFiniteInputOrLimits)
{
    const double infinity = std::numeric_limits<double>::infinity();
    EXPECT_EQ(infinity, normalizePositionToLimits(infinity, -1.0, 1.0));
    EXPECT_DOUBLE_EQ(0.5, normalizePositionToLimits(0.5, -infinity, 1.0));
}
```

- [ ] **Step 2: Run the test target and verify RED**

Run:

```bash
source /opt/ros/noetic/setup.bash
source /home/robot/SimEnv/devel/setup.bash
catkin_make run_tests_unitree_legged_control
```

Expected: compilation fails because `normalizePositionToLimits` is not declared.

- [ ] **Step 3: Declare and minimally implement the pure helper**

Declare in the utility header:

```cpp
double normalizePositionToLimits(double position,
                                 double lower_limit,
                                 double upper_limit);
```

Implement with a `6.28318530717958647692` turn constant and a `1e-4` radian limit tolerance. Return unchanged for non-finite inputs, non-finite limits, reversed limits, already valid values, or when the nearest whole-turn equivalent remains outside the interval by more than the tolerance. For values above the interval, subtract `ceil((position - upper_limit) / two_pi)` turns; for values below it, add `ceil((lower_limit - position) / two_pi)` turns. Clamp a candidate within the tolerance to the corresponding lower or upper limit.

- [ ] **Step 4: Run the focused tests and verify GREEN**

Run:

```bash
catkin_make run_tests_unitree_legged_control
catkin_test_results /home/robot/SimEnv/build/test_results/unitree_legged_control
```

Expected: five tests pass with zero failures.

- [ ] **Step 5: Commit the tested helper**

```bash
git add src/unitree_guide/unitree_ros/unitree_legged_control/CMakeLists.txt \
        src/unitree_guide/unitree_ros/unitree_legged_control/include/unitree_joint_control_tool.h \
        src/unitree_guide/unitree_ros/unitree_legged_control/src/unitree_joint_control_tool.cpp \
        src/unitree_guide/unitree_ros/unitree_legged_control/test/joint_angle_normalization_test.cpp
git commit -m "fix: normalize wrapped Gazebo joint angles"
```

### Task 2: Apply normalization at the controller boundary

**Files:**
- Modify: `src/unitree_guide/unitree_ros/unitree_legged_control/include/joint_controller.h`
- Modify: `src/unitree_guide/unitree_ros/unitree_legged_control/src/joint_controller.cpp`
- Test: `src/unitree_guide/unitree_ros/unitree_legged_control/test/joint_angle_normalization_test.cpp`

**Interfaces:**
- Consumes: `normalizePositionToLimits(double, double, double)` from Task 1 and the controller's `joint_urdf` metadata.
- Produces: private `double normalizeJointPosition(double position) const` used by `starting()` and `update()`.

- [ ] **Step 1: Add a controller-boundary normalization method**

Declare the private method in `UnitreeJointController`:

```cpp
double normalizeJointPosition(double position) const;
```

Implement it to call `normalizePositionToLimits` only when `joint_urdf` is non-null, its type is `urdf::Joint::REVOLUTE`, and its `limits` pointer is non-null. Return the input for every other joint.

- [ ] **Step 2: Normalize both initial and per-cycle joint positions**

Change `starting()` to initialize its state from:

```cpp
double init_pos = normalizeJointPosition(joint.getPosition());
```

Change `update()` to assign:

```cpp
currentPos = normalizeJointPosition(joint.getPosition());
```

before calling `computeVel` and `computeTorque`. The normalized value must also remain the value published through `lastState.q`.

- [ ] **Step 3: Build the controller and run all package tests**

Run:

```bash
catkin_make unitree_legged_control
catkin_make run_tests_unitree_legged_control
catkin_test_results /home/robot/SimEnv/build/test_results/unitree_legged_control
```

Expected: controller library builds and all package tests pass.

- [ ] **Step 4: Commit controller integration**

```bash
git add src/unitree_guide/unitree_ros/unitree_legged_control/include/joint_controller.h \
        src/unitree_guide/unitree_ros/unitree_legged_control/src/joint_controller.cpp
git commit -m "fix: normalize limited revolute joint feedback"
```

### Task 3: Verify the fix in Gazebo

**Files:**
- Inspect only: `logs/competition_gazebo.log`
- Inspect only: ROS controller state and Gazebo model state services/topics.

**Interfaces:**
- Consumes: rebuilt `devel/lib/libunitree_legged_control.so` and the existing `auto.sh` startup path.
- Produces: runtime evidence that the fixed-stand transition is physically executed.

- [ ] **Step 1: Restart a controlled simulation with nonessential sensors disabled**

Run `auto.sh` in a PTY with:

```bash
GUI=false ENABLE_SENSOR_DATA=false START_BUILDING_CONTROL=0 \
CONTROLLER_FOREGROUND=1 ./auto.sh
```

Wait for joint feedback readiness and physics unpause, then send keyboard key `2` through that same PTY.

- [ ] **Step 2: Verify the state transition and joint behavior**

Confirm the controller terminal prints `Switched from passive to fixed stand`. Then sample:

```bash
rostopic echo -n 1 /a1_gazebo/FL_calf_controller/state
rosservice call /gazebo/get_model_state \
  "{model_name: 'a1_gazebo', relative_entity_name: 'world'}"
```

Expected after the 3.5-second stand ramp:

- calf `q` is near `-1.8` radians rather than `+3.5866`;
- calf `tauEst` is not persistently fixed at `-33.5 N*m`;
- model body `z` is materially above the prone value of approximately `0.12 m`.

- [ ] **Step 3: Run final source checks**

```bash
git diff --check -- src/unitree_guide/unitree_ros/unitree_legged_control
git status --short -- src/unitree_guide/unitree_ros/unitree_legged_control
```

Expected: no whitespace errors and only the intended committed files in the package.
