# Fixed Floor Height Filter Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the global 2D occupancy map classify only Livox points whose `map.z - floor_z` satisfies `0.10 < relative_z <= 0.50`, with `floor_z=0.0`.

**Architecture:** Extract the height-band predicate into a small testable C++ unit used by `global_height_filter_map_node`. Remove all robot-body and nearest-floor estimation state. Both mapping launch files provide the same fixed parameters.

**Tech Stack:** ROS Noetic, C++14, catkin, GoogleTest, Python unittest for launch XML.

## Global Constraints

- Modify only `competition_slam` files.
- Use ROS simulation time and transform Livox points into `map`.
- Do not add runtime floor switching.
- Do not use Git.

---

### Task 1: Test and implement the fixed height predicate

**Files:**
- Create: `src/competition_slam/include/competition_slam/fixed_floor_height_filter.h`
- Create: `src/competition_slam/src/fixed_floor_height_filter.cpp`
- Create: `src/competition_slam/test/fixed_floor_height_filter_test.cpp`
- Modify: `src/competition_slam/CMakeLists.txt`

**Interfaces:**
- Produces: `bool isFixedFloorObstacleHeight(double point_z, double floor_z, double minimum_relative_height, double maximum_relative_height)`.

- [ ] Write tests proving 0.10 is excluded, values above 0.10 through 0.50 are included, and values above 0.50 or near another floor are excluded.
- [ ] Run the test target and observe failure because the interface is missing.
- [ ] Implement the finite-value and strict/inclusive boundary predicate.
- [ ] Build and run the test target until it passes.

### Task 2: Replace dynamic ground estimation in the map node

**Files:**
- Modify: `src/competition_slam/include/competition_slam/global_height_filter_map.h`
- Modify: `src/competition_slam/src/global_height_filter_map.cpp`
- Modify: `src/competition_slam/launch/mapping.launch`
- Modify: `src/competition_slam/launch/truth_mapping.launch`
- Modify: `src/competition_slam/test/mapping_launch_test.py`

**Interfaces:**
- Consumes: `isFixedFloorObstacleHeight(...)` from Task 1.
- Produces: ROS parameter `floor_z` and `/competition_slam/global_height_map` in frame `map`.

- [ ] Change launch tests to require `floor_z=0.0`, minimum `0.10`, maximum `0.50`, and forbid dynamic-ground parameters.
- [ ] Run the launch test and observe the expected failure against current `0.60` and dynamic parameters.
- [ ] Delete dynamic-ground and nearest-floor code, read `floor_z`, and call the tested predicate.
- [ ] Update both launch files to the fixed parameters.
- [ ] Run launch and unit tests until they pass.

### Task 3: Verify integration

**Files:**
- Verify only; no additional production changes expected.

- [ ] Build `competition_slam` with `catkin_make --pkg competition_slam -j2`.
- [ ] Run all Python and C++ package tests.
- [ ] Parse launch XML and RViz YAML.
- [ ] If the simulation is active, restart only the height-filter node and verify its ROS parameters and published frame.
