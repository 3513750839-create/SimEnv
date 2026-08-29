# RL Command Buffer Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove the RL-to-control command race by publishing complete 12-joint command snapshots through a mutex-protected pending buffer.

**Architecture:** `State_RL::infer_thread_callback()` computes targets locally and atomically publishes a full pending snapshot under a short mutex. `State_RL::run()` consumes the latest snapshot at the control-loop boundary and is the only RL-state code that writes `_lowCmd->motorCmd`. The existing 500 Hz FSM sender then sees a complete command on the following cycle.

**Tech Stack:** C++11, `std::array`, `std::mutex`, Catkin/CMake, GoogleTest where available.

## Global Constraints

- Do not modify sensor, Gazebo, startup, or unrelated building-generator files.
- Do not hold the mutex during Torch inference or ROS I/O.
- Preserve the existing 12-joint order, `reindex` mapping, Kp=80, and Kd=1.
- Preserve existing thread stop and join behavior.

### Task 1: Add a failing command-buffer test

**Files:**
- Create: `src/unitree_guide/unitree_guide/unitree_guide/test/rl_command_buffer_test.cpp`
- Modify: `src/unitree_guide/unitree_guide/unitree_guide/CMakeLists.txt` only if the package already exposes a unit-test target; otherwise compile the helper test manually during verification.

**Interfaces:**
- Test a small production-independent `CommandSnapshotBuffer` interface with `publish(const std::array<float, 12>&)` and `consume(std::array<float, 12>&)`.

- [ ] **Step 1: Write the failing test**

  Define two complete patterns (all zeros and all ones), publish them repeatedly from a writer, consume them from a reader, and assert every consumed snapshot equals one complete pattern. Require the buffer type from a new header so the test fails before implementation.

- [ ] **Step 2: Run the test to verify it fails**

  Run the focused compiler/test command. Expected result: compilation fails because the new buffer interface does not exist.

### Task 2: Implement the command snapshot buffer

**Files:**
- Create: `src/unitree_guide/unitree_guide/unitree_guide/include/FSM/CommandSnapshotBuffer.h`
- Modify: `src/unitree_guide/unitree_guide/unitree_guide/include/FSM/State_RL_test.h`
- Modify: `src/unitree_guide/unitree_guide/unitree_guide/src/FSM/State_RL_test.cpp`

**Interfaces:**
- `CommandSnapshotBuffer::publish(const std::array<float, 12>&)` copies one complete pending target under a mutex.
- `CommandSnapshotBuffer::consume(std::array<float, 12>&)` copies the latest target under the same mutex and returns whether a target has been published.

- [ ] **Step 1: Add the minimal buffer implementation**

  Use `std::array<float, 12>`, `std::mutex`, and a `bool has_value_`; keep critical sections limited to array copies.

- [ ] **Step 2: Change RL inference to publish locally computed targets**

  Build all 12 target positions in a local array, then call `publish()`. Remove direct writes to `_lowCmd->motorCmd` from `infer_thread_callback()`.

- [ ] **Step 3: Consume at the control-cycle boundary**

  Implement `State_RL::run()` to consume one snapshot and copy all 12 q/Kp/Kd fields into `_lowCmd->motorCmd`. Leave commands unchanged if no inference result exists yet.

- [ ] **Step 4: Run the focused test and compile the target**

  Expected result: the snapshot test passes and the `unitree_guide` target compiles without race-related API errors.

### Task 3: Verify integration and inspect the race removal

**Files:**
- No new production files.

- [ ] **Step 1: Confirm no direct inference-thread command writes remain**

  Run `rg -n '_lowCmd->motorCmd' src/unitree_guide/unitree_guide/unitree_guide/src/FSM/State_RL_test.cpp` and verify writes occur only in `State_RL::run()` or initialization paths, never inside `infer_thread_callback()`.

- [ ] **Step 2: Run the focused Catkin test/build**

  Source ROS and the workspace, then build only the affected target/test. Record any unrelated workspace failures separately.

- [ ] **Step 3: Review the final diff**

  Run `git diff --check` and inspect only the intended source/header/test changes; do not stage existing build, log, or sensor modifications.

