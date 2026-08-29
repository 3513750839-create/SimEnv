# Gazebo GUI Default Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `auto.sh` pass `gui:=true` to Gazebo when the `GUI` environment variable is unset.

**Architecture:** Preserve the existing environment-override pattern and change only its fallback value. Verify behavior through the real `auto.sh` to `roslaunch` process boundary, then retain `GUI=false` as an explicit headless override.

**Tech Stack:** Bash, ROS Noetic `roslaunch`, Gazebo Classic 11.

## Global Constraints

- Modify only `auto.sh` production behavior.
- Preserve `GUI=false ./auto.sh` as the headless fallback.
- Do not change rendering flags, controllers, sensors, or physics settings.
- Preserve all unrelated uncommitted edits already present in `auto.sh`.

---

### Task 1: Change and verify the GUI default

**Files:**
- Modify: `auto.sh:22-27`
- Test: real startup process arguments; no persistent test file.

**Interfaces:**
- Consumes: optional `GUI` environment variable.
- Produces: `gui:=true` or `gui:=false` argument passed to `multi_floor_gazeboSim.launch`.

- [ ] **Step 1: Run the failing default-behavior check**

Start a minimal simulation with `GUI` removed from the environment:

```bash
env -u GUI ENABLE_SENSOR_DATA=false START_BUILDING_CONTROL=0 \
  START_CONTROLLER=0 AUTO_UNPAUSE=0 ./auto.sh
```

From another shell, inspect the active launch process:

```bash
ps -eo args | grep 'multi_floor_gazeboSim.launch' | grep -v grep
```

Expected RED evidence before the change: process contains `gui:=false`, which
does not satisfy the requested `gui:=true` default. Stop the test process.

- [ ] **Step 2: Change the default and its comment**

Replace the existing WSL/headless-default comment with a native-Ubuntu default
description and change:

```bash
GUI="${GUI:-false}"
```

to:

```bash
GUI="${GUI:-true}"
```

- [ ] **Step 3: Run source checks**

```bash
bash -n auto.sh
git diff --check -- auto.sh
```

Expected: both commands exit zero.

- [ ] **Step 4: Verify the new default through the real startup boundary**

Repeat Step 1 with `GUI` unset and inspect the launch process. Expected GREEN
evidence: `gui:=true`. Stop the test process.

- [ ] **Step 5: Verify the explicit headless override**

Run:

```bash
GUI=false ENABLE_SENSOR_DATA=false START_BUILDING_CONTROL=0 \
  START_CONTROLLER=0 AUTO_UNPAUSE=0 ./auto.sh
```

Inspect the launch process and verify it contains `gui:=false`. Stop the test
process.

- [ ] **Step 6: Commit only the startup-script change**

```bash
git add auto.sh
git commit -m "fix: enable Gazebo GUI by default"
```
