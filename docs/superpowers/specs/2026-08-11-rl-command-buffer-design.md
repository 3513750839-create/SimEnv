# RL Command Publication Design

## Goal

Prevent the RL inference thread and the 500 Hz control loop from concurrently
accessing `_lowCmd->motorCmd`, so each control cycle publishes a complete,
consistent 12-joint target.

## Current failure mode

`State_RL::infer_thread_callback()` computes policy output in a 50 Hz thread and
writes the twelve `_lowCmd->motorCmd[i]` records one at a time. `FSM::run()`
simultaneously sends that same command object from the main control thread. A
timing preemption between joints can therefore publish a mixed command made of
old and new targets. Sensor load makes this race more likely.

## Chosen design

Use a mutex-protected pending command buffer owned by `State_RL`:

1. The inference thread computes all targets in a local `std::array<float, 12>`.
2. It takes a short mutex and copies the complete array into the pending buffer.
3. `State_RL::run()` takes the same mutex once per control cycle and copies the
   complete pending array into `_lowCmd->motorCmd`, including Kp/Kd.
4. The inference thread never writes `_lowCmd` directly. The control loop sends
   the command on its next cycle, after the copy has completed.

This keeps LibTorch inference outside the critical section and guarantees that
the command visible to the sender is always a complete snapshot.

## Safety and lifecycle

- Initialize the pending buffer to the nominal default pose and mark it invalid
  until the first inference result is ready.
- `run()` publishes only when a valid pending command exists; otherwise it keeps
  the existing command unchanged.
- Existing thread stop/join behavior remains unchanged.

## Verification

- Add a small C++ unit test for the buffer snapshot operation. Repeatedly publish
  two distinct 12-joint patterns from one thread while reading from another and
  assert every read is exactly one complete pattern, never a mixture.
- Build the `unitree_guide` target and run the focused test.
- Confirm the source diff contains no direct inference-thread writes to
  `_lowCmd->motorCmd`.

