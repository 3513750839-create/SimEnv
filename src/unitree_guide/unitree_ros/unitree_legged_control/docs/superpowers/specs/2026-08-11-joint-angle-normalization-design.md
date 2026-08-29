# Joint Angle Normalization Design

## Problem

Gazebo can expose a limited revolute joint through `gazebo_ros_control` using
an angle that is physically equivalent to the URDF angle but differs by an
integer multiple of `2*pi`. In the observed A1 failure, Gazebo reported the
calf pose as `-2.6965` radians while the effort joint handle reported
`3.5866` radians. The controller directly subtracts the raw joint-handle
position from the `-1.8` radian stand target, so it commands maximum torque in
the wrong direction and holds every calf against its lower limit.

## Scope

The change is limited to the `unitree_legged_control` package. It applies to
all URDF joints of type `REVOLUTE` that have finite lower and upper limits.
Prismatic and continuous joints retain their existing behavior.

## Design

Add a pure helper to `unitree_joint_control_tool` that maps a raw revolute
joint position to the equivalent angle inside a supplied finite interval.
The helper adds or subtracts whole turns when doing so produces a value inside
the interval. Because Gazebo may exceed a hard joint limit by a few microradians
while resolving contact, a wrapped value no more than `1e-4` radians outside
the interval is clamped to the corresponding limit. If no equivalent value is
inside that tolerance, the helper leaves the input unchanged so the existing
controller and effort limits remain the fallback behavior.

`UnitreeJointController` will normalize the joint-handle position in both
`starting()` and `update()` before using it for velocity estimation, torque
calculation, or state publication. Command targets continue to be clamped by
the existing URDF position-limit logic.

## Tests

Add a package-local gtest target covering:

- `3.5866` radians mapping to the `-2.69653369433` A1 calf lower limit;
- an already valid position remaining unchanged;
- an equivalent angle below a positive finite interval being moved up by one
  turn;
- a value with no equivalent representation in the interval remaining
  unchanged.

The regression test must fail before the helper is implemented and pass after
the minimal production change. The package will then be rebuilt, followed by
an integration run that verifies the calf state approaches `-1.8` radians,
calf effort no longer remains saturated at `-33.5 N*m`, and the body rises
from the prone height.

## Compatibility and Failure Handling

The normalization runs only for limited revolute joints and performs no heap
allocation, logging, or ROS calls in the real-time update loop. Non-finite
positions or limits are returned unchanged. Existing torque, velocity, and
command limit enforcement is preserved.
