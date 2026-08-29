# SCAN-Planner vendor source

This directory contains the five planner packages imported from
`wuyi2121/SCAN-Planner` (Apache-2.0).  SimEnv deliberately does not import or
launch the upstream Go2 description, gait publisher, kinematic simulator or
sensor simulator.

The A1-specific ROS interfaces live in `competition_navigation`:

- synchronized world-frame cloud and Livox sensor pose;
- `map` to `odom` global-path conversion;
- SCAN-only `/cmd_vel` safety relay.

SCAN runs as an independent local planner and receives the D* Lite global
reference path through the SimEnv adapter.
