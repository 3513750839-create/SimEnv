# Gazebo GUI Default Design

## Goal

Make the project startup script launch the Gazebo client by default on native
Ubuntu, while preserving an explicit headless override.

## Design

Change only the `GUI` default in `auto.sh` from `false` to `true`. Environment
variable precedence remains unchanged:

- `./auto.sh` passes `gui:=true` to the competition launch file;
- `GUI=false ./auto.sh` passes `gui:=false` and remains available for machines
  without a usable OpenGL display.

Update the nearby comment so it describes the new default and the headless
fallback accurately. Do not change rendering flags, controller sequencing,
sensor defaults, or Gazebo physics settings.

## Verification

Before the change, start with `GUI` unset and verify the launched `roslaunch`
process contains `gui:=false`. After the change, repeat and verify it contains
`gui:=true`. Run `bash -n auto.sh` and `git diff --check -- auto.sh` as final
source checks.
