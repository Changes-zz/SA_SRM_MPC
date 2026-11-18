# Experimental Gazebo lease-aware diff drive

`src/lease_diff_drive.cpp` is derived from `gazebo_ros_pkgs` 3.9.0 `gazebo_plugins/src/gazebo_ros_diff_drive.cpp` and `include/sa_srm_mpc_gazebo/lease_diff_drive.hpp` from its matching installed header. Original BSD 2-Clause copyright, disclaimer and redistribution notice are retained in both source files. Source: https://github.com/ros-simulation/gazebo_ros_pkgs/tree/3.9.0/gazebo_plugins

This is a separate simulation-only candidate; it does not modify the original URDF, Stage 1–5 code, or installed ROS plugins. The existing Gazebo drive has no command lease. The candidate must keep dry-run and the controller shadow lock enabled until independent execution-boundary fault tests pass. A zero wheel target is not proof of instantaneous physical stopping.

The internal `/sa_srm_mpc/leased_cmd` is one atomic `Float64MultiArray`:
`[session, epoch, goal, plan, sequence, state_stamp_ros, expiry_ros, v, omega, emitted_ros, published_steady]`.
All integer fields must be exactly representable as doubles. For a nonzero command,
expiry must equal the original state stamp plus 0.1 s; arrival must precede that
expiry and be less than 0.1 s after publication on the same host's monotonic
clock. There is no re-timestamping of a plan. Zero packets stop unconditionally.
The gate stops before the next configured maximum physics step would cross expiry;
the guarantee is conditional on Gazebo's physics update and configured step.
`/sa_srm_mpc/lease_events` is best effort; its `event_seq` detects missing
observations, so missing events must prevent a safety claim. Its ROS publication
is an observation of joint-target calls, not confirmation of physical stopping.
The current controller encoder is deliberately **zero-only** and the dry-run
launch hardcodes zero wheel targets. This is not yet a motion-ready integration.
