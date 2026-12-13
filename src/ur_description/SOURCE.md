# Vendored UR10e visual meshes

This package is a minimal subset of Universal Robots' open-source robot
description, retained so the demo is self-contained and works offline.

- Upstream: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description
- Branch: `humble`
- Revision: `b8de82c3158ee0054d13e33bf4419806996674a1`
- Upstream package version: `2.16.0`
- License: BSD-3-Clause (see `LICENSE`)

Only the five UR10e Collada visuals used by `bad_apple_ros/urdf/ur10e.urdf`
are included: `base`, `shoulder`, `upperarm`, `forearm`, and `wrist3`.
The original mesh files are unmodified.  Link-axis scaling and visual-frame
rotations are declared in the drawing robot's URDF, not in the meshes.
