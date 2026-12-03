# Changes made for the group handoff and unresolved constraints

## Changes relative to the uploaded integration snapshot
1. Added `oscar_preflight/resource/oscar_preflight`. The source collector filtered out this extensionless ament resource file; `setup.py` requires it for `colcon` packaging.
2. Duplicated `config/nav2_rover.yaml` into `oscar_preflight/config/` so the ROS package can install and find its Nav2 parameters.
3. Corrected `rover_nav2.launch.py`: the Docker-only absolute default now resolves through `get_package_share_directory('oscar_preflight')`, and the Nav2 Python launch arguments use `True`/`False` capitalization, resolving the observed `name 'false' is not defined` issue.
4. Aligned MPPI controller and velocity smoother to the serial bridge's conservative 0.15 m/s forward and 0.4 rad/s yaw limits, with zero lateral motion. The stock Jazzy defaults requested velocities far beyond the bridge clamps; this was not solved by earlier edits that only handled DWB/RPP.
5. Corrected `collision_monitor.base_frame_id` from nonexistent `base_footprint` to `base_link` (the verified TF frame).
6. Updated `prepare_nav2.py` to preserve those safety-relevant edits if someone regenerates parameters; update is still **provisional** until physical calibration.
7. Replaced hard-coded workspace install behavior with `build_preflight.sh`, which refuses to overwrite an existing `oscar_preflight` directory; fixed the ROS `set -u` environment error by sourcing ROS without `set -u` in active scripts.
8. Kept the original Docker helper in `reference_only/`; it assumes `oscar-ros-lidar` and device names and should be reviewed rather than executed blindly.

## Remaining blockers
- Real Pico build tree not contained in snapshot. Candidate code is **uncompiled**, and existing working diagnostic firmware uses a different keystroke interface.
- No physical motor driver characterization or measured mecanum chassis geometry. Current Pico candidate maps target body velocity into open-loop duty estimates, not closed-loop wheel-speed feedback.
- Current Odometry uses two rear encoders and assumes vy=0. Accurate mecanum strafe cannot be inferred from these alone; avoid strafing until a fuller state estimator exists.
- Real Pi uses hardware-dependent serial path and Docker passthrough; needs verification, not guessing.
- Real map and `map→odom` must come from SLAM/localization; WSL uses fixed mock transform.
- Real LD19 LiDAR + IMX708 camera capture, load and YOLO checkpoint path must be validated separately. `cv2.VideoCapture` may not be the camera path used on the Pi; do not assume compatibility.
- The simulated map was empty and LiDAR scan was `inf` ranges, so obstacle avoidance on physical obstacles is unproven.
- No demonstrated successful `NavigateToPose` end-to-end action or closed-loop physical movement yet.
- The Nav2 docking server is another `/cmd_vel` publisher. Ensure only the intended motion controller owns hardware commands during validation.

## Notes on original code provenance
Source files come from user-supplied OSCAR WSL snapshot. Some files were modified expressly for packaging and safer integration. The team's original `rover_navigation` source was **not copied or overwritten**; integration must be done by the group through a separate branch/PR.
