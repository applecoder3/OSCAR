# Acceptance and safety gates

| Gate | Acceptance evidence | Current standing |
|---|---|---|
| WSL packaging | Python source compiles, unit tests pass | Verified in generated handoff (see TEST_RESULTS) |
| WSL UART simulator | OSCAR_V1 heartbeat and ENC; ARM+VEL received at virtual Pico | Observed in prior WSL session |
| WSL Nav2 bringup | planner/controller/BT lifecycle active | Confirmed in snapshot |
| WSL map/scan | One map + scan publisher, populated costmaps | Confirmed in prior session/snapshot |
| WSL path planner | compute_path_to_pose returns `SUCCEEDED` for 1 m | Confirmed from user console output, separate from snapshot |
| WSL closed-loop navigation | NavigateToPose drives virtual odometry to target, returns success | **NOT DONE** |
| Pi ROS package build | colcon build in group's actual Docker/ROS setup | **NOT DONE** |
| Physical UART + firmware match | HELLO/ENC seen with outputs disabled | **NOT DONE** |
| Physical motion calibration | Sign, tick units, direction, acceleration, yaw | **NOT DONE** |
| Physical collision avoidance | Real scan/TF with obstacle stop + e-stop | **NOT DONE** |
| Physical outlet approach | Camera inference, alignment, range and safe standoff | **NOT DONE** |

## Go/no-go conditions before motor power
Must have physical, independently accessible e-stop/motor cutoff, validated wiring and limits, known-good power supply, wheels off ground, no synthetic topics, and ONE physical velocity owner. Candidate firmware starts with `OSCAR_ENABLE_MOTOR_OUTPUT=0`; use explicit change/approval only after verifying full build and UART behavior. Never bypass a sensor guard just to make a demo move.
