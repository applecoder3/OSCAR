# OSCAR Autonomous Navigation and Red Tape Detection

## Implemented Features

- ROS 2 Jazzy navigation using Nav2
- Autonomous frontier exploration
- LD19 LiDAR integration
- LiDAR scan normalization
- SLAM Toolbox occupancy mapping
- Rear-wheel encoder odometry
- Raspberry Pi to Pico UART communication
- Motor watchdog and hardware safety checks
- Navigation timeout recovery
- Stationary camera inspection
- Red tape detection and map localization
- Automated hardware startup
- Experimental map and detection results

## Hardware

- Raspberry Pi 5
- Raspberry Pi Pico RP2040
- LD19 LiDAR
- Raspberry Pi Camera
- Motor controllers and wheel encoders

## Startup on the Raspberry Pi

bash ~/OSCAR_red_tape_deploy/start_oscar.sh --run

The deployment depends on the existing ROS 2 Jazzy Docker
environment and installed ROS workspace on the Raspberry Pi.

## Current Validation

- Autonomous navigation demonstrated
- Navigation timeout recovery demonstrated
- LiDAR scan normalization verified
- Single red tape target detected and localized
- Occupancy map generated

## Remaining Limitations

- Mapping and localization accuracy require calibration.
- Collision avoidance requires further physical validation.
- Complete room coverage has not been established.
- Intermittent motor or power-related stopping remains unresolved.
