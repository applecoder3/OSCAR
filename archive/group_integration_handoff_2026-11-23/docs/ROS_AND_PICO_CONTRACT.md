# ROS and UART interface contract (prototype)

## Verified WSL data flow

```text
NavigateToPose / FollowPath
   -> /cmd_vel_nav (geometry_msgs/Twist)
   -> velocity_smoother
   -> /cmd_vel_smoothed (geometry_msgs/Twist)
   -> collision_monitor
   -> /cmd_vel (geometry_msgs/Twist)
   -> oscar_serial_bridge
   -> UART 115200, newline-delimited ASCII OSCAR_V1
   -> Pico [simulated so far]
   -> ENC left right -> /pico/telemetry_raw (std_msgs/String)
   -> rear_odometry -> /odom + TF odom->base_link
```

`/scan` (LaserScan), `/map` (OccupancyGrid), TF (`map→odom` source + `odom→base_link` + `base_link→laser`) feed Nav2 and the bridge's freshness guard. `map→odom` must come from **real** SLAM or localization on the actual rover, not `start_virtual_tf.sh`.

## UART wire format

**Host → Pico**, one line terminated by `\n`:
- `ARM` — arm only after explicit ROS `/pico/arm` true and `HELLO OSCAR_V1` handshake.
- `VEL +0.0500 +0.0000 +0.0000` — vx [m/s], vy [m/s], wz [rad/s]. Current bridge forces vy=0.
- `DISARM` — disable motion and motor output.
- `STOP` — stop. Current host typically sends `DISARM` on leaving drive-ready state.

**Pico → host**:
- `HELLO OSCAR_V1` — heartbeat, expected at least every 1.5 s.
- `ENC <rear_left_count> <rear_right_count>` — signed cumulative ticks. Expected approx. 10 Hz; must match calibrated sign convention.
- Optional `OK ...` / `ERR ...` responses; host currently ignores these except for parsing HELLO/ENC.

**Physical pin mapping is NOT established from the snapshot.** Candidate firmware comments cite UART0 GP0 TX / GP1 RX at 115200 and Ethan's `oscar_hw.h`, which MUST be checked against the actual board revision/wiring. Serial logic levels must be electrically compatible with the Pi (do not connect 5 V directly to 3.3 V GPIO). Shared ground is required.

## Safety guards present in Python bridge
- Serial access is disabled by default (`enable_hardware=False`).
- No auto-arm from received `/cmd_vel`; explicit `/pico/arm` Bool is required.
- Expected HELLO firmware heartbeat; stale firmware, scan, odometry, or commands prevent drive authorization.
- Clamps |vx| to 0.15 m/s and |wz| to 0.4 rad/s; vy=0.
- `/pico/estop true` latches an e-stop for the ROS process lifetime; do not treat as hardwired e-stop.
- Candidate Pico watchdog `CMD_TIMEOUT_MS=250`, motor output disabled by default; **not physically verified**.

## Critical integration caveats
- Existing team `rover_navigation.cmd_vel_uart` is a separate loopback demo (`serial_port='loop://'`, physical port rejected). Do not run as second physical bridge.
- Only two rear encoder signals are present. Restricted odometry assumes vy=0, with effective track width provisionally 0.40 m, wheel diameter 0.08 m and 2464 ticks/rev. None are guaranteed calibrated for actual mecanum dynamics.
- Group Nav2 must use the same frame IDs and message types; current archived config has two `/cmd_vel` publishers (collision monitor and docking server), so no docking actions or extra command sources should run during drive validation.
- Need confirm ultrasonic/bumper e-stop strategy separately; ROS scan freshness alone is not a hardware fail-safe.
