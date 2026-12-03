# Archive

`group_integration_handoff_2026-11-23/` is the group integration package from Nov 23, 2026, kept for reference only.

- Its ROS code (`oscar_preflight`) is superseded by `prototypes/red_tape/.../oscar_preflight` from `feature/nav2-navigation` (Nov 28). That version adds sensor-freshness gating and an exclusive serial port in `serial_bridge.py`.
- `firmware/oscar_autonomous.c` here is an **unvalidated candidate** that was never tested on hardware. The firmware that was verified on the robot is `firmware/src/oscar_autonomous.c` (see `HANDOFF.md`).
