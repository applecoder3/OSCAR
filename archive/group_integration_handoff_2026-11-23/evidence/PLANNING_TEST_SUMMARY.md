# Path-planning test — WSL

The separate user-provided console trace (not included in the collection snapshot) shows the real `ComputePathToPose` action accepted a target at map coordinate (1.0, 0.0), generated poses from approximately (0,0) to (1,0), and ended with `Goal finished with status: SUCCEEDED` and `error_code: 0`. Planning duration was approximately 0.020 s.

**This proves path computation only; it does NOT prove that `/navigate_to_pose` moved the simulated or physical rover.**
