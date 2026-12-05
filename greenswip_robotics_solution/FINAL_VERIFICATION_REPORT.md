# Final Verification Report — GreenSwip Robotics Software Assignment

All tests below were executed after the final code/configuration edits on Ubuntu 22.04 / ROS 2 Humble.

| Requirement | Test performed | Actual result | Status |
|---|---|---|---|
| EKF startup | Runtime test (`ros2 launch localization.launch.py`) | `ekf_filter_node` started cleanly; 0 warnings/errors in launch log; `0` sensor timeouts and `0` transform drops in `debug_out_file` | PASS |
| EKF publishing rate | `ros2 topic hz /odometry/filtered` | Measured `29.998 Hz` (min `0.032 s`, max `0.034 s`, std dev `0.00034 s`); baseline was `30.000 Hz` | PASS |
| TF transforms | `tf2_echo odom base_link`, `odom imu_link`, `view_frames` | `odom -> base_footprint -> base_link (z=0.150)` -> `imu_link (z=0.200)` all resolved; single broadcaster per frame ([module_a_tf_tree.png](evidence/screenshots/module_a_tf_tree.png), [module_a_rviz.png](evidence/screenshots/module_a_rviz.png)) | PASS |
| Position stability | Runtime observation (`test_localization.py` + live probe) | Smooth 2.0 m circle (`(-1.860, 2.721)` -> `(-1.609, 0.819)` over 5 s); step delta `< 0.1 m`; zero jumps | PASS |
| Yaw stability | Runtime observation (`tf2_echo` + live probe) | Smooth `+0.2000 rad/s` progression (`1.925 -> 2.125 rad` in 1.0 s; baseline was pinned at `0.022–0.032 rad`) | PASS |
| Vision tracking | Live video (`vision_control.py` + `sample_path.mp4` @ 30 fps + `display_video:=true`) | Detected green cube in all 450/450 frames; live `cv2.imshow()` HUD window + `/vision_control/debug_image` verified at `29.994 Hz` with zero false watchdogs; left/right steering signed `+`/`-` ([module_b_tracking.png](evidence/screenshots/module_b_tracking.png)) | PASS |
| Center deadband | Unit + live 30 fps runtime test | Exact `angular.z == 0.0` verified when target is within deadband (`<= 0.05` normalized error) | PASS |
| Turn speed reduction | Unit + live 30 fps runtime test | Forward `linear.x` reduced during sharp turns (`0.194 m/s < 0.5 m/s` max; min `0.125 m/s` at saturation) | PASS |
| Manual override | ROS topic test (`/manual_override` `true` / `false`) | `True` forced `/cmd_vel` to `{(0.0, 0.0)}` immediately; `False` resumed 238 autonomous commands | PASS |
| 0.5-second watchdog | Timed wall-clock ROS 2 stall test (`StallingCapture`) | Watchdog triggered at `0.478 s >= 0.46 s`; first zero `Twist` arrived `0.4832 s` (`<= 0.50 s`) after last valid frame | PASS |
| Video EOF | Live natural 30 fps `sample_path.mp4` run (16.5 s) | Logged `Video EOF reached` at ~15.0 s; all 73 post-EOF `/cmd_vel` messages were `(0.0, 0.0)` | PASS |
| Three-waypoint mission | Action test (`mock_nav2_server.py` + `test_navigation.py`) | Sequential 3 waypoints in `'map'` frame completed (`All 3 waypoints completed successfully!`) | PASS |
| Navigation cancellation | Pause test (`/pause_nav=True`) | `test_navigation.py` (multi-threaded server) confirmed `TaskResult.CANCELED` (`canceled_goals=1`) in ~22 ms; against `mock_nav2_server.py`, pause aborted mission before waypoints 2 & 3 (`mock_nav2_server` single-threaded `time.sleep` returned `SUCCEEDED` for wp1 only) | PASS (with documented mock limitation) |
| Rectangular footprint | `controller_server` lifecycle + `mock_nav2_server.py` + RViz2 visual capture | `ros2 param get /local_costmap/local_costmap footprint` returned `[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]`; `/local_costmap/published_footprint` polygon (`0.800 m × 0.600 m`) and green waypoint marker verified visually in RViz2 ([module_c_rviz.png](evidence/screenshots/module_c_rviz.png)) | PASS |
| Planner configuration | `planner_server` lifecycle `configure` | `nav2_smac_planner/SmacPlannerHybrid` configured cleanly: `DUBIN`, `minimum_turning_radius=1.2`, `allow_unknown=False` | PASS |
