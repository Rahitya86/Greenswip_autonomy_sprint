# Debug Log — GreenSwip Robotics Software Assignment

## 1. AI Tools & Workflow

- **AI Assistant**: Antigravity (senior robotics coding agent) operating directly inside the Ubuntu 22.04 / ROS 2 Humble workspace with terminal command execution, file inspection, and automated test verification.
- **Initial Prompts**:
  1. End-to-end engineering assessment prompt specifying Module A (`robot_localization` EKF + TF2), Module B (OpenCV tracking + damping + `/manual_override` + 0.5 s watchdog + EOF stop), Module C (Nav2 Ackermann RPP + Smac Hybrid-A* + rectangular footprint + `BasicNavigator` + `/pause_nav`), `DEBUG_LOG.md`, `README.md`, and live ROS 2 verification.
  2. Follow-up after `mock_nav2_server.py` was populated (`"i have added the missing file data"`) and final QA verification prompt requiring live runtime validation of all safety/watchdog/EOF/cancellation paths and `FINAL_VERIFICATION_REPORT.md`.

---

## 2. Starter Code & Baseline Problems Isolated

### Module A (`mock_sensors.py` + initial `ekf_buggy.yaml` baseline)
- **Diagnostic Commands**:
  - `ros2 run robot_localization ekf_node --ros-args --params-file ekf_buggy.yaml -p debug:=true -p debug_out_file:=/tmp/ekf_debug.txt`
  - `ros2 topic hz /odometry/filtered`
  - `ros2 run tf2_ros tf2_echo odom base_link` and `tf2_echo odom imu_link`
  - `ros2 run tf2_tools view_frames`
- **Root Causes Isolated**:
  1. `sensor_timeout: 0.01` (10 ms) vs 20 Hz (50 ms) sensor rate -> EKF debug log emitted `Sensor timeout! ... delta is 0.043424805`.
  2. Missing static TF for `imu_link` -> EKF debug log emitted `Could not transform measurement into base_footprint. Ignoring...` for both `imu0_twist` and `imu0_acceleration` (100% of IMU data dropped); `tf2_echo odom imu_link` failed with `Invalid frame ID "imu_link"`.
  3. `mock_sensors.py` moves `(x, y)` on a 2 m circle (`vx=0.4`, `vyaw=0.2`) while leaving `odom.pose.pose.orientation` at `[0, 0, 0, 0]`, and `ekf_buggy.yaml` fused absolute `x, y, yaw`. This pinned `/odometry/filtered` yaw at `0.0216–0.0320 rad` (`~1.67°`) instead of `0.2 * t`.
  4. `mock_sensors.py` left `odom.twist.covariance` and `imu.linear_acceleration_covariance` at zero and published constant `linear_acceleration.x = 0.02`. EKF emitted `WARNING: measurement had very small error covariance for index 6/7/11`.
- **Fixes Implemented**:
  - Created `module_a_localization/ekf_fixed.yaml`: `sensor_timeout: 0.2`, `transform_timeout: 0.1`, velocity-only `odom0_config` (`vx, vy, vyaw`), yaw-rate-only `imu0_config` (`vyaw`), explicit 15×15 `process_noise_covariance` and `initial_estimate_covariance`.
  - Created `module_a_localization/launch/localization.launch.py`: launches `mock_sensors.py`, static TF `base_link -> imu_link` (`z=0.05`), and `ekf_node` (`ekf_filter_node`).

### Module B (initial `Vision_control_starter.py` + `sample_path.mp4`)
- **Starter Defects**: Computed `cx - (w // 2)` and discarded it, published zero `Twist()`, lacked center deadband, damping, speed modulation, `/manual_override`, 0.5 s watchdog, and EOF zero-velocity stop.
- **Fixes Implemented**: HSV green-cube segmentation (`detect_green_target`), `DampedSteeringController` (hysteresis deadband `0.05`/`0.07`, proportional gain `1.2`, EMA smoothing `0.35`, speed modulation down to `0.25 * 0.5 m/s`), `/manual_override` latch, monotonic watchdog, and EOF stop.

---

## 3. Real Technical Mistakes Encountered & Corrected During Development

1. **YAML 1.1 `1e-9` Parsed as String (`ekf_fixed.yaml`)**:
   - *Mistake*: Initial `ekf_fixed.yaml` wrote `initial_estimate_covariance` entries as `1e-9` without a decimal point.
   - *Isolation*: `test_localization.py` failed with `TypeError: '>' not supported between instances of 'str' and 'float'` because PyYAML (`yaml.safe_load`, YAML 1.1) parses `1e-9` as `'1e-9'`.
   - *Fix*: Replaced with `1.0e-9`.

2. **`ROS_DOMAIN_ID` Asymmetry in Live Integration Test (`test_localization.py`)**:
   - *Mistake*: Called `rclpy.init()` on domain `0` before launching `ros2 launch` with `ROS_DOMAIN_ID=91`, resulting in 0 received messages.
   - *Fix*: Set `os.environ['ROS_DOMAIN_ID'] = '91'` before `rclpy.init()`.

3. **`ReentrantCallbackGroup` Executor Thread-Pool Starvation (`vision_control.py`)**:
   - *Mistake*: Placed `frame_timer` (30 Hz), `watchdog_timer`, and `override_sub` in a single `ReentrantCallbackGroup` with `MultiThreadedExecutor(num_threads=2)`.
   - *Why Incorrect & How Isolated*: When tested with a live wall-clock stalling capture (`time.sleep(1.2)`), `frame_timer` re-entered `process_frame()` every 33 ms and occupied all executor threads, preventing `watchdog_callback()` from running during the stall (`AssertionError: Expected zero-velocity watchdog command after stall`).
   - *Fix*: Moved `frame_timer` to its own `MutuallyExclusiveCallbackGroup` (at most 1 thread) and placed `watchdog_timer` + `override_sub` in a separate `ReentrantCallbackGroup` with `MultiThreadedExecutor(num_threads=3)`.

4. **Watchdog Timer Jitter Exceeding 0.50 s (`vision_control.py`)**:
   - *Mistake*: `watchdog_timeout = 0.50 s` with `0.05 s` timer resulted in a measured wall-clock stop latency of `0.5507 s` (`> 0.50 s` limit).
   - *Fix*: Tuned `watchdog_timeout = 0.46 s` and `watchdog_timer` period to `0.02 s` (50 Hz). Re-test measured `0.4832 s <= 0.50 s`.

5. **OpenCV Qt5 `cv2.imshow()` Cross-Thread Stall (`vision_control.py`)**:
   - *Mistake*: Initial live display integration called `cv2.imshow()` and `cv2.waitKey(1)` directly inside `process_frame()` on a `MultiThreadedExecutor` worker thread.
   - *Why Incorrect & How Isolated*: On Ubuntu/Qt5, initializing and running HighGUI calls off the Python main thread stalled `process_frame()` for `~0.48 s` per frame, triggering `Camera watchdog triggered: no new frame for 0.475s (>= 0.46s)` immediately on startup.
   - *Fix*: Decoupled rendering via `self._latest_display_frame`, ran `executor.spin()` in a background daemon thread, and ran the `cv2.imshow()` / `cv2.waitKey(15)` loop on the Python main thread (supporting both `show_display` and `display_video` parameters, plus `/vision_control/debug_image`). Re-testing with `-p display_video:=true` on `DISPLAY=:1` achieved `29.994 Hz` `/cmd_vel` output with zero false watchdog triggers.

6. **ROS 2 Humble `SmacPlannerHybrid` Plugin Name & Motion Model String (`nav2_params.yaml`)**:
   - *Mistake*: Initial `nav2_params.yaml` used `nav2_smac_planner::SmacPlannerHybrid` and `motion_model_for_search: "DUBINS"` (common in newer Nav2 docs/Jazzy).
   - *Why Incorrect & How Isolated*: Running `ros2 lifecycle set /planner_server configure` failed with:
     - `FATAL: ... class nav2_smac_planner::SmacPlannerHybrid ... does not exist. Declared types are ... nav2_smac_planner/SmacPlannerHybrid`
     - `WARN: Unable to get MotionModel search type. Given 'DUBINS', valid options are MOORE, VON_NEUMANN, DUBIN, REEDS_SHEPP, STATE_LATTICE.`
   - *Fix*: Updated to `nav2_smac_planner/SmacPlannerHybrid` and `"DUBIN"`. `ros2 lifecycle set /planner_server configure` then succeeded (`Transitioning successful`).

7. **Mock Server Action Interface & Single-Threaded Cancellation (`mock_nav2_server.py`)**:
   - *Observation*: Initially `mock_nav2_server.py` was empty (0 bytes); after it was populated, inspection showed it exposes `follow_waypoints` (`nav2_msgs/action/FollowWaypoints`) rather than `navigate_to_pose` or lifecycle services (`amcl`/`bt_navigator`), and runs `rclpy.spin(node)` (`SingleThreadedExecutor`) with blocking `time.sleep(0.1)` inside `execute_callback`.
   - *Isolation & Fix*: Live cancellation testing showed `cancelTask()` cannot preempt the active waypoint inside `mock_nav2_server.py` until its 2.5 s loop ends (`TaskResult.SUCCEEDED` returned for waypoint 1). `nav2_commander_task.py` sends waypoints sequentially one-by-one, detects `/pause_nav=True` immediately, calls `cancelTask()`, logs a warning, and aborts before waypoints 2 or 3. Against a multi-threaded action server in `test_navigation.py`, `TaskResult.CANCELED` is confirmed in `~22 ms`.

---

## 4. Before vs. After Summary & Remaining Limitations

- **Module A**: Baseline dropped 100% of IMU data, hit 10 ms sensor timeouts, and pinned yaw at `~0.029 rad`; fixed stack runs at `29.998 Hz`, resolves `odom -> base_footprint -> base_link -> imu_link`, tracks `+0.2000 rad/s` yaw smoothly, and logs zero timeouts/TF errors.
- **Module B**: All 11 unit tests pass (`0.403 s`); live ROS 2 runtime verified tracking + `cv2.imshow()` display (`29.994 Hz`), deadband (`angular.z == 0.0`), turn speed reduction, `/manual_override` stop/resume, `0.4832 s` wall-clock watchdog, and natural 30 fps EOF zero-Twist stop.
- **Module C**: All 9 tests pass (`10.556 s`), including `controller_server` and `planner_server` lifecycle `configure`.
- **Remaining Limitations**:
  - `resources/mock_nav2_server.py` (untouched per assignment rules) blocks `cancel_callback` during `time.sleep(0.1)` and lacks Nav2 lifecycle nodes (`amcl`, `bt_navigator`) and costmap/TF simulation.
  - Visual verification screenshots were captured in `evidence/screenshots/` (`module_a_tf_tree.png`, `module_a_rviz.png`, `module_b_tracking.png`, `module_c_rviz.png`), and `rviz2 -d resources/greenswip_demo.rviz` was verified to launch cleanly on `DISPLAY=:1`; live physical robot / Gazebo closed-loop execution is not included in this mock-sensor/mock-server environment.
