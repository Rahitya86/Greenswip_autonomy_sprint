# Module A: Localization, TF Tree & Sensor Fusion Results

## 1. Baseline Diagnosis (`mock_sensors.py` + `ekf_buggy.yaml`)

All baseline measurements were captured directly on Ubuntu 22.04 / ROS 2 Humble using `ros2 run robot_localization ekf_node --ros-args --params-file ekf_buggy.yaml` together with `mock_sensors.py`.

### Discovered Bugs & Root Causes

1. **Aggressive `sensor_timeout: 0.01` (10 ms)**:
   - `mock_sensors.py` publishes `/wheel/odom` and `/imu/data` at 20 Hz (50 ms period), while `ekf_buggy.yaml` sets `sensor_timeout: 0.01`.
   - Observed in EKF debug output: `Sensor timeout! Last measurement time was ..., current time is ..., delta is 0.043424805...`.
2. **Missing static TF for `imu_link`**:
   - `mock_sensors.py` publishes `/imu/data` with `header.frame_id = 'imu_link'`, and only broadcasts static TF `base_footprint -> base_link` (`z = 0.15`).
   - Observed in EKF debug output: `Could not transform measurement into base_footprint. Ignoring...` (`Did *not* enqueue measurement for imu0_twist_twist` and `imu0_acceleration_acceleration`). 100% of IMU data was silently dropped.
   - Observed in `tf2_echo odom imu_link`: `Invalid frame ID "imu_link" passed to canTransform argument source_frame - frame does not exist`.
3. **Invalid `/wheel/odom` orientation + absolute pose fusion conflict**:
   - `mock_sensors.py` moves `(x, y)` on a 2.0 m radius circle (`vx = 0.4 m/s`, `vyaw = 0.2 rad/s`), but never sets `odom.pose.pose.orientation` (left at `[0, 0, 0, 0]`).
   - Because `ekf_buggy.yaml` sets `odom0_config` pose `x=true, y=true, yaw=true`, the EKF repeatedly fuses `yaw = 0 rad` with `cov = 0.02`, pinning `/odometry/filtered` yaw near `0.022–0.032 rad` (~`1.67°`) instead of tracking the true circular heading `yaw(t) = 0.2 * t`.
4. **Zero covariance on `odom.twist` and bogus constant `imu.linear_acceleration.x`**:
   - `mock_sensors.py` leaves `odom.twist.covariance` and `imu.linear_acceleration_covariance` as all zeros.
   - Observed in EKF debug output: `WARNING: measurement had very small error covariance for index 6/7/11. Adding some noise to maintain filter stability.`
   - `ekf_buggy.yaml` also enabled `imu0` `ax` (index 12 = `true`) even though `mock_sensors.py` publishes a constant `linear_acceleration.x = 0.02` with zero covariance.
5. **Missing explicit `process_noise_covariance`, `initial_estimate_covariance`, and `transform_timeout`**:
   - Relying on implicit defaults rather than documented filter parameters.

---

## 2. Before vs. After Comparison

| Measurement | Before Fix (`ekf_buggy.yaml`) | After Fix (`ekf_fixed.yaml` + `localization.launch.py`) |
|---|---|---|
| Exact terminal / EKF debug warning | EKF debug log: `Sensor timeout! ... delta is 0.043424805` & `Could not transform measurement into base_footprint. Ignoring...` (100% of IMU dropped); `tf2_echo odom imu_link`: `Invalid frame ID "imu_link" ... frame does not exist` | `Could not transform` count: `0`; `Sensor timeout` count: `0`; `imu0_twist` & `odom0_twist` enqueued (`74` each in 4 s run); `/diagnostics`: `The robot_localization state estimation node appears to be functioning properly.` |
| `/odometry/filtered` rate | `30.000 Hz` (min `0.031s`, max `0.036s`, std dev `0.00028s`) | `29.998 Hz` (min `0.033s`, max `0.034s`, std dev `0.00013s`) |
| TF lookup | `odom -> base_link` resolved (`z=0.150`), but yaw stuck at `0.029 rad` (`1.67°`); `odom -> imu_link` **FAILED** (`Invalid frame ID "imu_link"`) | `odom -> base_footprint -> base_link -> imu_link` all resolve cleanly (`odom -> base_link` `z=0.150`, `odom -> imu_link` `z=0.200`, zero duplicate TF publishers) |
| Position stability | Fought between circular `(x,y)` and pinned `yaw ≈ 0.02 rad` (`x=1.721->1.141`, `y=3.161->3.703` while heading stayed `~1.67°`) | Smooth circular trajectory of radius `2.0 m` (`(-1.860, 2.721)` -> `(-1.609, 0.819)` over 5 s, zero position jumps) |
| Yaw stability | **Broken**: yaw pinned at `0.0216–0.0320 rad` (`~1.2°–1.8°`) despite `vyaw = 0.2 rad/s` | **Fixed**: smooth linear yaw progression at exact `+0.2000 rad/s` (`-1.9367 -> -1.7367 -> -1.5367 -> -1.3367 -> -1.1367 -> -0.9367 rad` at 1 s intervals) |
