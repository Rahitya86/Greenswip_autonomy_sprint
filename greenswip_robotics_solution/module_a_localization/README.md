# Module A: Localization, TF Tree & Sensor Fusion

## Overview

Fixes the `robot_localization` EKF configuration and TF tree for the provided sensor publisher (`resources/mock_sensors.py`) under ROS 2 Humble.

## Files

- `ekf_fixed.yaml`: Corrected `ekf_filter_node` configuration.
- `launch/localization.launch.py`: Launches `resources/mock_sensors.py`, static TF `base_link -> imu_link`, and `robot_localization/ekf_node` (`ekf_filter_node`).
- `test_localization.py`: Automated parameter checks and live ROS 2 TF/EKF verification suite.
- `LOCALIZATION_RESULTS.md`: Measured baseline vs. fixed results.

## TF Hierarchy

```text
odom ──(ekf_filter_node)──▶ base_footprint ──(mock_sensors.py, z=0.15)──▶ base_link ──(static_tf, z=0.05)──▶ imu_link
```

## Run Commands

```bash
source /opt/ros/humble/setup.bash
ros2 launch greenswip_robotics_solution/module_a_localization/launch/localization.launch.py
```

Verify outputs in a second terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo odom imu_link
ros2 run tf2_tools view_frames
```

## Run Tests

```bash
source /opt/ros/humble/setup.bash
python3 -m unittest greenswip_robotics_solution/module_a_localization/test_localization.py -v
```
