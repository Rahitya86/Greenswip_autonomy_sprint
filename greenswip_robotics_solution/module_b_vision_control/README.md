# Module B: Perception-to-Control with Damping & Safety

## Overview

Tracks the green target object in `resources/sample_path.mp4` using OpenCV HSV segmentation + contour centroid estimation and publishes damped velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).

## Features Implemented

- **Target tracking & live display**: Morphological HSV filtering + largest-contour centroid calculation (`cx`, `image_width`), normalized error `[-1.0, 1.0]`, live `cv2.imshow()` / `cv2.waitKey(1)` HUD window (`show_display:=true` when `DISPLAY` is available; press `q` to quit), and `/vision_control/debug_image` (`sensor_msgs/msg/Image`).
- **Steering damping**: Hysteresis center deadband (`deadband_enter = 0.05`, `deadband_exit = 0.07` where `angular.z == 0.0`), proportional gain (`kp_angular = 1.2`), exponential smoothing (`smoothing_alpha = 0.35`), and saturation (`|angular.z| <= 0.8 rad/s`).
- **Speed modulation**: Forward speed (`max_linear_vel = 0.5 m/s`) scales down linearly during sharp turns down to `speed_min_factor = 0.25` (`0.125 m/s`).
- **Manual override (`/manual_override`, `std_msgs/msg/Bool`)**: `True` immediately stops the robot (`0.0, 0.0`) and prevents the frame loop from overwriting the stop until `False` is received.
- **0.5 s monotonic camera watchdog + EOF stop**: Independent 50 Hz timer (`0.02 s` period, `watchdog_timeout = 0.46 s`) using `time.monotonic()` in a `ReentrantCallbackGroup` (separated from the `MutuallyExclusiveCallbackGroup` frame timer under `MultiThreadedExecutor(num_threads=3)`) publishes zero velocity within `<= 0.50 s` if frames stall or at video EOF.

## Run Commands

```bash
source /opt/ros/humble/setup.bash
python3 greenswip_robotics_solution/module_b_vision_control/vision_control.py
```

Test manual override in another terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /cmd_vel
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

## Run Tests

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH=$PYTHONPATH:greenswip_robotics_solution/module_b_vision_control python3 -m unittest greenswip_robotics_solution/module_b_vision_control/test_vision_control.py -v
```
