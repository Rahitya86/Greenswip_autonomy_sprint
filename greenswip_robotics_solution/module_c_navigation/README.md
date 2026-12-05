# Module C: Nav2 Ackermann Configuration & Interruption

## Overview

Configures ROS 2 Humble Nav2 for an Ackermann vehicle (`0.8 m` length × `0.6 m` width, `1.2 m` minimum turning radius) and implements a sequential 3-waypoint `BasicNavigator` mission commander with `/pause_nav` interruption.

## Ackermann Configuration (`nav2_params.yaml`)

- **Local Controller (`controller_server`)**: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
  - `desired_linear_vel: 0.5`, `lookahead_dist: 0.8`, `min_lookahead_dist: 0.6`, `max_lookahead_dist: 1.8`, `lookahead_time: 1.5`
  - `use_rotate_to_heading: false` and `allow_reversing: false` (Ackermann chassis cannot rotate in place)
  - `regulated_linear_scaling_min_radius: 1.2`, `use_regulated_linear_velocity_scaling: true`, `use_collision_detection: true`
  - Acceleration / deceleration limits configured via `velocity_smoother` (`max_velocity: [0.5, 0.0, 0.8]`, `max_accel: [0.8, 0.0, 1.2]`, `max_decel: [-1.0, 0.0, -1.5]`)
- **Global Planner (`planner_server`)**: `nav2_smac_planner/SmacPlannerHybrid` (Humble pluginlib name)
  - `motion_model_for_search: "DUBIN"` (Humble enum name), `minimum_turning_radius: 1.2`, `angle_quantization_bins: 72`, `allow_unknown: false`
- **Rectangular Footprint (`local_costmap` & `global_costmap`)**:
  - `footprint: "[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]"` (`footprint_padding: 0.0`, no `robot_radius`)
  - `inflation_radius: 0.65` (> inscribed `0.30 m`, > circumscribed `0.50 m`)

## Mock Server Inspection (`resources/mock_nav2_server.py`)

Inspected `resources/mock_nav2_server.py`:

- **Action server**: `follow_waypoints` (`nav2_msgs/action/FollowWaypoints`) with `FollowWaypoints.Goal.poses` in `'map'` frame.
- **Publishers**: `/local_costmap/published_footprint` (`PolygonStamped`), `/nav2_visual_markers` (`MarkerArray`), `/simulated_nav_pose` (`PoseStamped`).
- **Discrepancies with full Nav2 / `BasicNavigator`**:
  1. `mock_nav2_server.py` does **not** implement `navigate_to_pose` (`goToPose`), `amcl`, or `bt_navigator` lifecycle services (`waitUntilNav2Active()` would block indefinitely). `nav2_commander_task.py` therefore auto-detects `follow_waypoints` vs `navigate_to_pose` and uses `BasicNavigator.followWaypoints([goal])` sequentially per waypoint.
  2. `mock_nav2_server.py` runs `rclpy.spin(node)` (`SingleThreadedExecutor`) with blocking `time.sleep(0.1)` inside `execute_callback` (2.5 s per waypoint). While `execute_callback` sleeps, `cancel_callback` cannot preempt the active single-waypoint loop until that 2.5 s loop finishes, so `mock_nav2_server.py` returns `TaskResult.SUCCEEDED` for the active waypoint even after `cancelTask()`. `nav2_commander_task.py` still detects `/pause_nav=True` immediately, calls `cancelTask()`, logs the warning, and aborts without sending waypoints 2 or 3. Against a multi-threaded action server, `TaskResult.CANCELED` is confirmed immediately.

## Run Commands

Terminal 1 (Mock Nav2 Server):

```bash
source /opt/ros/humble/setup.bash
python3 greenswip_robotics_solution/resources/mock_nav2_server.py --ros-args -p params_file:=greenswip_robotics_solution/module_c_navigation/nav2_params.yaml
```

Terminal 2 (Mission Commander):

```bash
source /opt/ros/humble/setup.bash
python3 greenswip_robotics_solution/module_c_navigation/nav2_commander_task.py
```

Terminal 3 (Optional Pause Interrupt):

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: false}"
```

## Run Tests

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH=$PYTHONPATH:greenswip_robotics_solution/module_c_navigation python3 -m unittest greenswip_robotics_solution/module_c_navigation/test_navigation.py -v
```
