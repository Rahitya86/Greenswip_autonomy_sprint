# GreenSwip Robotics Software Assignment

## 1. Project Overview

Completed ROS 2 Humble autonomy solution covering three core modules:

- **Module A (`module_a_localization`)**: Sensor fusion (`robot_localization` EKF), TF2 hierarchy repair, and before/after validation using `resources/mock_sensors.py`.
- **Module B (`module_b_vision_control`)**: Real-time OpenCV target tracking on `resources/sample_path.mp4` with hysteresis deadband, steering damping, curvature-based speed modulation, `/manual_override` latch, monotonic `< 0.5 s` camera watchdog, and EOF safety stop.
- **Module C (`module_c_navigation`)**: Ackermann Nav2 configuration (`RegulatedPurePursuitController`, `SmacPlannerHybrid` with `DUBIN` motion model and `1.2 m` min turning radius, `0.8 m × 0.6 m` rectangular footprint) and sequential 3-waypoint `BasicNavigator` mission commander with `/pause_nav` interruption.

## 2. System Requirements

- Ubuntu 22.04 LTS
- ROS 2 Humble Hawksbill (`/opt/ros/humble`)
- Python 3.10+
- RViz2 (`ros-humble-rviz2`)

## 3. Dependencies

ROS 2 Humble packages:

- `robot_localization`
- `tf2_ros`, `tf2_tools`
- `nav2_controller`, `nav2_planner`, `nav2_regulated_pure_pursuit_controller`, `nav2_smac_planner`, `nav2_simple_commander`, `nav2_msgs`
- `rviz2`

Python packages (see `requirements.txt`):

```bash
pip install -r greenswip_robotics_solution/requirements.txt
```

## 4. Repository Structure

```text
greenswip_robotics_solution/
├── module_a_localization/
│   ├── ekf_fixed.yaml
│   ├── launch/
│   │   └── localization.launch.py
│   ├── LOCALIZATION_RESULTS.md
│   ├── README.md
│   └── test_localization.py
├── module_b_vision_control/
│   ├── README.md
│   ├── requirements.txt
│   ├── test_vision_control.py
│   └── vision_control.py
├── module_c_navigation/
│   ├── nav2_commander_task.py
│   ├── nav2_params.yaml
│   ├── README.md
│   └── test_navigation.py
├── resources/
│   ├── greenswip_demo.rviz
│   ├── mock_nav2_server.py
│   ├── mock_sensors.py
│   ├── module_a_localization.rviz
│   └── sample_path.mp4
├── evidence/
│   └── screenshots/
│       ├── module_a_rviz.png
│       ├── module_a_tf_tree.png
│       ├── module_b_tracking.png
│       └── module_c_rviz.png
├── DEBUG_LOG.md
├── FINAL_VERIFICATION_REPORT.md
├── README.md
├── requirements.txt
└── .gitignore
```

## 5. Module A Setup and Execution

```bash
source /opt/ros/humble/setup.bash
ros2 launch greenswip_robotics_solution/module_a_localization/launch/localization.launch.py
```

See `module_a_localization/LOCALIZATION_RESULTS.md` for measured baseline vs. fixed results.

## 6. Module B Setup and Execution

```bash
source /opt/ros/humble/setup.bash
python3 greenswip_robotics_solution/module_b_vision_control/vision_control.py
```

To test manual override and observe `/cmd_vel` in a second terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /cmd_vel
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

## 7. Module C Setup and Execution

Terminal 1 (Mock Nav2 Server):

```bash
source /opt/ros/humble/setup.bash
python3 greenswip_robotics_solution/resources/mock_nav2_server.py --ros-args -p params_file:=greenswip_robotics_solution/module_c_navigation/nav2_params.yaml
```

Terminal 2 (3-Waypoint Mission Commander):

```bash
source /opt/ros/humble/setup.bash
python3 greenswip_robotics_solution/module_c_navigation/nav2_commander_task.py
```

Terminal 3 (Cancel active mission via `/pause_nav`):

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```

## 8. RViz2 Instructions

Two ready-to-use RViz2 configurations are provided (matching each module's fixed frame so TF2 never drops messages):

- **Module A (`odom` fixed frame)** — shows `TF` (`odom -> base_footprint -> base_link -> imu_link`), `/odometry/filtered`, and `/wheel/odom`:

```bash
source /opt/ros/humble/setup.bash
rviz2 -d greenswip_robotics_solution/resources/module_a_localization.rviz
```

- **Module C (`map` fixed frame)** — shows `/local_costmap/published_footprint` (rectangular `0.8 m × 0.6 m` polygon), `/nav2_visual_markers` (3 green spheres), `/simulated_nav_pose`, and `/vision_control/debug_image`:

```bash
source /opt/ros/humble/setup.bash
rviz2 -d greenswip_robotics_solution/resources/greenswip_demo.rviz
```

## 9. Topic and TF Verification

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo odom imu_link
ros2 run tf2_tools view_frames
```

## 10. Safety Behavior

- **Deadband & Saturation**: `vision_control.py` enforces exact `angular.z = 0.0` inside the center hysteresis deadband (`0.05`/`0.07`), saturates linear velocity at `0.5 m/s` and angular velocity at `0.8 rad/s`, and reduces forward speed on sharp turns.
- **Manual Override**: `/manual_override=True` immediately publishes `(0.0, 0.0)` and prevents the video loop from overwriting the stop until `False` is received.
- **0.5 s Monotonic Watchdog & EOF**: An independent 50 Hz timer (`MutuallyExclusiveCallbackGroup` separation prevents executor starvation) triggers zero velocity within `<= 0.50 s` (`0.4832 s` measured) if frames stall or at video EOF.
- **Navigation Pause**: `/pause_nav=True` triggers immediate `cancelTask()`, logs a warning, aborts subsequent waypoints, and never auto-restarts on `False`.

## 11. Testing Instructions

```bash
source /opt/ros/humble/setup.bash

# Module A (6 tests)
python3 -m unittest greenswip_robotics_solution/module_a_localization/test_localization.py -v

# Module B (11 tests)
PYTHONPATH=$PYTHONPATH:greenswip_robotics_solution/module_b_vision_control python3 -m unittest greenswip_robotics_solution/module_b_vision_control/test_vision_control.py -v

# Module C (9 tests, includes Nav2 controller_server & planner_server lifecycle configure)
PYTHONPATH=$PYTHONPATH:greenswip_robotics_solution/module_c_navigation python3 -m unittest greenswip_robotics_solution/module_c_navigation/test_navigation.py -v
```

## 12. Known Limitations

- `resources/mock_nav2_server.py` only implements `follow_waypoints` (not `navigate_to_pose`, `amcl`, or `bt_navigator` lifecycle nodes) and uses `rclpy.spin` with blocking `time.sleep(0.1)` inside `execute_callback`, which prevents `cancel_callback` from preempting waypoint 1 mid-loop.
- No closed-loop Gazebo/hardware simulator is included; `mock_sensors.py` publishes open-loop circular motion with uninitialized `odom.pose.orientation` and constant `imu.linear_acceleration.x = 0.02`.

## 13. Debug Log, Verification Report & Evidence

- [DEBUG_LOG.md](DEBUG_LOG.md)
- [FINAL_VERIFICATION_REPORT.md](FINAL_VERIFICATION_REPORT.md)
- [module_a_localization/LOCALIZATION_RESULTS.md](module_a_localization/LOCALIZATION_RESULTS.md)
- Visual verification screenshots:
  - Module A TF Tree: [evidence/screenshots/module_a_tf_tree.png](evidence/screenshots/module_a_tf_tree.png)
  - Module A RViz2 (`/odometry/filtered` & TF): [evidence/screenshots/module_a_rviz.png](evidence/screenshots/module_a_rviz.png)
  - Module B Vision Tracking HUD: [evidence/screenshots/module_b_tracking.png](evidence/screenshots/module_b_tracking.png)
  - Module C RViz2 (Ackermann footprint & waypoint markers): [evidence/screenshots/module_c_rviz.png](evidence/screenshots/module_c_rviz.png)

## 14. Video Demonstration Instructions (2–3 Minute Continuous Checklist)

- **0:00–0:40 — Module A**: Launch `localization.launch.py`, run `ros2 topic hz /odometry/filtered` (~30 Hz), `tf2_echo odom base_link`, and show TF tree + `/odometry/filtered` circle in RViz2 (`Fixed Frame: odom`).
- **0:40–1:35 — Module B**: Run `vision_control.py` and `ros2 topic echo /cmd_vel`, show left/right steering and speed reduction, publish `/manual_override` `true` (instant `0, 0`), publish `false` (resume), and wait for natural EOF (`0, 0`).
- **1:35–2:30 — Module C**: Launch `mock_nav2_server.py` with `nav2_params.yaml`, open RViz2 (`Fixed Frame: map`), run `nav2_commander_task.py` for 3-waypoint execution, then re-run and publish `/pause_nav` `true` during waypoint 1 to show immediate cancellation warning and mission abort.
