# Greenswip Autonomy Sprint

ROS 2 Humble robotics software solution for the GreenSwip Robotics assignment, covering sensor fusion localization, vision-based target tracking with safety controls, and Nav2 Ackermann navigation.

## Repository Layout

- [`greenswip_robotics_solution/`](greenswip_robotics_solution/README.md) — Complete solution, setup/run instructions, and test suites:
  - **Module A — Localization & TF2**: [`greenswip_robotics_solution/module_a_localization/`](greenswip_robotics_solution/module_a_localization/README.md)
  - **Module B — Vision Control & Safety**: [`greenswip_robotics_solution/module_b_vision_control/`](greenswip_robotics_solution/module_b_vision_control/README.md)
  - **Module C — Nav2 Ackermann Navigation**: [`greenswip_robotics_solution/module_c_navigation/`](greenswip_robotics_solution/module_c_navigation/README.md)
  - **Resources**: [`greenswip_robotics_solution/resources/`](greenswip_robotics_solution/resources/) (mock sensors, mock Nav2 server, sample video, RViz2 configs)
  - **Evidence**: [`greenswip_robotics_solution/evidence/screenshots/`](greenswip_robotics_solution/evidence/screenshots/) (RViz2, TF tree, and tracking captures)

## Documentation & Reports

- Full Setup, Execution & Testing Guide: [greenswip_robotics_solution/README.md](greenswip_robotics_solution/README.md)
- Verification Results: [greenswip_robotics_solution/FINAL_VERIFICATION_REPORT.md](greenswip_robotics_solution/FINAL_VERIFICATION_REPORT.md)
- Engineering Debug Log: [greenswip_robotics_solution/DEBUG_LOG.md](greenswip_robotics_solution/DEBUG_LOG.md)

## Quick Start (ROS 2 Humble)

```bash
pip install -r greenswip_robotics_solution/requirements.txt
source /opt/ros/humble/setup.bash

# Run automated unit tests
python3 -m unittest greenswip_robotics_solution/module_a_localization/test_localization.py -v
PYTHONPATH=$PYTHONPATH:greenswip_robotics_solution/module_b_vision_control python3 -m unittest greenswip_robotics_solution/module_b_vision_control/test_vision_control.py -v
PYTHONPATH=$PYTHONPATH:greenswip_robotics_solution/module_c_navigation python3 -m unittest greenswip_robotics_solution/module_c_navigation/test_navigation.py -v
```
