# AMR Code

This repository contains the code for Group 9's 26F AMR code.

## Final Project

The system is a gesture-directed mobile robot with the ability to map the environment, record user-defined waypoints, and then autonomously navigate between locations. The robot completes these functions in two main stages: setup and autonomous traversal. 

During the initial setup stage, an operator teleoperates the robot via a joystick controller to desired destinations within the environment. At each target location, the onboard vision system recognizes a designated hand gesture to log the robot's current pose as a waypoint. Once the environment is mapped and all waypoints are set, the system transitions to fully autonomous operation. In this stage, the user can use the same hand gestures to command the robot to navigate autonomously to the corresponding saved waypoint without requiring manual teleoperation.

### Run Instructions

All code is contained in the amr_final_project package. To run the code, use the provided launch.py file.

```sh
ros2 launch amr_final_project launch.py
```

Alternatively, all individual components can be run separately:

```sh
ros2 launch amr_final_project <component_launch_file>
```
The different component launch files are:
* nav.launch.py: Navigation
* py_gesture.launch.py: Gesture detection
* slam.launch.py: Simultaneous localization and mapping
* state_machine.launch.py: State machine

## Labs

All labs are contained in the py_amr_ttb package and can be run with the corresponding launch file:

```sh
ros2 launch py_amr_ttb py_<>.launch.py
```

