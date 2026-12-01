# UAV-UGV Tracking Challenge

## Overview
ROS 2 and PX4-based UAV tracker for a cooperative UAV-UGV mission.

## Requirements
Ubuntu 22.04, ROS 2 Humble, PX4, px4_msgs, Python 3, colcon and Gazebo.

## Components
- tracker.py: Main UAV tracking node
- ugv_tracker.py: UGV pose handling
- state_machine.py: Mission state management
- pose_validator.py: Pose validation
- csv_logger.py: Distance logging
- tracker.launch.py: ROS 2 launch file

## Build
Source /opt/ros/humble/setup.bash, navigate to ros2_ws and run colcon build --packages-select uav_ugv_tracker.

## Launch
ros2 launch uav_ugv_tracker tracker.launch.py

## Testing
6 tests passed, 1 skipped. All 9 state-machine tests passed.

## Limitations
Full PX4 SITL mission execution is not yet verified. Coordinate alignment, Offboard activation, arming and landing require simulation validation. Automatic PX4 commands are disabled by default.
