# UAV-UGV Tracking and Assistance System

## Overview

This ROS 2 Python package implements a UAV tracking and assistance system using PX4. The UAV receives UGV position updates, tracks the ground vehicle, holds position when tracking data becomes stale, performs an assistance phase, and executes a landing sequence.

## Mission State Machine

1. SEARCH - Wait for a valid and fresh UGV position.
2. TAKEOFF - Initiate takeoff.
3. TRACK - Track the UGV.
4. HOLD - Hold UAV position when UGV data becomes stale.
5. ASSIST - Descend to the assistance altitude.
6. LAND - Execute the landing sequence.
7. DONE - Mission completed after landing and disarming.

When fresh UGV data returns, tracking resumes from HOLD.

## Package Structure

- launch/tracker.launch.py - ROS 2 launch configuration.
- uav_ugv_tracker/tracker.py - Main tracker node.
- uav_ugv_tracker/state_machine.py - Mission state machine.
- uav_ugv_tracker/ugv_tracker.py - UGV pose validation.
- uav_ugv_tracker/csv_logger.py - CSV distance logger.
- test/ - Package tests.
- test_state_machine.py - State-machine tests.

## Dependencies

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- PX4 Autopilot
- px4_msgs
- geometry_msgs
- PX4 SITL and compatible Gazebo simulation

## Build Instructions

Source ROS 2:

    source /opt/ros/humble/setup.bash

Build the workspace:

    cd ~/alfaisalx_submission/ros2_ws
    colcon build --packages-select uav_ugv_tracker --symlink-install

Source the workspace:

    source install/setup.bash

## Configuration Parameters

| Parameter | Default | Description |
|---|---:|---|
| ugv_pose_topic | /ugv/pose | UGV pose input topic |
| ugv_input_frame | enu | Input coordinate frame |
| max_pose_age | 1.0 s | Maximum accepted pose age |
| tracking_tolerance | 2.0 m | Horizontal tracking tolerance |
| hover_altitude | 5.0 m | Tracking altitude |
| assist_altitude | 1.5 m | Assistance altitude |
| stationary_duration | 3.0 s | Required stationary duration |
| assist_hold_duration | 3.0 s | Assistance hold duration |
| landing_offset | 1.0 m | Horizontal landing offset |
| landing_duration | 5.0 s | Landing descent duration |
| enable_px4_commands | false | Enables PX4 vehicle commands when true |
| csv_path | uav_ugv_distance.csv | Distance log output path |

The launch file exposes tracking_tolerance and hover_altitude as launch arguments.

## Running the Tracker

Ensure PX4 SITL and the PX4 ROS 2 communication bridge are running.

Launch the tracker:

    ros2 launch uav_ugv_tracker tracker.launch.py

Configure tracking tolerance and hover altitude:

    ros2 launch uav_ugv_tracker tracker.launch.py tracking_tolerance:=2.0 hover_altitude:=5.0

Automatic PX4 vehicle commands are disabled by default. Keep them disabled during initial testing. Enable them only after verifying PX4 preflight conditions and simulator configuration.

## UGV Pose Input

Input topic:

    /ugv/pose

Message type:

    geometry_msgs/msg/PoseStamped

Example test publisher:

    ros2 topic pub --rate 5 /ugv/pose geometry_msgs/msg/PoseStamped "{header: {stamp: now, frame_id: 'enu'}, pose: {position: {x: 1.0, y: 1.0, z: 0.0}}}"

The tracker validates pose timestamps and converts ENU coordinates to NED when ugv_input_frame is set to enu. The input and PX4 local position frames must share a consistent origin and alignment.

## CSV Distance Logging

Default output file:

    uav_ugv_distance.csv

The CSV contains the following columns:

- timestamp
- uav_x
- uav_y
- ugv_x
- ugv_y
- horizontal_distance

Horizontal distance is calculated as:

    distance = sqrt((uav_x - ugv_x)^2 + (uav_y - ugv_y)^2)

The output path can be configured using csv_path.

## Testing

Run the state-machine tests:

    python3 src/uav_ugv_tracker/test_state_machine.py

Run the complete package test suite:

    colcon test --packages-select uav_ugv_tracker --event-handlers console_direct+

View the test results:

    colcon test-result --verbose

Latest validation results:

- State-machine tests: 9 passed.
- UGV pose tests: 4 passed.
- Flake8: passed.
- PEP 257: passed.
- Overall package tests: 6 passed, 1 skipped, 0 failures.

## Design Decision and Future Improvement

With additional development time, I would improve the SEARCH phase by implementing a systematic UAV search trajectory using waypoint-based or coverage-planning methods. This would allow the UAV to actively search the operating area rather than relying only on incoming UGV pose updates.

I would also extend the system with more comprehensive simulation testing and robust handling of communication interruptions.

## Safety Considerations

- UGV positions are validated using message timestamps.
- Stale UGV positions are not used for continued tracking.
- HOLD provides a fallback when fresh UGV data is unavailable.
- PX4 offboard setpoints and heartbeat messages are published continuously.
- Automatic PX4 vehicle commands are disabled by default.
- PX4 preflight checks must not be bypassed.

