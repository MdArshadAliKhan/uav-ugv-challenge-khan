# Task C – Debugging Report

## 1. ENU/NED Coordinate Convention

**Issue:** ROS and PX4 use different coordinate conventions. Incorrect conversion can cause the UAV to move in the wrong direction or altitude.

**Fix:** The UGV pose handler converts ENU coordinates to NED:
- North = ENU Y
- East = ENU X
- Down = -ENU Z

NED input is passed through without conversion.

**Verification:** Reviewed the coordinate conversion implementation in `ugv_tracker.py` and ran the UGV pose unit tests.

## 2. Altitude Sign Convention

**Issue:** ENU uses positive Z upward, whereas NED uses positive Z downward.

**Fix:** The ENU-to-NED conversion negates the vertical coordinate.

**Verification:** Checked the conversion implementation. Full PX4 flight behaviour still requires SITL validation.

## 3. Stale UGV Pose

**Issue:** Continuing to track using an outdated UGV position can result in unsafe UAV movement.

**Fix:** The pose handler validates timestamps and freshness. The state machine enters HOLD when the pose becomes stale and returns to TRACK when a fresh pose is received.

**Verification:** Ran the state-machine tests and UGV pose validation tests.

## 4. ROS 2 Communication and QoS

**Issue:** ROS 2 publishers and subscribers must use compatible QoS settings to exchange messages.

**Fix:** The tracker uses explicitly configured ROS 2 QoS settings for its communication interfaces.

**Verification:** Package build and available automated tests passed. Full communication compatibility in the target PX4/Gazebo setup remains to be confirmed.

## Validation Summary

- ROS 2 package build: successful.
- State-machine tests: 9 passed.
- Package tests: 6 passed, 1 skipped, 0 failures.
- Full autonomous PX4 SITL mission: not yet verified.
- PX4 automatic commands remain disabled by default.
