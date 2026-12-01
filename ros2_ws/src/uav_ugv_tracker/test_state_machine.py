from uav_ugv_tracker.state_machine import (
    UAVStateMachine,
    FlightState
)

sm = UAVStateMachine()

assert sm.state == FlightState.SEARCH
print("Test 1: Initial SEARCH - PASS")

sm.update(ugv_visible=True, pose_age=0.2)
assert sm.state == FlightState.TAKEOFF
print("Test 2: UGV detected - TAKEOFF - PASS")

sm.update(
    ugv_visible=True,
    pose_age=0.2,
    takeoff_complete=True
)
assert sm.state == FlightState.TRACK
print("Test 3: Takeoff complete - TRACK - PASS")

sm.update(ugv_visible=False, pose_age=1.5)
assert sm.state == FlightState.HOLD
print("Test 4: Stale pose - HOLD - PASS")

sm.update(ugv_visible=True, pose_age=0.2)
assert sm.state == FlightState.TRACK
print("Test 5: Pose recovery - TRACK - PASS")

sm.update(
    ugv_visible=True,
    pose_age=0.2,
    ugv_at_goal=True
)
assert sm.state == FlightState.ASSIST
print("Test 6: UGV at goal - ASSIST - PASS")

sm.update(assist_complete=True)
assert sm.state == FlightState.LAND
print("Test 7: Assistance complete - LAND - PASS")

sm.update(landed=True, disarmed=False)
assert sm.state == FlightState.LAND
print("Test 8: Not disarmed - LAND - PASS")

sm.update(landed=True, disarmed=True)
assert sm.state == FlightState.DONE
print("Test 9: Disarmed - DONE - PASS")

print("\nAll 9 state-machine tests passed!")
