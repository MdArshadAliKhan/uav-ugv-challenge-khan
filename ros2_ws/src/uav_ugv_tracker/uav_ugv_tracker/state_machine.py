from enum import Enum, auto


class FlightState(Enum):
    SEARCH = auto()
    TAKEOFF = auto()
    TRACK = auto()
    HOLD = auto()
    ASSIST = auto()
    LAND = auto()
    DONE = auto()


class UAVStateMachine:
    """Manage the UAV mission state transitions."""

    def __init__(self, max_pose_age=1.0):
        if max_pose_age <= 0.0:
            raise ValueError("max_pose_age must be positive")

        self.state = FlightState.SEARCH
        self.max_pose_age = float(max_pose_age)

    def transition(self, new_state):
        if self.state != new_state:
            print(
                f"State: {self.state.name} -> {new_state.name}"
            )
            self.state = new_state

    def update(
        self,
        ugv_visible=False,
        pose_age=float("inf"),
        ugv_at_goal=False,
        takeoff_complete=False,
        assist_complete=False,
        landed=False,
        disarmed=False
    ):
        pose_fresh = (
            ugv_visible
            and 0.0 <= pose_age <= self.max_pose_age
        )

        if self.state == FlightState.SEARCH:
            if pose_fresh:
                self.transition(FlightState.TAKEOFF)

        elif self.state == FlightState.TAKEOFF:
            if takeoff_complete:
                self.transition(FlightState.TRACK)

        elif self.state == FlightState.TRACK:
            if not pose_fresh:
                self.transition(FlightState.HOLD)
            elif ugv_at_goal:
                self.transition(FlightState.ASSIST)

        elif self.state == FlightState.HOLD:
            if pose_fresh:
                self.transition(FlightState.TRACK)

        elif self.state == FlightState.ASSIST:
            if assist_complete:
                self.transition(FlightState.LAND)

        elif self.state == FlightState.LAND:
            if landed and disarmed:
                self.transition(FlightState.DONE)

        return self.state
