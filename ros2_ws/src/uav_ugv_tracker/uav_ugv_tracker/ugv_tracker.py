from dataclasses import dataclass
from typing import Optional

from geometry_msgs.msg import PoseStamped


@dataclass
class UGVPosition:
    x: float
    y: float
    z: float
    timestamp: float


class UGVPoseHandler:
    """Validate UGV poses and convert them to the PX4 NED frame."""

    def __init__(self, max_pose_age: float = 1.0,
                 input_frame: str = 'enu'):
        if max_pose_age <= 0.0:
            raise ValueError('max_pose_age must be positive')

        if input_frame.lower() not in ('enu', 'ned'):
            raise ValueError("input_frame must be 'enu' or 'ned'")

        self.max_pose_age = float(max_pose_age)
        self.input_frame = input_frame.lower()
        self.latest_position: Optional[UGVPosition] = None

    def update(self, msg: PoseStamped,
               current_time: float) -> bool:
        """Accept a pose only when its timestamp is valid and fresh."""
        stamp = msg.header.stamp
        pose_time = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        age = float(current_time) - pose_time

        if pose_time <= 0.0:
            return False

        if age < 0.0 or age > self.max_pose_age:
            return False

        px = float(msg.pose.position.x)
        py = float(msg.pose.position.y)
        pz = float(msg.pose.position.z)

        if self.input_frame == 'enu':
            # ENU (East, North, Up) -> NED (North, East, Down)
            x_ned = py
            y_ned = px
            z_ned = -pz
        else:
            x_ned = px
            y_ned = py
            z_ned = pz

        self.latest_position = UGVPosition(
            x=x_ned,
            y=y_ned,
            z=z_ned,
            timestamp=pose_time
        )
        return True

    def is_fresh(self, current_time: float) -> bool:
        """Check whether the stored UGV pose is still fresh."""
        if self.latest_position is None:
            return False

        age = float(current_time) - self.latest_position.timestamp
        return 0.0 <= age <= self.max_pose_age

    def clear(self) -> None:
        """Clear the stored pose."""
        self.latest_position = None
