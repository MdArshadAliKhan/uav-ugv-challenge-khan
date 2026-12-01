import unittest

from geometry_msgs.msg import PoseStamped
from uav_ugv_tracker.ugv_tracker import UGVPoseHandler


class TestUGVPoseHandler(unittest.TestCase):

    def create_pose(self, x, y, z, timestamp):
        msg = PoseStamped()
        msg.header.stamp.sec = int(timestamp)
        msg.header.stamp.nanosec = int(
            (timestamp - int(timestamp)) * 1e9
        )
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        return msg

    def test_enu_to_ned_conversion(self):
        handler = UGVPoseHandler(input_frame='enu')
        msg = self.create_pose(10, 20, 3, 100.0)

        self.assertTrue(handler.update(msg, 100.2))
        position = handler.latest_position

        self.assertAlmostEqual(position.x, 20.0)
        self.assertAlmostEqual(position.y, 10.0)
        self.assertAlmostEqual(position.z, -3.0)

    def test_stale_pose_rejected(self):
        handler = UGVPoseHandler(max_pose_age=1.0)
        msg = self.create_pose(10, 20, 3, 100.0)

        self.assertFalse(handler.update(msg, 101.5))

    def test_future_timestamp_rejected(self):
        handler = UGVPoseHandler()
        msg = self.create_pose(10, 20, 3, 101.0)

        self.assertFalse(handler.update(msg, 100.0))

    def test_pose_expiry(self):
        handler = UGVPoseHandler(max_pose_age=1.0)
        msg = self.create_pose(10, 20, 3, 100.0)

        self.assertTrue(handler.update(msg, 100.2))
        self.assertTrue(handler.is_fresh(100.5))
        self.assertFalse(handler.is_fresh(101.5))


if __name__ == '__main__':
    unittest.main()
