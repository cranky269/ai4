#!/usr/bin/env python3
"""M0 pose validation tests with ROS messages and no running master."""

import sys
import unittest
from pathlib import Path

import rospy
from geometry_msgs.msg import PoseStamped

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "catkin_ws/src/uav_sim/scripts"))
from pose_relay import valid_world_pose


class PoseRelayTests(unittest.TestCase):
    def setUp(self):
        self.msg = PoseStamped()
        self.msg.header.frame_id = "world"
        self.msg.header.stamp = rospy.Time(18, 123)
        self.msg.pose.position.x = 2.0
        self.msg.pose.position.y = -1.0
        self.msg.pose.position.z = 1.6
        self.msg.pose.orientation.x = 0.5
        self.msg.pose.orientation.y = -0.5
        self.msg.pose.orientation.z = 0.5
        self.msg.pose.orientation.w = 0.5

    def test_world_pose_and_first_valid_pose_after_clock_reset(self):
        self.assertTrue(valid_world_pose(self.msg))
        self.msg.header.stamp = rospy.Time(0, 10)
        self.assertTrue(valid_world_pose(self.msg))

    def test_missing_stamp(self):
        self.msg.header.stamp = rospy.Time()
        self.assertFalse(valid_world_pose(self.msg))

    def test_missing_or_non_world_coordinate_frame(self):
        for frame in ("", "radar_link", "map"):
            with self.subTest(frame=frame):
                self.msg.header.frame_id = frame
                self.assertFalse(valid_world_pose(self.msg))

    def test_non_finite_position(self):
        self.msg.pose.position.y = float("inf")
        self.assertFalse(valid_world_pose(self.msg))

    def test_invalid_orientation(self):
        for value in (float("nan"), float("inf"), 2.0):
            with self.subTest(value=value):
                self.msg.pose.orientation.w = value
                self.assertFalse(valid_world_pose(self.msg))
        self.msg.pose.orientation.x = self.msg.pose.orientation.y = 0.0
        self.msg.pose.orientation.z = self.msg.pose.orientation.w = 0.0
        self.assertFalse(valid_world_pose(self.msg))


if __name__ == "__main__":
    unittest.main()
