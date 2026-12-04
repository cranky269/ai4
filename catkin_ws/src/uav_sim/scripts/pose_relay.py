#!/usr/bin/env python3
"""Forward measured M0 observer poses to the simulation adapter topic."""

import math

import rospy
from geometry_msgs.msg import PoseStamped


def valid_world_pose(msg):
    position = msg.pose.position
    orientation = msg.pose.orientation
    xyz = (position.x, position.y, position.z)
    quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
    return (
        msg.header.frame_id == "world"
        and not msg.header.stamp.is_zero()
        and all(math.isfinite(value) for value in xyz + quaternion)
        and math.isclose(math.hypot(*quaternion), 1.0, rel_tol=1e-6)
    )


def main():
    rospy.init_node("m0_pose_relay")
    publisher = rospy.Publisher("/m0/observer_pose_world", PoseStamped, queue_size=1)

    def on_pose(msg):
        if valid_world_pose(msg):
            publisher.publish(msg)
        else:
            rospy.logwarn_throttle(5, "M0 rejected malformed or unstamped world pose")

    subscriber = rospy.Subscriber(
        "/radar/uav_pose_world", PoseStamped, on_pose, queue_size=1
    )
    rospy.spin()
    subscriber.unregister()


if __name__ == "__main__":
    main()
