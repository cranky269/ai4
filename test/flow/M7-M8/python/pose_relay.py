#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""M7/M8 联调位姿适配器：``/radar/uav_pose_world`` -> ``/mavros/local_position/pose``。

背景（见 ``design/方案设计/一些待修改内容.md`` M0-03 / M3-02）
----------------------------------------------------------------
M0 是纯 Gazebo kinematic 双机（观测机由 ``camera_motion_demo.py`` 以
``SetModelState`` 驱动），不含 PX4 飞控、不含 MAVROS，故 ``/mavros/local_position/pose``
无人发布。而 ``/navigator`` 的 ``on_timer`` 里有 ``if self._current_pose is None: return``
的硬门槛——不补位姿，navigator 连「有航迹发航点」都不发，``/ctrl/radar`` 整体静默。

本节点把 M0 真实发布的观测机世界位姿（``/radar/uav_pose_world``，
``geometry_msgs/PoseStamped``，参考点 = 观测机模型原点，frame=world）**原样转发**到
``/mavros/local_position/pose``，解锁 navigator 发布。零变换、queue_size=1。

说明
----
- 坐标系/参考点已对齐（见方案报告第 2 节）：两者同型、参考点都是观测机模型原点、
  同在 world 系，且 navigator 的 hover 只用 position 不用 orientation，故零变换即可；
- 真机（有 MAVROS）时本节点不需要，可删除。
"""
from __future__ import annotations

import rospy
from geometry_msgs.msg import PoseStamped

SRC_TOPIC = "/radar/uav_pose_world"
DST_TOPIC = "/mavros/local_position/pose"
QUEUE_SIZE = 1


class PoseRelay:
    """订阅 M0 观测机世界位姿，原样转发到 navigator 需要的位姿话题。"""

    def __init__(self):
        self.pub = rospy.Publisher(DST_TOPIC, PoseStamped, queue_size=QUEUE_SIZE)
        rospy.Subscriber(SRC_TOPIC, PoseStamped, self.on_pose, queue_size=QUEUE_SIZE)
        rospy.loginfo("[pose_relay] ready: %s -> %s (passthrough, queue=%d)",
                      SRC_TOPIC, DST_TOPIC, QUEUE_SIZE)

    def on_pose(self, msg):
        # 原样转发：navigator 的 pose_from_msg 只读 pose.position/orientation，
        # 不读 header，零变换即可；保留原 header.stamp / frame_id 供溯源。
        self.pub.publish(msg)


def main():
    rospy.init_node("pose_relay")
    PoseRelay()
    rospy.spin()


if __name__ == "__main__":
    main()
