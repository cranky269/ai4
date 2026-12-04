#!/usr/bin/env python3
"""Audit Navigator TRACK/HOLD/silence/HOVER behavior without initial pose."""
from __future__ import annotations

import sys
import time

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from uav_tracking.msg import TrackArray


class Checker:
    def __init__(self):
        self.outputs = []
        self.track_times = []
        self.pose_times = []
        rospy.Subscriber("/test/ctrl_radar", PositionTarget, self.on_output, queue_size=300)
        rospy.Subscriber("/test/radar_tracks", TrackArray, self.on_tracks, queue_size=30)
        rospy.Subscriber("/test/local_pose", PoseStamped, self.on_pose, queue_size=30)

    def on_output(self, msg):
        self.outputs.append((time.monotonic(), msg))

    def on_tracks(self, msg):
        if msg.tracks:
            self.track_times.append(time.monotonic())

    def on_pose(self, _msg):
        self.pose_times.append(time.monotonic())

    def run(self):
        deadline = time.monotonic() + 4.4
        rate = rospy.Rate(100)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            rate.sleep()

        if not self.track_times:
            return self.fail("no non-empty TrackArray was observed")
        if not self.pose_times:
            return self.fail("pose recovery was not observed")

        last_track = max(self.track_times)
        first_pose = min(self.pose_times)
        targets = [(stamp, msg) for stamp, msg in self.outputs
                   if abs(msg.position.x - 10.0) < 0.01]
        hovers = [(stamp, msg) for stamp, msg in self.outputs
                  if abs(msg.position.x - 1.0) < 0.01 and
                  abs(msg.position.y - 2.0) < 0.01 and
                  abs(msg.position.z - 3.0) < 0.01]
        if len(targets) < 20:
            return self.fail("fresh track did not publish target without pose")

        target_elapsed = targets[-1][0] - targets[0][0]
        target_hz = (len(targets) - 1) / target_elapsed if target_elapsed > 0 else 0.0
        if not 40.0 <= target_hz <= 60.0:
            return self.fail("TRACK/HOLD frequency %.2f Hz is outside tolerance" % target_hz)

        hold = [stamp for stamp, _ in targets if last_track + 0.10 <= stamp <= last_track + 0.45]
        if len(hold) < 5:
            return self.fail("short loss did not repeat the previous command")

        forbidden = [(stamp, msg) for stamp, msg in self.outputs
                     if last_track + 0.65 <= stamp < first_pose - 0.05]
        if forbidden:
            return self.fail("long loss without pose still published a command")
        if not hovers or hovers[0][0] < first_pose - 0.02:
            return self.fail("pose recovery did not enable hover")
        if any(abs(msg.position.x) < 0.01 and abs(msg.position.y) < 0.01 and
               abs(msg.position.z) < 0.01 for _, msg in self.outputs):
            return self.fail("a fabricated origin command was published")
        if any(msg.coordinate_frame != PositionTarget.FRAME_LOCAL_NED for _, msg in self.outputs):
            return self.fail("coordinate_frame is not FRAME_LOCAL_NED")
        if any(msg.type_mask != 3576 for _, msg in self.outputs):
            return self.fail("type_mask is not 3576")

        silence = first_pose - targets[-1][0]
        print(
            "PASS navigator no-pose: outputs=%d target_hz=%.2f hold=%d "
            "silence=%.3fs hover=%d" %
            (len(self.outputs), target_hz, len(hold), silence, len(hovers))
        )
        return 0

    @staticmethod
    def fail(reason):
        print("FAIL navigator no-pose: " + reason)
        return 1


def main():
    rospy.init_node("navigator_no_pose_checker", anonymous=False)
    sys.exit(Checker().run())


if __name__ == "__main__":
    main()
