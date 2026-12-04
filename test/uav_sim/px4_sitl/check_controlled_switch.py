#!/usr/bin/env python3
"""Inject labeled detections only in a running PX4 radar-only test session."""
import argparse
import csv
import math
import os
from pathlib import Path
import time

from gazebo_msgs.msg import ModelStates
from mavros_msgs.msg import PositionTarget, State
import rosgraph
import rospy
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion
from uav_tracking.msg import DetectedTarget, Detections


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path, help="PX4 radar-only session evidence directory")
    args = parser.parse_args()
    if os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11357":
        parser.error("source this PX4 run's connection.bash")
    rospy.init_node("px4_controlled_detections")
    master = rosgraph.Master(rospy.get_name())
    graph = dict(master.getSystemState()[0])
    if graph.get("/mavros/local_position/pose") != ["/mavros"] or graph.get(
            "/mavros/setpoint_raw/local") != ["/control_mux"] or graph.get("/detections"):
        raise RuntimeError("requires the isolated business session with live detector disabled")

    data = {}
    rospy.Subscriber("/state", String, lambda msg: data.update(state=msg.data), queue_size=1)
    rospy.Subscriber("/mavros/state", State, lambda msg: data.update(fcu=msg), queue_size=1)
    rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget,
                     lambda msg: data.update(command=msg), queue_size=1)

    def model(msg):
        if "static_uav" in msg.name:
            data["truth"] = msg.pose[msg.name.index("static_uav")]

    rospy.Subscriber("/gazebo/model_states", ModelStates, model, queue_size=1)
    publisher = rospy.Publisher("/detections", Detections, queue_size=1)
    deadline = time.monotonic() + 100
    while time.monotonic() < deadline:
        fcu = data.get("fcu")
        flight_csv = args.run_dir / "flight.csv"
        if fcu and fcu.armed and fcu.mode == "OFFBOARD" and "truth" in data and flight_csv.is_file():
            lines = flight_csv.read_text().splitlines()
            if len(lines) > 1 and lines[-1].split(",")[2] == "BUSINESS":
                break
        time.sleep(0.1)
    else:
        raise RuntimeError("waiting for business handoff")
    if set(dict(master.getSystemState()[0]).get("/detections", [])) != {rospy.get_name()}:
        raise RuntimeError("another detection publisher appeared")

    target = DetectedTarget(class_id=0, confidence=0.95, bbox=[240, 180, 160, 120])
    origin = data["truth"]
    q = origin.orientation
    yaw = euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
    triggered = False
    displacement = 0.0
    reverted = False
    with (args.run_dir / "controlled_switch.csv").open("x", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(("wall", "sim", "controlled_input", "m8", "frame", "vx", "vy", "vz", "body_forward_m"))
        for label, targets, duration in (("high_confidence", [target], 4), ("empty", [], 3)):
            sim_start = rospy.Time.now().to_sec()
            deadline = time.monotonic() + 30
            while rospy.Time.now().to_sec() - sim_start < duration and time.monotonic() < deadline:
                fcu = data.get("fcu")
                if not fcu or not fcu.armed or fcu.mode != "OFFBOARD":
                    raise RuntimeError("PX4 exited armed OFFBOARD")
                publisher.publish(Detections(targets=targets))
                pose, cmd, state = data["truth"], data["command"], data.get("state", "")
                forward = ((pose.position.x - origin.position.x) * math.cos(yaw)
                           + (pose.position.y - origin.position.y) * math.sin(yaw))
                writer.writerow((time.monotonic(), rospy.Time.now().to_sec(), label, state,
                                 cmd.coordinate_frame, cmd.velocity.x, cmd.velocity.y, cmd.velocity.z,
                                 forward))
                if label == "high_confidence" and state == "VISUAL_LOCK" and cmd.coordinate_frame == 8:
                    triggered = triggered or cmd.velocity.x > 0
                    displacement = max(displacement, forward)
                if label == "empty" and state in {"RADAR_GUIDE", "SEARCH/RTH"} and cmd.coordinate_frame == 1:
                    reverted = True
                time.sleep(0.1)
            if rospy.Time.now().to_sec() - sim_start < duration:
                raise RuntimeError("simulation clock did not advance through controlled test")
    print(f"visual frame and positive vx={triggered}, forward={displacement:.3f} m, reverted={reverted}")
    if not (triggered and displacement > 0.15 and reverted):
        raise RuntimeError("controlled detections did not prove both PX4 execution and M7 return to radar")


if __name__ == "__main__":
    main()
