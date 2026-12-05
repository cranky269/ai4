#!/usr/bin/env python3
"""SITL flight lifecycle and conversion at the M0/MAVROS boundary."""
import copy
import csv
import json
import math
from pathlib import Path
import signal
from statistics import median
import subprocess
import sys
import threading
import time

import rosgraph
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import EstimatorStatus, ExtendedState, PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion
from uav_tracking.msg import Detections, TrackArray


LOCAL_POSE = "/mavros/local_position/pose"
FINAL = "/mavros/setpoint_raw/local"
WORLD_POSE = "/px4_sitl/observer_pose_world"
POSITION_MASK = 3576


def xyz(vector):
    return (vector.x, vector.y, vector.z)


def quaternion(pose):
    q = pose.orientation
    return (q.x, q.y, q.z, q.w)


class Alignment:
    """GPS projects Gazebo X east and Y north; PX4 local output is ENU in MAVROS."""

    def __init__(self, offsets):
        self.origin = tuple(median(axis) for axis in zip(*offsets))

    def to_world(self, point):
        return tuple(offset + value for offset, value in zip(self.origin, point))

    def to_local(self, point):
        return tuple(value - offset for offset, value in zip(self.origin, point))


class Flight:
    def __init__(self, run, business):
        self.run_dir = run
        self.business = business
        self.stop = False
        self.active = False
        self.command = None
        self.state = State()
        self.extended = ExtendedState()
        self.estimator = None
        self.local = None
        self.truth = None
        self.truth_sample = None
        self.target = None
        self.frame = None
        self.pose_wall = 0.0
        self.last_stamp = 0.0
        self.pose_count = 0
        self.final_count = 0
        self.estimator_wall = 0.0
        self.radar = None
        self.track_count = 0
        self.radar_seen = 0.0
        self.detections_seen = 0.0
        self.detection_count = 0
        self.detection_peak = 0.0
        self.visual = None
        self.last_final = None
        self.state_name = ""
        self.cloud_frame = ""
        self.cloud_stamp = 0.0
        self.cloud_width = 0
        self.camera_frame = ""
        self.camera_stamp = 0.0
        self.radar_pose = None
        self.phase = "wait"
        self.master = rosgraph.Master(rospy.get_name())
        self.set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.output = rospy.Publisher("/ctrl/radar" if business else FINAL,
                                      PositionTarget, queue_size=1)
        self.visual_output = rospy.Publisher("/ctrl/visual", PositionTarget, queue_size=1) if business else None
        self.mux_state = rospy.Publisher("/px4_sitl/mux_state", String, queue_size=1, latch=True) if business else None
        self.world_output = rospy.Publisher(WORLD_POSE, PoseStamped, queue_size=1)
        for topic, message, callback in (
            (LOCAL_POSE, PoseStamped, self.on_pose),
            ("/gazebo/model_states", ModelStates, self.on_truth),
            ("/mavros/state", State, lambda data: setattr(self, "state", data)),
            ("/mavros/extended_state", ExtendedState, lambda data: setattr(self, "extended", data)),
            ("/mavros/estimator_status", EstimatorStatus, self.on_estimator),
            ("/px4_sitl/radar_world", PositionTarget, lambda data: self.cache("radar", data)),
            ("/px4_sitl/visual_body", PositionTarget, lambda data: self.cache("visual", data)),
            (FINAL, PositionTarget, self.on_final),
            ("/state", String, self.on_business_state),
            ("/radar/tracks", TrackArray, self.on_tracks),
            ("/detections", Detections, self.on_detections),
            ("/radar/points", PointCloud2, self.on_cloud),
            ("/radar/uav_pose_world", PoseStamped, lambda data: setattr(self, "radar_pose", data)),
            ("/camera/image_raw", Image, self.on_camera),
        ):
            rospy.Subscriber(topic, message, callback, queue_size=1)

    def cache(self, name, data):
        setattr(self, name, (time.monotonic(), data))

    def on_final(self, data):
        self.cache("last_final", data)
        self.final_count += 1

    def on_business_state(self, data):
        self.state_name = data.data
        if self.active:
            self.mux_state.publish(data)

    def on_tracks(self, data):
        self.track_count = len(data.tracks)
        self.radar_seen = time.monotonic()

    def on_detections(self, data):
        self.detection_count += 1
        self.detection_peak = max(self.detection_peak,
                                  max((item.confidence for item in data.targets), default=0.0))
        self.detections_seen = time.monotonic()

    def on_cloud(self, data):
        self.cloud_frame = data.header.frame_id
        self.cloud_stamp = data.header.stamp.to_sec()
        self.cloud_width = data.width

    def on_camera(self, data):
        self.camera_frame = data.header.frame_id
        self.camera_stamp = data.header.stamp.to_sec()

    def on_estimator(self, data):
        self.estimator = data
        self.estimator_wall = time.monotonic()

    def on_truth(self, data):
        if "static_uav" in data.name:
            index = data.name.index("static_uav")
            self.truth = data.pose[index]
            self.truth_sample = (time.monotonic(), rospy.Time.now().to_sec(),
                                 self.truth, data.twist[index])
        if "target_uav" in data.name:
            self.target = data.pose[data.name.index("target_uav")]

    def on_pose(self, data):
        stamp = data.header.stamp.to_sec()
        if stamp <= self.last_stamp or not all(map(math.isfinite, xyz(data.pose.position) + quaternion(data.pose))):
            return
        if abs(sum(value * value for value in quaternion(data.pose)) - 1) > 0.01:
            return
        self.last_stamp = stamp
        self.pose_count += 1
        self.pose_wall = time.monotonic()
        self.local = data
        if self.frame is None:
            return
        world = copy.deepcopy(data)
        world.header.frame_id = "world"
        world.pose.position.x, world.pose.position.y, world.pose.position.z = self.frame.to_world(xyz(data.pose.position))
        self.world_output.publish(world)

    def valid(self):
        est = self.estimator
        now = time.monotonic()
        stamp_age = rospy.Time.now().to_sec() - self.last_stamp
        return (self.state.connected and self.local is not None and now - self.pose_wall < 0.8
                and -0.2 < stamp_age < 0.8
                and est is not None and now - self.estimator_wall < 4
                and est.pos_horiz_rel_status_flag
                and est.pos_vert_abs_status_flag and not est.const_pos_mode_status_flag)

    def position(self, point, heading=None):
        msg = PositionTarget(coordinate_frame=PositionTarget.FRAME_LOCAL_NED, type_mask=POSITION_MASK)
        msg.position.x, msg.position.y, msg.position.z = self.frame.to_local(point)
        if heading is not None:
            msg.type_mask &= ~PositionTarget.IGNORE_YAW
            msg.yaw = heading
        return msg

    def publish(self):
        if not self.valid():
            return
        if self.active:
            now = time.monotonic()
            if self.radar and now - self.radar[0] < 0.25:
                radar = self.radar[1]
                if radar.coordinate_frame == PositionTarget.FRAME_LOCAL_NED and radar.type_mask == POSITION_MASK:
                    point = xyz(radar.position)
                    if all(map(math.isfinite, point)):
                        self.send(self.output, self.position(point))
            if self.visual and now - self.visual[0] < 0.25:
                visual = copy.deepcopy(self.visual[1])
                if visual.coordinate_frame == PositionTarget.FRAME_BODY_OFFSET_NED and all(map(math.isfinite, xyz(visual.velocity))):
                    # PX4 v1.14 accepts BODY_NED for velocity and MAVROS maps FLU to FRD.
                    visual.coordinate_frame = PositionTarget.FRAME_BODY_NED
                    self.send(self.visual_output, visual)
        elif self.command is not None:
            self.send(self.output, self.command)

    def send(self, publisher, command):
        command.header.stamp = rospy.Time.now()
        publisher.publish(command)

    def sample(self):
        now = time.monotonic()
        if now < self.sample_at:
            return
        self.sample_at = now + 0.2
        def coords(pose):
            return xyz(pose.position) if pose else ("", "", "")
        local = self.local.pose if self.local else None
        command = self.last_final[1] if self.last_final else None
        radar_pose = self.radar_pose
        self.writer.writerow((now, rospy.Time.now().to_sec(), self.phase,
                              self.state.connected, self.state.armed, self.state.mode,
                              self.state_name, bool(self.valid()), self.last_stamp,
                              self.pose_count, self.final_count, self.track_count,
                              self.detection_count, self.detection_peak,
                              *coords(local), *coords(self.truth),
                              *(self.frame.to_world(coords(local)) if self.frame and local else ("", "", "")),
                              *coords(self.target),
                              self.cloud_frame, self.cloud_stamp, self.cloud_width,
                              self.camera_frame, self.camera_stamp,
                              radar_pose.header.stamp.to_sec() if radar_pose else "",
                              *coords(radar_pose.pose if radar_pose else None),
                              self.last_final[0] if command else "",
                              command.coordinate_frame if command else "",
                              *coords(command), *(xyz(command.velocity) if command else ("", "", ""))))
        self.evidence.flush()

    def wait(self, predicate, timeout, phase, *, allow_stop=False):
        self.phase = phase
        print(phase, flush=True)
        deadline = time.monotonic() + timeout
        tick_at = time.monotonic()
        while not rospy.is_shutdown() and (allow_stop or not self.stop):
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError(f"{phase}: timed out; connected={self.state.connected}, "
                                   f"mode={self.state.mode}, valid={self.valid()}, armed={self.state.armed}")
            self.publish()
            self.sample()
            if predicate():
                return True
            tick_at = max(tick_at + 0.02, now)
            time.sleep(max(0, tick_at - time.monotonic()))
        return False

    def request(self, service, confirmed, phase, *, landing=False):
        worker = None
        next_request = 0

        def call():
            try:
                print(f"{phase} reply: {service()}", flush=True)
            except rospy.ServiceException as exc:
                print(f"{phase} service: {exc}", flush=True)

        def check():
            nonlocal worker, next_request
            if confirmed():
                return True
            if not landing and not self.valid():
                return False
            now = time.monotonic()
            if now >= next_request and (worker is None or not worker.is_alive()):
                worker = threading.Thread(target=call, daemon=True)
                worker.start()
                next_request = now + 2.0
            return False

        return self.wait(check, 40 if landing else 20, phase, allow_stop=landing)

    def fly(self, seconds, vision, check_loss):
        if not self.wait(lambda: self.valid() and self.estimator.pos_horiz_abs_status_flag
                         and self.truth is not None and
                         self.extended.landed_state == ExtendedState.LANDED_STATE_ON_GROUND,
                         120, "WAIT_EKF"):
            return
        expected = "/control_mux" if self.business else rospy.get_name()

        def check_graph():
            publishers, subscribers, _ = self.master.getSystemState()
            graph = dict(publishers=publishers, subscribers=subscribers)
            (self.run_dir / "topic_graph.json").write_text(json.dumps(graph, indent=2))
            sources = dict(publishers)
            print(f"publishers: pose={sources.get(LOCAL_POSE)}, final={sources.get(FINAL)}", flush=True)
            if sources.get(LOCAL_POSE) != ["/mavros"] or sources.get(FINAL) != [expected] or (
                    "/mavros" not in dict(subscribers).get(FINAL, [])):
                raise RuntimeError("unexpected pose or final setpoint publisher / subscriber")
        check_graph()
        offsets = []
        stamp = None
        calibration_start = None

        def calibrated():
            nonlocal stamp, calibration_start
            local, truth = self.local, self.truth_sample
            if (not self.valid() or not self.estimator.pos_horiz_abs_status_flag
                    or self.estimator.gps_glitch_status_flag
                    or self.extended.landed_state != ExtendedState.LANDED_STATE_ON_GROUND
                    or not truth or time.monotonic() - truth[0] > 0.5
                    or math.dist(xyz(truth[3].linear), (0, 0, 0)) > 0.05):
                offsets.clear()
                calibration_start = None
                return False
            if abs(local.header.stamp.to_sec() - truth[1]) > 0.10:
                return False
            if local.header.stamp != stamp:
                stamp = local.header.stamp
                if calibration_start is None:
                    calibration_start = stamp.to_sec()
                offsets.append(tuple(a - b for a, b in zip(xyz(truth[2].position),
                                                           xyz(local.pose.position))))
            return (len(offsets) >= 20 and calibration_start is not None
                    and stamp.to_sec() - calibration_start >= 2)

        if not self.wait(calibrated, 20, "ALIGN"):
            return
        self.frame = Alignment(offsets)
        x, y, z = xyz(self.truth.position)
        heading = euler_from_quaternion(quaternion(self.local.pose))[2]
        true_heading = euler_from_quaternion(quaternion(self.truth))[2]
        print(f"alignment origin={self.frame.origin}, axes=ENU, "
              f"estimated yaw={heading:.4f}, Gazebo yaw={true_heading:.4f}", flush=True)
        if self.business and not self.wait(
                lambda: time.monotonic() - self.radar_seen < 2 and
                (not vision or time.monotonic() - self.detections_seen < 3),
                45, "WAIT_BUSINESS_INPUTS"):
            return
        self.command = self.position((x, y, z), heading)
        stream_start = None
        stream_count = 0

        def prestreamed():
            nonlocal stream_start, stream_count
            now = rospy.Time.now().to_sec()
            recent = self.last_final and time.monotonic() - self.last_final[0] < 0.2
            if not self.valid() or not recent:
                stream_start = None
                return False
            if stream_start is None:
                stream_start, stream_count = now, self.final_count
            return now - stream_start >= 2 and self.final_count - stream_count >= 20

        if not self.wait(prestreamed, 20, "PRESTREAM"):
            return
        if not self.request(lambda: self.set_mode(custom_mode="OFFBOARD"),
                            lambda: self.state.mode == "OFFBOARD", "OFFBOARD"):
            return
        if not self.request(lambda: self.arm(True), lambda: self.state.armed and
                            self.state.mode == "OFFBOARD", "ARM"):
            return

        self.fly_goals((x, y, z), heading, seconds, vision, check_loss, check_graph)

    def fly_goals(self, start, heading, seconds, vision, check_loss, check_graph):
        x, y, z = start

        def reached(goal):
            if not self.state.armed or self.state.mode != "OFFBOARD":
                raise RuntimeError(f"PX4 exited OFFBOARD/armed during {self.phase}: {self.state}")
            return math.dist(xyz(self.truth.position), goal) < 0.18

        goals = [(x, y, z + 1.25)]
        if not self.business:
            goals.extend(((x + 0.6, y, z + 1.25), (x + 0.6, y + 0.6, z + 1.25),
                          (x + 0.6, y + 0.6, z + 1.6)))
        for index, goal in enumerate(goals):
            self.command = self.position(goal, heading)
            print(f"goal world={goal}", flush=True)
            if not self.wait(lambda: reached(goal), 25, f"GOAL_{index}"):
                return
            settled = rospy.Time.now().to_sec()
            if not self.wait(lambda: reached(goal) and rospy.Time.now().to_sec() - settled >= 2,
                             15, f"HOLD_{index}"):
                return
        self.active = self.business
        if self.active and self.state_name:
            self.mux_state.publish(String(data=self.state_name))
        if self.active and not self.wait(lambda: self.radar is not None and
                                         time.monotonic() - self.radar[0] < 0.25, 5, "HANDOFF"):
            return
        if check_loss:
            self.command = None
            if self.wait(lambda: self.state.mode != "OFFBOARD", 15, "INTENTIONAL_SETPOINT_LOSS"):
                print(f"PX4 failsafe mode={self.state.mode}, armed={self.state.armed}", flush=True)
            return
        check_graph()
        start = time.monotonic()

        def done():
            if not self.state.armed or self.state.mode != "OFFBOARD":
                raise RuntimeError(f"PX4 exited OFFBOARD/armed during {self.phase}: {self.state}")
            now = time.monotonic()
            if self.business and now - self.radar_seen >= 4:
                raise RuntimeError("radar tracker stopped producing messages")
            if vision and now - self.detections_seen >= 8:
                raise RuntimeError("live camera detection stopped producing messages")
            return bool(seconds and now - start >= seconds)

        if self.wait(done, seconds + 20 if seconds else math.inf, "BUSINESS" if self.active else "BASIC_HOLD"):
            print(f"completed {time.monotonic() - start:.3f} wall seconds after handoff", flush=True)

    def execute(self, seconds, vision, check_loss):
        with (self.run_dir / "flight.csv").open("w", newline="") as self.evidence:
            self.writer = csv.writer(self.evidence)
            self.writer.writerow("wall,sim,phase,connected,armed,mode,state,valid,pose_stamp,"
                                 "pose_count,final_count,track_count,detection_count,detection_peak,"
                                 "lx,ly,lz,gx,gy,gz,wx,wy,wz,tx,ty,tz,cloud_frame,cloud_stamp,cloud_width,"
                                 "camera_frame,camera_stamp,radar_pose_stamp,rx,ry,rz,"
                                 "final_wall,command_frame,cx,cy,cz,vx,vy,vz".split(","))
            self.sample_at = 0.0
            try:
                self.fly(seconds, vision, check_loss)
            finally:
                if self.state.armed:
                    try:
                        self.request(lambda: self.set_mode(custom_mode="AUTO.LAND"),
                                     lambda: self.state.mode == "AUTO.LAND" or not self.state.armed,
                                     "REQUEST_LAND", landing=True)
                    finally:
                        self.active = False
                        self.command = None
                        self.wait(lambda: not self.state.armed and
                                  self.extended.landed_state == ExtendedState.LANDED_STATE_ON_GROUND,
                                  65, "LAND_AND_DISARM", allow_stop=True)
                        print("PX4 confirms on ground and disarmed", flush=True)


def main(flight_class=Flight):
    run, mode, seconds, check_loss, vision_imgsz, *model = sys.argv[1:]
    stop = False

    def stop_startup(*_):
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop_startup)
    master = rosgraph.Master("/px4_flight")
    deadline = time.monotonic() + 60
    while not (master.is_online() and master.hasParam("/use_sim_time") and
               master.getParam("/use_sim_time")):
        if stop:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError("isolated ROS master did not start")
        time.sleep(0.2)
    rospy.init_node("px4_business_flight" if mode == "business" else "px4_basic_test", disable_signals=True)
    flight = flight_class(Path(run), mode == "business")
    flight.stop = stop
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(flight, "stop", True))
    business = None
    try:
        if mode == "business":
            with (Path(run) / "business.log").open("w") as log:
                business = subprocess.Popen(
                    ["roslaunch", "uav_sim", "px4_business.launch",
                     f"ort_detector:={str(bool(model)).lower()}",
                     f"model_path:={model[0] if model else ''}", f"vision_imgsz:={vision_imgsz}"],
                    stdout=log, stderr=subprocess.STDOUT)
        flight.execute(float(seconds), bool(model), check_loss == "true")
    finally:
        if business and business.poll() is None:
            business.send_signal(signal.SIGINT)
            business.wait(timeout=25)


if __name__ == "__main__":
    main()
