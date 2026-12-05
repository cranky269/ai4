#!/usr/bin/env python3
"""Independent M0 truth-scored position and sensor acceptance."""
import json
import math
import re
from pathlib import Path
import sys
import threading
import time

import rosbag
import rospy
from gazebo_msgs.msg import ModelStates
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2
from geometry_msgs.msg import PoseStamped

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "catkin_ws/src/uav_sim/scripts"))
from px4_flight import FINAL, LOCAL_POSE, Flight, main, xyz

# Absolute world ENU metres. At home the target is 2.5–4.1 m ahead,
# near sensor height and inside the radar's central horizontal sector.
HOME = (0.70, 0.45, 1.30)
GOALS = (HOME, (1.30, 0.45, 1.30), (1.30, 1.05, 1.30),
         (1.30, 1.05, 1.65), HOME)
RADIUS = 0.18  # Existing basic flight acceptance.
STABLE_SIM = 2.0
TIMEOUT_WALL = 45
HOLD_WALL = 120
TOTAL_WALL = 300
ALLOWED_NODES = {
    "/rosout", "/gazebo", "/gazebo_gui", "/mavros", "/figure_eight_target",
    "/ray_cloud_bridge", "/px4_radar_mount", "/px4_camera_mount",
    "/px4_camera_info", "/px4_camera", "/px4_basic_test", "/sensor_viewer",
}


class PositionTest(Flight):
    def __init__(self, *args):
        self.hold_lock = threading.Lock()
        self.hold = None
        super().__init__(*args)

    def on_truth(self, data):
        with self.hold_lock:
            super().on_truth(data)
            if self.hold is not None and "static_uav" in data.name:
                wall, sim, pose, _ = self.truth_sample
                self.hold.append((wall, sim, xyz(pose.position)))

    def execute(self, *args):
        hold_sim = args[0]
        self.started = time.monotonic()
        self.sim_started = None
        self.results = {"waypoints": [], "status": "failed"}
        self.goal = None
        self.sensor_samples = {}
        self.sensor_written = {}
        self.last_graph = 0
        self.clock_sample = None
        rospy.Subscriber("/clock", Clock, self.on_clock, queue_size=1)
        for topic, cls in (
            ("/camera/image_raw", Image), ("/radar/points", PointCloud2),
            ("/radar/uav_pose_world", PoseStamped), ("/gazebo/model_states", ModelStates),
        ):
            rospy.Subscriber(topic, cls, lambda msg, name=topic:
                             self.sensor_samples.__setitem__(name, (time.monotonic(), msg)),
                             queue_size=1, buff_size=4194304)
        try:
            with rosbag.Bag(str(self.run_dir / "position-sensors.bag"), "w",
                           compression="lz4" if hold_sim else "none") as self.bag, (
                self.run_dir / "position-telemetry.jsonl"
            ).open("w") as self.log:
                super().execute(*args)
            if self.results.get("hold") and not self.stop:
                self.results["status"] = "passed"
            elif self.stop:
                self.results["status"] = "interrupted"
        except Exception as exc:
            self.results["error"] = str(exc)
            raise
        finally:
            self.results["wall_seconds"] = time.monotonic() - self.started
            self.results["sim_seconds"] = rospy.get_time() - (self.sim_started or 0)
            (self.run_dir / "position-result.json").write_text(json.dumps(self.results, indent=2))

    def on_clock(self, msg):
        self.clock_sample = (time.monotonic(), msg.clock.to_sec())

    def audit_graph(self):
        graph = self.master.getSystemState()
        nodes = {node for entries in graph for _, names in entries for node in names}
        sources = dict(graph[0])
        unexpected = {node for node in nodes - ALLOWED_NODES
                      if not re.fullmatch(r"/rviz_[0-9]+", node)}
        with (self.run_dir / "position-graph.jsonl").open("a") as log:
            log.write(json.dumps(dict(sim=rospy.get_time(), nodes=sorted(nodes),
                                      publishers=sources, services=dict(graph[2]))) + "\n")
        writers = set(dict(graph[1]).get("/gazebo/set_model_state", []))
        if (unexpected or sources.get(LOCAL_POSE) != ["/mavros"]
                or sources.get(FINAL) != [rospy.get_name()]
                or set(sources.get("/gazebo/set_model_state", []))
                or writers - {"/gazebo"}):
            raise RuntimeError(f"unexpected ROS graph: {sorted(unexpected)}")

    def sample(self):
        if time.monotonic() < self.sample_at:
            return
        super().sample()
        now = time.monotonic()
        sim = rospy.get_time()
        if sim > 0 and self.sim_started is None:
            self.sim_started = sim
        local, truth, estimator = self.local, self.truth_sample, self.estimator
        final = self.last_final[1] if self.last_final else None
        raw = xyz(local.pose.position) if local else None
        clock = self.clock_sample
        sensors = self.sensor_samples.copy()
        data = dict(wall=now, sim=sim, phase=self.phase, world_goal=self.goal,
                    clock_wall=clock[0] if clock else None,
                    clock_sim=clock[1] if clock else None,
                    local_goal=xyz(self.command.position) if self.command else None,
                    received_local_goal=xyz(final.position) if final else None,
                    final_yaw=final.yaw if final else None,
                    final_count=self.final_count,
                    sensors={topic: [sensors[topic][0], sensors[topic][1].header.stamp.to_sec()]
                             for topic in ("/camera/image_raw", "/radar/points") if topic in sensors},
                    final_stamp=final.header.stamp.to_sec() if final else None,
                    raw_local=raw, world_estimate=self.frame.to_world(raw) if self.frame and raw else None,
                    pose_stamp=local.header.stamp.to_sec() if local else None,
                    pose_wall=self.pose_wall if local else None,
                    gazebo=xyz(truth[2].position) if truth else None,
                    gazebo_sim=truth[1] if truth else None,
                    gazebo_wall=truth[0] if truth else None,
                    gazebo_velocity=xyz(truth[3].linear) if truth else None,
                    mode=self.state.mode, armed=self.state.armed, valid=bool(self.valid()),
                    estimator_stamp=estimator.header.stamp.to_sec() if estimator else None)
        self.log.write(json.dumps(data) + "\n")
        self.log.flush()
        for topic, (_, msg) in sensors.items():
            if self.sensor_written.get(topic) is msg or sim <= 0:
                continue
            stamp = msg.header.stamp if hasattr(msg, "header") else rospy.Time.now()
            self.bag.write(topic, msg, stamp)
            self.sensor_written[topic] = msg

    def error(self, goal):
        if not self.state.armed or self.state.mode != "OFFBOARD" or not self.valid():
            raise RuntimeError("lost armed OFFBOARD or valid MAVROS estimate")
        now = time.monotonic()
        if now - self.last_graph >= 5:
            self.audit_graph()
            self.last_graph = now
        truth = self.truth_sample
        if not truth or now - truth[0] > 1:
            raise RuntimeError("Gazebo truth is stale")
        position = xyz(truth[2].position)
        error = math.dist(position, goal)
        if error > 2.0:
            raise RuntimeError(f"position diverged {error:.3f} m from {goal}")
        return position, error

    def fly_goals(self, start, heading, seconds, vision, check_loss, check_graph):
        for index, self.goal in enumerate(GOALS):
            goal = self.goal
            self.command = self.position(goal, heading)
            start_wall = time.monotonic()
            first = stable = None

            def settled():
                nonlocal first, stable
                position, error = self.error(goal)
                sim = rospy.get_time()
                if error > RADIUS:
                    stable = None
                    return False
                if stable is None:
                    stable = sim
                if first is None:
                    first = time.monotonic() - start_wall
                if sim - stable < STABLE_SIM:
                    return False
                estimate = self.frame.to_world(xyz(self.local.pose.position))
                self.results["waypoints"].append(dict(target=goal, actual=position,
                    arrival_wall=first, settled_wall=time.monotonic() - start_wall,
                    steady_error_m=error, estimate_error_m=math.dist(position, estimate)))
                return True

            if not self.wait(settled, TIMEOUT_WALL, f"WAYPOINT_{index}"):
                return

        wall, sim = time.monotonic(), rospy.get_time()
        self.error(HOME)
        with self.hold_lock:
            truth_wall, truth_sim, pose, _ = self.truth_sample
            self.hold = [(truth_wall, truth_sim, xyz(pose.position))]

        def held():
            self.error(HOME)
            now = time.monotonic()
            return (now - wall >= HOLD_WALL and now - self.started >= TOTAL_WALL
                    and (not seconds or self.truth_sample[1] - sim >= seconds))

        completed = False
        try:
            completed = self.wait(held, max(HOLD_WALL, TOTAL_WALL - (wall - self.started),
                                            5 * seconds) + 20,
                                  "FIXED_HOLD")
        finally:
            duration = time.monotonic() - wall
            with self.hold_lock:
                samples, self.hold = self.hold, None
            initial, final = samples[0][2], samples[-1][2]
            peak_wall, peak_sim, peak = max(samples, key=lambda item: math.dist(item[2], HOME))
            max_error = math.dist(peak, HOME)
            gaps = [later[1] - earlier[1] for earlier, later in zip(samples, samples[1:])]
            self.results["hold"] = dict(wall_seconds=duration, sim_seconds=rospy.get_time() - sim,
                required_sim_seconds=seconds, scoring_sim_seconds=samples[-1][1] - samples[0][1],
                max_target_error_m=max_error, peak_truth=peak, peak_wall=peak_wall, peak_sim=peak_sim,
                displacement_m=math.dist(final, initial),
                max_displacement_m=max(math.dist(position, initial) for _, _, position in samples),
                initial_truth=initial, final_truth=final, truth_samples=len(samples),
                max_truth_gap_sim_s=max(gaps, default=0),
                net_velocity_m_s=[(end - begin) / duration for begin, end in zip(initial, final)])
            with (self.run_dir / "position-hold-truth.jsonl").open("w") as log:
                for sample in samples:
                    log.write(json.dumps(sample) + "\n")
        if completed and max_error > RADIUS:
            raise RuntimeError(f"fixed hold exceeded {RADIUS} m: {max_error:.3f} m")



if __name__ == "__main__":
    main(PositionTest)
