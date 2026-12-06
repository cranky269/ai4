#!/usr/bin/env python3
"""Scheduled raw sensor acquisition during a PX4 OFFBOARD hold."""
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import re
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import numpy as np
import rospy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf.transformations import quaternion_matrix, quaternion_multiply

from px4_flight import Flight, main, quaternion, xyz


SIM_NS = 10**9
PAIR_NS = 320_000_000
TRUTH_NS = 100_000_000
CAMERA_MOUNT_XYZ = (.20, 0, .12)
CAMERA_MOUNT_XYZW = (-.5, .5, -.5, .5)


def pose_values(pose):
    return dict(xyz=xyz(pose.position), xyzw=quaternion(pose))


def nearest(samples, stamp, tolerance):
    snapshot = samples.copy()
    item = min(snapshot, key=lambda entry: abs(entry[0] - stamp), default=None)
    return item if item and abs(item[0] - stamp) <= tolerance else None


def cloud_xyz(message):
    # The M0 bridge publishes organized XYZ float32 at offsets 0/4/8.
    dtype = '>f4' if message.is_bigendian else '<f4'
    points = np.ndarray((message.height, message.width, 3), dtype=dtype,
                        buffer=message.data, strides=(message.row_step, message.point_step, 4))
    return points[np.isfinite(points).all(axis=2)]


class CaptureFlight(Flight):
    def __init__(self, run, business):
        self.capture = json.loads((run / "capture.json").read_text())
        self.output_dir = Path(self.capture["output"])
        self.images = deque(maxlen=24)
        self.clouds = deque(maxlen=20)
        self.truths = deque(maxlen=1200)
        self.scan_poses = deque(maxlen=30)
        self.clock_ns = 0
        self.reset = False
        self.camera_infos = deque(maxlen=40)
        self.records = []
        self.image_hashes = set()
        self.identical_frames = 0
        self.ready_at_ns = None
        self.radar_saved = {}
        self.last_radar = 0
        self.last_image = 0
        self.last_seen_image = 0
        self.image_stamps = deque(maxlen=50)
        self.bridge = CvBridge()
        self.hold_peak = 0.0
        super().__init__(run, business)
        self.inputs = [
            rospy.Subscriber("/clock", Clock, self.on_clock, queue_size=10),
            rospy.Subscriber("/camera/image_raw", Image, self.receive_image,
                             queue_size=8, buff_size=8*1024**2),
            rospy.Subscriber("/camera/camera_info", CameraInfo, self.receive_info, queue_size=1),
            rospy.Subscriber("/radar/uav_pose_world", PoseStamped, self.receive_scan_pose, queue_size=8),
            rospy.Subscriber("/radar/points", PointCloud2, self.receive_cloud,
                             queue_size=4, buff_size=8*1024**2),
        ]

    def receive_image(self, msg):
        stamp = msg.header.stamp.to_nsec()
        if stamp > self.last_seen_image:
            self.images.append((stamp, msg))
            self.image_stamps.append(stamp)
            self.last_seen_image = stamp

    def receive_info(self, msg):
        self.camera_infos.append((msg.header.stamp.to_nsec(), msg))

    def receive_cloud(self, msg):
        if msg.header.frame_id == "world":
            self.clouds.append((msg.header.stamp.to_nsec(), msg, time.monotonic()))

    def receive_scan_pose(self, msg):
        if msg.header.frame_id == "world":
            self.scan_poses.append((msg.header.stamp.to_nsec(), msg.pose))

    def on_clock(self, msg):
        stamp = msg.clock.to_nsec()
        if stamp < self.clock_ns:
            self.reset = True
        self.clock_ns = stamp

    def on_truth(self, msg):
        super().on_truth(msg)
        if "static_uav" in msg.name and "target_uav" in msg.name:
            poses = tuple(msg.pose[msg.name.index(name)] for name in ("static_uav", "target_uav"))
            self.truths.append((rospy.Time.now().to_nsec(), *poses))

    def execute(self, *args):
        result = dict(status="failed")
        (self.output_dir / "configuration.json").write_text(json.dumps(self.capture, indent=2))
        try:
            with (self.output_dir / "radar.jsonl").open("x") as self.radar_log, (
                self.output_dir / "frames.jsonl"
            ).open("x") as self.image_log:
                super().execute(*args)
            if len(self.records) != self.capture["capture_count"]:
                result["status"] = "interrupted"
                raise RuntimeError("capture stopped before all planned frames were saved")
            result["status"] = "passed"
        except Exception as exc:
            result["error"] = str(exc)
            raise
        finally:
            result.update(saved=len(self.records), scans=len(self.radar_saved),
                          identical_frames=self.identical_frames, ready_at_sim_ns=self.ready_at_ns,
                          peak_hold_error_m=self.hold_peak, clock_sim_s=self.clock_ns / SIM_NS)
            (self.output_dir / "result.json").write_text(json.dumps(result, indent=2))
            (self.output_dir / "frames.json").write_text(json.dumps(self.records, indent=2))

    def save_radar(self, item):
        stamp, message, wall = item
        pair = nearest(self.truths, stamp, TRUTH_NS)
        if pair is None:
            return
        _, observer, target = pair
        rotation = quaternion_matrix(quaternion(target))[:3, :3]
        points = cloud_xyz(message)
        delta = points - xyz(target.position)
        relative = delta @ rotation
        # Score hits against the unchanged base collision box with 3σ radial noise tolerance.
        matched = np.all(np.abs(relative) <= np.array([.235, .235, .055]) + .06, axis=1)
        scan_pose = nearest(self.scan_poses, stamp, 0)
        mount_pose = scan_pose[1] if scan_pose else observer
        sensor = np.array(xyz(mount_pose.position)) + (
            quaternion_matrix(quaternion(mount_pose))[:3, :3] @ [.3, 0, .12])
        name = f"radar-{stamp}.npz"
        np.savez_compressed(self.output_dir / name, xyz_world=points, target_box_match=matched)
        record = dict(stamp_ns=stamp, wall_monotonic_s=wall, path=name, frame="world",
                      actual_sensor_target_distance_m=math.dist(sensor, xyz(target.position)),
                      truth_stamp_ns=pair[0], target=pose_values(target), observer=pose_values(observer),
                      scan_observer=pose_values(scan_pose[1]) if scan_pose else None,
                      scan_observer_truth_error_m=math.dist(xyz(scan_pose[1].position), xyz(observer.position))
                      if scan_pose else None,
                      valid_points=len(points), target_matched_points=int(matched.sum()),
                      matched_range_m=[float(v) for v in np.linalg.norm(points[matched] - sensor, axis=1)])
        self.radar_saved[stamp] = record
        self.radar_log.write(json.dumps(record) + "\n")
        self.radar_log.flush()

    def save_image(self, stamp, msg, planned):
        pair = nearest(self.truths, stamp, TRUTH_NS)
        calibration = nearest(self.camera_infos, stamp, TRUTH_NS)
        if pair is None or calibration is None:
            raise RuntimeError(f"missing near-time dual-model truth or camera calibration at {stamp}")
        _, info = calibration
        config = self.capture["camera_config"]
        size = (config["width"], config["height"])
        focal = size[0] / (2 * math.tan(config["horizontal_fov_rad"] / 2))
        if ((msg.width, msg.height) != size or (info.width, info.height) != size
                or info.header.frame_id != msg.header.frame_id
                or not np.allclose([info.K[0], info.K[4]], focal, rtol=1e-5)
                or not np.allclose(np.asarray(info.P).reshape(3, 4)[:, :3].ravel(), info.K)
                or not np.allclose([info.K[2], info.K[5]], np.asarray(size) / 2, atol=1)
                or not np.allclose(info.D, 0)):
            raise RuntimeError(f"render/calibration mismatch: image={msg.width}x{msg.height}, "
                               f"info={info.width}x{info.height}, K={info.K}, P={info.P}, fx={focal}")
        _, observer, target = pair
        observer_rotation = quaternion_matrix(quaternion(observer))[:3, :3]
        delta = np.asarray(xyz(target.position)) - xyz(observer.position)
        body = observer_rotation.T @ delta
        forward, left, up = body - CAMERA_MOUNT_XYZ
        x = info.K[2] - info.K[0] * left / forward if forward > 0 else None
        y = info.K[5] - info.K[4] * up / forward if forward > 0 else None
        raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        visible_geometry = (x is not None and 0 <= x < info.width and 0 <= y < info.height
                            and config["near_clip_m"] <= forward <= config["far_clip_m"])
        pixels = float(.47 * info.K[0] / forward) if forward > 0 else None
        bbox = None
        green_pixels = 0
        if pixels is not None:
            # Search near the measured projection, allowing for rotor span and pose pairing error.
            radius = max(28, math.ceil(1.8 * pixels))
            x0, x1 = max(0, int(x) - radius), min(msg.width, int(x) + radius + 1)
            y0, y1 = max(0, int(y) - radius), min(msg.height, int(y) + radius + 1)
            if x0 < x1 and y0 < y1:
                blue, green, red = cv2.split(raw[y0:y1, x0:x1])
                rows, cols = np.nonzero((green > 45) & (cv2.subtract(green, blue) > 18)
                                        & (cv2.subtract(green, red) > 18))
                green_pixels = len(rows)
                if green_pixels:
                    bbox = [int(cols.min()) + x0, int(rows.min()) + y0,
                            int(cols.max()) + x0, int(rows.max()) + y0]
        if bbox and (not visible_geometry or bbox[0] == 0 or bbox[1] == 0
                     or bbox[2] == msg.width - 1 or bbox[3] == msg.height - 1):
            label = "partially_in_view"
        elif not visible_geometry:
            label = "out_of_view"
        elif self.capture["scene"]["occluder"]:
            label = "occlusion_possible" if bbox else "occluded"
        elif not bbox:
            label = "in_view_unconfirmed"
        elif pixels < 8 or green_pixels < 16:
            label = "small_target"
        else:
            label = "visible"
        target_axis = quaternion_matrix(quaternion(target))[:3, 0]
        target_view_deg = math.degrees(math.acos(np.clip(np.dot(target_axis, -delta) /
                                                       np.linalg.norm(delta), -1, 1)))
        radar = min(self.radar_saved.values(), key=lambda rec: abs(rec["stamp_ns"] - stamp), default=None)
        if radar and abs(radar["stamp_ns"] - stamp) > PAIR_NS:
            radar = None
        name = f"frame-{len(self.records)+1:04d}.png"
        ok, png = cv2.imencode(".png", raw, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise OSError(f"PNG encoding failed: {name}")
        digest = hashlib.sha256(png).hexdigest()
        repeated = digest in self.image_hashes
        self.identical_frames += int(repeated)
        with (self.output_dir / name).open("xb") as file:
            file.write(png.tobytes())
        record = dict(scene_id=self.capture["scene_id"], sequence=len(self.records)+1,
                      planned_sim_ns=planned, image_stamp_ns=stamp,
                      source_image_seq=msg.header.seq, image=name,
                      sha256=digest, repeated_png=repeated, truth_stamp_ns=pair[0],
                      world_observer=pose_values(observer), world_target=pose_values(target),
                      relative_world_xyz_m=delta.tolist(), distance_m=float(np.linalg.norm(delta)),
                      world_bearing_deg=math.degrees(math.atan2(delta[1], delta[0])),
                      body_bearing_deg=math.degrees(math.atan2(body[1], body[0])),
                      body_elevation_deg=math.degrees(math.atan2(body[2], math.hypot(*body[:2]))),
                      target_view_deg=target_view_deg,
                      world_camera=dict(
                          xyz=(np.asarray(xyz(observer.position)) +
                               observer_rotation @ CAMERA_MOUNT_XYZ).tolist(),
                          xyzw=quaternion_multiply(quaternion(observer), CAMERA_MOUNT_XYZW).tolist()),
                      camera=dict(**config, profile=self.capture["camera_profile"],
                                  info_stamp_ns=info.header.stamp.to_nsec(), frame_id=info.header.frame_id,
                                  distortion_model=info.distortion_model, K=list(info.K), D=list(info.D), P=list(info.P), R=list(info.R),
                                  original_encoding=msg.encoding,
                                  body_to_optical_xyz=CAMERA_MOUNT_XYZ,
                                  body_to_optical_xyzw=CAMERA_MOUNT_XYZW),
                      label=label, label_source="Gazebo geometry and original green visual pixels",
                      projected_center_px=[x, y], projected_body_width_px=pixels,
                      green_bbox_xyxy=bbox, green_pixels=green_pixels,
                      radar_file=radar["path"] if radar else None,
                      radar_stamp_ns=radar["stamp_ns"] if radar else None,
                      radar_target_box_points=radar["target_matched_points"] if radar else None,
                      radar_delta_ns=radar["stamp_ns"] - stamp if radar else None,
                      radar_status="matched" if radar else "unmatched")
        if not self.records:
            (self.output_dir / "calibration.json").write_text(json.dumps(record["camera"], indent=2))
        self.image_log.write(json.dumps(record) + "\n")
        self.image_log.flush()
        self.records.append(record)
        self.image_hashes.add(digest)

    def audit_graph(self):
        publishers, subscribers, services = self.master.getSystemState()
        nodes = {node for graph in (publishers, subscribers, services)
                 for _, names in graph for node in names}
        allowed = {"/rosout", "/gazebo", "/gazebo_gui", "/mavros", "/figure_eight_target",
                   "/ray_cloud_bridge", "/px4_radar_mount", "/px4_camera_mount",
                   "/px4_camera_info", "/px4_camera", rospy.get_name()}
        if self.capture.get("gui"):
            allowed.add("/sensor_viewer")
            # The embedded RViz bindings start an anonymous ROS node.
            allowed.update(node for node in nodes if re.fullmatch(r"/rviz_\d+", node))
        (self.run_dir / "capture-graph.json").write_text(json.dumps(sorted(nodes), indent=2))
        if nodes - allowed:
            raise RuntimeError(f"unexpected nodes in non-business capture: {sorted(nodes - allowed)}")

    def fly_goals(self, start, heading, seconds, vision, check_loss, check_graph):
        self.audit_graph()
        goal = self.capture["observer_hold"]
        self.command = self.position(goal, heading)
        first = round(self.capture["capture_start_sim"] * SIM_NS)
        period = SIM_NS / self.capture["capture_rate_hz"]
        count = self.capture["capture_count"]
        ready_since = None

        def step():
            nonlocal ready_since
            now = self.clock_ns
            if self.reset:
                raise RuntimeError("simulation clock reset during capture")
            if not self.state.armed or self.state.mode != "OFFBOARD":
                raise RuntimeError("lost armed OFFBOARD")
            error = math.dist(xyz(self.truth.position), goal)
            fresh = time.monotonic() - self.truth_sample[0] <= 1
            ready = fresh and self.valid() and (error <= .18 if ready_since is None else error <= .30)
            ready_since = (ready_since if ready_since is not None else now) if ready else None
            if ready_since is not None and now - ready_since >= 2*SIM_NS:
                if self.ready_at_ns is None:
                    self.ready_at_ns = now
            else:
                self.ready_at_ns = None
            if now < first:
                return False
            if ready_since is None or now - ready_since < 2*SIM_NS:
                raise RuntimeError(f"capture start/hold missed at {now/SIM_NS:.3f}s, error={error:.3f}m")
            self.hold_peak = max(self.hold_peak, error)
            stamps = self.image_stamps.copy()
            if len(stamps) >= 12 and (len(stamps) - 1)*SIM_NS / (stamps[-1] - stamps[0]) < self.capture["capture_rate_hz"]*.98:
                raise RuntimeError("requested capture rate exceeds observed camera message rate")
            for item in self.clouds.copy():
                stamp = item[0]
                if stamp > self.last_radar and first - PAIR_NS <= stamp <= now - TRUTH_NS:
                    self.save_radar(item)
                    self.last_radar = stamp
            planned = first + round(len(self.records) * period)
            candidates = self.images.copy()
            candidate = next((item for item in candidates if item[0] >= planned and item[0] > self.last_image), None)
            if candidate and candidate[0] < planned + period and now >= candidate[0] + PAIR_NS + TRUTH_NS:
                self.save_image(*candidate, planned)
                self.last_image = candidate[0]
            elif now > planned + round(period) + PAIR_NS + TRUTH_NS + SIM_NS:
                raise RuntimeError(f"missing original image for scheduled slot {planned/SIM_NS:.3f}s")
            return len(self.records) == count

        self.wait(step, 30 + 10 * (first/SIM_NS + count * period/SIM_NS), "CAPTURE_HOLD")


if __name__ == "__main__":
    main(CaptureFlight)
