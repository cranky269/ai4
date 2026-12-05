#!/usr/bin/env python3
"""Pair recorded returns with measured target geometry and export source samples."""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
import rosbag
from sensor_msgs.point_cloud2 import read_points
from tf.transformations import quaternion_matrix


def xyz(vector):
    return np.array((vector.x, vector.y, vector.z))


def rotation(pose):
    q = pose.orientation
    return quaternion_matrix((q.x, q.y, q.z, q.w))[:3, :3]


def nearest(samples, stamps, stamp):
    index = bisect_left(stamps, stamp)
    return min(samples[max(0, index - 1):index + 1], key=lambda item: abs(item[0] - stamp))


def angles(origin, attitude, target):
    x, y, z = attitude.T @ (target - origin)
    return math.degrees(math.atan2(y, x)), math.degrees(math.atan2(z, math.hypot(x, y)))


def inspect(run, total_check=False):
    models, cameras, clouds, poses = [], [], [], {}
    green_pixels = {}
    frame_ids = set()
    bridge = CvBridge()
    # Index source camera timestamps without retaining hundreds of raw images.
    with rosbag.Bag(str(run / "position-sensors.bag")) as bag:
        for topic, msg, stamp in bag.read_messages():
            t = stamp.to_sec()
            if topic == "/gazebo/model_states":
                if {"static_uav", "target_uav"}.issubset(msg.name):
                    models.append((t, msg))
            elif topic == "/radar/uav_pose_world":
                poses[msg.header.stamp.to_nsec()] = msg.pose
            elif topic == "/radar/points":
                clouds.append((t, msg))
                frame_ids.add(msg.header.frame_id)
            elif topic == "/camera/image_raw":
                cameras.append((t, msg.header.seq))
                if total_check:
                    blue, green, red = cv2.split(bridge.imgmsg_to_cv2(msg, "bgr8"))
                    pixels = (green > 80) & (cv2.subtract(green, red) > 20) & (cv2.subtract(green, blue) > 20)
                    green_pixels[t] = int(np.count_nonzero(pixels))
        if not models or not cameras or not clouds:
            raise RuntimeError("bag lacks model truth, raw images or point clouds")
        stamps = [item[0] for item in models]
        camera_stamps = [item[0] for item in cameras]
        output = run / "sensor-samples"
        output.mkdir(exist_ok=True)
        rows, examples = [], {}
        for stamp, cloud in clouds:
            scan_pose = poses.get(cloud.header.stamp.to_nsec())
            model_stamp, model = nearest(models, stamps, stamp)
            if scan_pose is None or abs(model_stamp - stamp) > 0.10:
                continue
            target = model.pose[model.name.index("target_uav")]
            observer = model.pose[model.name.index("static_uav")]
            points = np.array(list(read_points(cloud, ("x", "y", "z"), skip_nans=True))).reshape(-1, 3)
            points = points[np.isfinite(points).all(axis=1)]
            target_position = xyz(target.position)
            base_position = xyz(scan_pose.position)
            attitude = rotation(scan_pose)
            sensor_origin = base_position + attitude @ [0.30, 0, 0.12]
            camera_origin = base_position + attitude @ [0.20, 0, 0.12]
            radar_az, radar_el = angles(sensor_origin, attitude, target_position)
            camera_az, camera_el = angles(camera_origin, attitude, target_position)
            target_range = float(np.linalg.norm(target_position - sensor_origin))
            # Compare against the target's actual oriented central 0.47×0.47×0.11 m
            # collision box. The margin covers 2 cm range noise and up to 0.1 s pairing.
            relative = (points - target_position) @ rotation(target)
            near = np.all(np.abs(relative) <= np.array([0.325, 0.325, 0.105]), axis=1)
            ranges = np.linalg.norm(points - sensor_origin, axis=1)
            hits = points[near & (ranges >= 0.1) & (ranges <= 10.0)]
            camera_stamp, seq = nearest(cameras, camera_stamps, stamp)
            row = dict(stamp=stamp, model_stamp=model_stamp, camera_stamp=camera_stamp,
                       target=target_position.tolist(), radar_origin=sensor_origin.tolist(),
                       observer=base_position.tolist(), finite_points=len(points),
                       target_box_points=len(hits), radar_target_range_m=target_range,
                       radar_target_angles_deg=[radar_az, radar_el],
                       camera_target_angles_deg=[camera_az, camera_el],
                       observer_truth_error_m=float(np.linalg.norm(base_position - xyz(observer.position))),
                       pillar_models=[name for name in model.name if "pillar" in name])
            if total_check:
                # The generated 640x480, 60 degree camera has a 46.83 degree vertical FOV.
                camera_half_vertical = math.degrees(math.atan(math.tan(math.pi / 6) * 480 / 640))
                row.update(camera_green_pixels=green_pixels[camera_stamp],
                           camera_time_paired=abs(camera_stamp - stamp) <= 0.10,
                           camera_center_in_fov=abs(camera_az) <= 30 and abs(camera_el) <= camera_half_vertical,
                           radar_center_in_fov=abs(radar_az) <= 45 and abs(radar_el) <= 10,
                           radar_center_in_range=0.1 <= target_range <= 10,
                           observer_yaw_rad=math.atan2(attitude[1, 0], attitude[0, 0]))
            rows.append(row)
            if len(hits) >= 4 and abs(camera_stamp - stamp) <= 0.10:
                # Keep well-populated examples at distinct observer positions.
                key = tuple(np.round(base_position / 0.4).astype(int))
                if key not in examples or len(hits) > examples[key][0]["target_box_points"]:
                    examples[key] = (row, seq, points, hits)
            if (not len(hits) and abs(camera_stamp - stamp) <= 0.10
                    and (abs(radar_az) > 55 or abs(radar_el) > 20)
                    and (abs(camera_az) > 40 or abs(camera_el) > 34)):
                examples.setdefault("outside_both", (row, seq, points, hits))
        chosen = {}
        for index, (row, seq, points, hits) in enumerate(examples.values()):
            name = f"sample-{index:02d}"
            row["file"] = name
            chosen[(row["camera_stamp"], seq)] = name
            np.savez_compressed(output / f"{name}.npz", world_xyz=points, target_box_xyz=hits)
        for _, msg, stamp in bag.read_messages(topics=["/camera/image_raw"]):
            name = chosen.pop((stamp.to_sec(), msg.header.seq), None)
            if name and not cv2.imwrite(str(output / f"{name}.png"), bridge.imgmsg_to_cv2(msg, "bgr8")):
                raise RuntimeError(f"could not export {name}")
            if not chosen:
                break
    result = dict(camera_samples=len(cameras), cloud_samples=len(clouds), pairs=rows)
    if total_check:
        target = np.array([xyz(msg.pose[msg.name.index("target_uav")].position) for _, msg in models])
        result.update(
            model_names=sorted({name for _, msg in models for name in msg.name}),
            model_pairs=len(models), radar_frame_ids=sorted(frame_ids),
            target_min_xyz_m=target.min(axis=0).tolist(), target_max_xyz_m=target.max(axis=0).tolist(),
            camera_green_frames=sum(pixels >= 4 for pixels in green_pixels.values()),
        )
    (run / "position-sensors.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--total-check", action="store_true", help="Audit visible green target and sensor coverage")
    args = parser.parse_args()
    inspect(args.run, args.total_check)
