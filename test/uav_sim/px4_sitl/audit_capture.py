#!/usr/bin/env python3
"""Read original capture files and summarize flight, timing, and geometric radar evidence."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import statistics

import cv2
import numpy as np


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def extrema(values):
    values = list(values)
    return [min(values), max(values)] if values else None


def resources(run, begin, end):
    by_pid = {}
    trace = run / "process-resources.jsonl"
    if not trace.exists():
        return []
    for sample in read_jsonl(trace):
        if not begin <= sample["wall"] <= end:
            continue
        for proc in sample["processes"]:
            by_pid.setdefault(proc["pid"], []).append((sample["wall"], proc))
    result = []
    for pid, samples in by_pid.items():
        first, last = samples[0], samples[-1]
        if len(samples) < 2:
            continue
        result.append(dict(name=first[1]["name"], pid=pid,
                           cpu_percent=(last[1]["cpu_ticks"] - first[1]["cpu_ticks"]) * 100
                           / (os.sysconf("SC_CLK_TCK") * (last[0] - first[0])),
                           peak_rss_mib=max(p["rss_pages"] for _, p in samples)
                           * os.sysconf("SC_PAGE_SIZE") / 2**20))
    return sorted(result, key=lambda row: row["cpu_percent"], reverse=True)


def audit(path):
    config = json.loads((path / "configuration.json").read_text())
    run = Path(config["run_dir"])
    portable_run = path.parent / "run-evidence" / run.name
    if portable_run.is_dir():
        run = portable_run
    result = json.loads((path / "result.json").read_text())
    frames = json.loads((path / "frames.json").read_text())
    radar = read_jsonl(path / "radar.jsonl")
    radar_paths = {row["path"]: row for row in radar}
    if len(radar_paths) != len(radar):
        raise ValueError(f"{path}: duplicate radar files in the index")
    issues = []
    if frames != read_jsonl(path / "frames.jsonl"):
        issues.append("JSON and JSONL image manifests differ")
    if set(radar_paths) != {file.name for file in path.glob("radar-*.npz")}:
        issues.append("radar files and manifest differ")
    if {frame["image"] for frame in frames} != {file.name for file in path.glob("frame-*.png")}:
        issues.append("PNG files and manifest differ")
    for row in radar:
        with np.load(path / row["path"], allow_pickle=False) as scan:
            points = scan["xyz_world"]
            mask = scan["target_box_match"]
            if (points.shape != (row["valid_points"], 3) or not np.isfinite(points).all()
                    or mask.shape != (len(points),) or mask.sum() != row["target_matched_points"]
                    or row["frame"] != "world"):
                issues.append(f"malformed radar scan {row['path']}")

    stamps = []
    delays = []
    hashes = set()
    center_errors = []
    bbox_heights = []
    rate = config["capture_rate_hz"]
    for n, frame in enumerate(frames, start=1):
        stamp = frame["image_stamp_ns"]
        planned = round(config["capture_start_sim"] * 10**9) + round((n - 1) * 10**9 / rate)
        if (frame["sequence"] != n or frame["scene_id"] != config["scene_id"]
                or planned != frame["planned_sim_ns"] or not planned <= stamp < planned + 10**9 / rate
                or abs(stamp - frame["truth_stamp_ns"]) > 100_000_000):
            issues.append(f"frame {n} invalid sequence, time slot or pose pairing")
        stamps.append(stamp)
        delays.append((stamp - planned) / 10**9)
        image = path / frame["image"]
        image_hash = hashlib.sha256(image.read_bytes()).hexdigest()
        if "repeated_png" in frame and frame["repeated_png"] != (image_hash in hashes):
            issues.append(f"frame {n} invalid repeated-content flag")
        hashes.add(image_hash)
        bbox = frame["green_bbox_xyxy"]
        if bbox:
            bbox_heights.append(bbox[3] - bbox[1] + 1)
            x, y = frame["projected_center_px"]
            if x is not None:
                center_errors.append(math.hypot((bbox[0] + bbox[2]) / 2 - x,
                                                (bbox[1] + bbox[3]) / 2 - y))
        camera = frame["camera"]
        if "camera_config" in config:
            expected = config["camera_config"]
            focal = expected["width"] / (2 * math.tan(expected["horizontal_fov_rad"] / 2))
            if (any(camera[key] != value for key, value in expected.items())
                    or camera["profile"] != config["camera_profile"]
                    or not np.allclose([camera["K"][0], camera["K"][4]], focal, rtol=1e-5)
                    or not np.allclose(np.asarray(camera["P"]).reshape(3, 4)[:, :3].ravel(),
                                       camera["K"])):
                issues.append(f"frame {n} invalid camera calibration")
        pixels = cv2.imread(str(image), cv2.IMREAD_UNCHANGED)
        if (pixels is None or pixels.shape != (frame["camera"]["height"], frame["camera"]["width"], 3)
                or image_hash != frame["sha256"]):
            issues.append(f"frame {n} readback, dimensions or SHA-256 mismatch")
        if frame["radar_file"]:
            paired = radar_paths[frame["radar_file"]]
            if frame["radar_delta_ns"] != paired["stamp_ns"] - stamp or abs(frame["radar_delta_ns"]) > 320_000_000:
                issues.append(f"frame {n} invalid radar pairing")
        elif frame["radar_status"] != "unmatched":
            issues.append(f"frame {n} missing radar pairing status")
    if any(a >= b for a, b in zip(stamps, stamps[1:])):
        issues.append("non-increasing camera timestamps")
    if len(frames) != config["capture_count"] or result["status"] != "passed":
        issues.append(f"capture incomplete ({result['status']})")

    graph_path = run / "capture-graph.json"
    flight_log = (run / "flight.log").read_text()
    landed = "PX4 confirms on ground and disarmed" in flight_log
    if not landed:
        issues.append("PX4 did not confirm landed and disarmed")
    with (run / "flight.csv").open(newline="") as telemetry:
        flight = [row for row in csv.DictReader(telemetry) if row["phase"] == "CAPTURE_HOLD"
                  and stamps and stamps[0] / 10**9 <= float(row["sim"]) <= stamps[-1] / 10**9]
    flight_rtf = None
    runtime = []
    if len(flight) >= 2:
        begin, end = float(flight[0]["wall"]), float(flight[-1]["wall"])
        flight_rtf = (float(flight[-1]["sim"]) - float(flight[0]["sim"])) / (end - begin)
        runtime = resources(run, begin, end)
        if any(row["mode"] != "OFFBOARD" or row["armed"] != "True" or row["valid"] != "True" for row in flight):
            issues.append("invalid OFFBOARD state during sampled capture")
    duration_sim = (radar[-1]["stamp_ns"] - radar[0]["stamp_ns"]) / 10**9 if len(radar) > 1 else None
    duration_wall = radar[-1]["wall_monotonic_s"] - radar[0]["wall_monotonic_s"] if len(radar) > 1 else None
    hits = [r for r in radar if r["target_matched_points"]]
    representative = max(frames, key=lambda row: row["green_pixels"]) if frames else None
    return dict(scene=config["scene_id"], data=str(path), run=str(run), config=config["scene"],
                expected=config["capture_count"], frames=len(frames), unique_pngs=len(hashes),
                camera_profile=config.get("camera_profile"), camera_config=config.get("camera_config"),
                ready_at_sim_s=result["ready_at_sim_ns"]/10**9 if result.get("ready_at_sim_ns") else None,
                target_view_deg=extrema(f["target_view_deg"] for f in frames if "target_view_deg" in f),
                measured_green_bbox_height_px=extrema(bbox_heights),
                projected_to_bbox_center_px=extrema(center_errors),
                radar_pair_abs_dt_s=extrema(abs(f["radar_delta_ns"])/10**9
                                            for f in frames if f["radar_delta_ns"] is not None),
                identical_candidates_skipped=result.get("skipped_identical", 0),
                first_plan_s=frames[0]["planned_sim_ns"]/10**9 if frames else None,
                first_frame_s=stamps[0]/10**9 if stamps else None,
                last_frame_s=stamps[-1]/10**9 if stamps else None,
                frame_rate_sim_hz=(len(stamps)-1)*10**9/(stamps[-1]-stamps[0]) if len(stamps)>1 else None,
                slot_delay_s=extrema(delays), actual_separation_m=extrema(frame["distance_m"] for frame in frames),
                actual_bearing_deg=extrema(frame["world_bearing_deg"] for frame in frames),
                actual_body_bearing_deg=extrema(frame["body_bearing_deg"] for frame in frames),
                actual_elevation_deg=extrema(frame["body_elevation_deg"] for frame in frames),
                max_pose_dt_s=max((abs(f["truth_stamp_ns"]-f["image_stamp_ns"])/10**9 for f in frames), default=None),
                radar_unmatched=sum(frame["radar_file"] is None for frame in frames),
                radar_scans=len(radar), radar_hit_frames=len(hits),
                radar_sensor_distance_m=extrema(row["actual_sensor_target_distance_m"] for row in radar),
                radar_hit_distance_m=extrema(row["actual_sensor_target_distance_m"] for row in hits),
                radar_hit_point_range_m=extrema(value for row in hits for value in row["matched_range_m"]),
                radar_matched_points_per_hit=extrema(row["target_matched_points"] for row in hits),
                radar_hz_sim=(len(radar)-1)/duration_sim if duration_sim else None,
                radar_hit_hz_sim=len(hits)/len(radar)*(len(radar)-1)/duration_sim if duration_sim else None,
                radar_hz_wall=(len(radar)-1)/duration_wall if duration_wall else None,
                radar_hit_hz_wall=len(hits)/len(radar)*(len(radar)-1)/duration_wall if duration_wall else None,
                radar_world_pose_error_m=extrema(row["scan_observer_truth_error_m"] for row in radar
                                               if row.get("scan_observer_truth_error_m") is not None),
                labels=dict(Counter(frame["label"] for frame in frames)),
                projected_body_width_px=extrema(frame["projected_body_width_px"] for frame in frames
                                                if frame["projected_body_width_px"] is not None),
                measured_green_bbox_width_px=extrema(frame["green_bbox_xyxy"][2]-frame["green_bbox_xyxy"][0]+1
                                                     for frame in frames if frame["green_bbox_xyxy"]),
                median_green_pixels=statistics.median(f["green_pixels"] for f in frames) if frames else None,
                hold_peak_m=result["peak_hold_error_m"], rtf=flight_rtf, resources=runtime,
                landed=landed, graph=json.loads(graph_path.read_text()) if graph_path.exists() else None,
                representative_image=representative["image"] if representative else None,
                issues=issues)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--json-output", type=Path)
    parser.add_argument("--selected-index", type=Path,
                        help="Write an index of audited frames, with paths relative to the dataset root")
    args = parser.parse_args()
    path = args.dataset.resolve()
    batch = path / "batch.jsonl"
    if batch.exists():
        index = list({row["scene_id"]: row for row in read_jsonl(batch)}.values())
        folders = [path / row.get("directory", row["scene_id"]) for row in index]
    else:
        index = []
        folders = [path]
    records = [audit(folder) for folder in folders if (folder / "result.json").is_file()]
    absent = [str(folder) for folder in folders if not (folder / "result.json").is_file()]
    plan = path / "batch-plan.json"
    if batch.exists() and plan.exists():
        expected = json.loads(plan.read_text())["scenarios"]["scenes"]
        absent.extend(scene for scene in expected if scene not in {row["scene_id"] for row in index})
    digests = Counter(frame["sha256"] for row in records
                      for frame in json.loads((Path(row["data"]) / "frames.json").read_text()))
    duplicate_pngs = sum(count - 1 for count in digests.values())
    output = dict(scenes=records, missing_runs=absent, batch_exit_codes=index,
                  unique_pngs=len(digests), duplicate_pngs=duplicate_pngs)
    content = json.dumps(output, ensure_ascii=False, indent=2, allow_nan=False)
    if args.json_output:
        args.json_output.write_text(content + "\n")
    else:
        print(content)
    failed = (not records or bool(absent) or any(row["issues"] for row in records)
              or any(row["exit_code"] for row in index))
    if args.selected_index and not failed:
        with args.selected_index.open("x") as output_index:
            for record in records:
                folder = Path(record["data"])
                for frame in read_jsonl(folder / "frames.jsonl"):
                    row = dict(scene_id=record["scene"], sequence=frame["sequence"],
                               image_stamp_ns=frame["image_stamp_ns"],
                               manifest=(folder / "frames.jsonl").relative_to(path).as_posix(),
                               image=(folder / frame["image"]).relative_to(path).as_posix(),
                               sha256=frame["sha256"])
                    output_index.write(json.dumps(row) + "\n")
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
