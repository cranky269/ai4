#!/usr/bin/env python3
"""Reconcile M0 ROS observations with PX4 ULog on the simulator clock."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from pyulog import ULog


def timestamps(data):
    return data["timestamp"] / 1e6


def enu(data):
    return np.column_stack((data["y"], data["x"], -data["z"]))


def interpolate(stamps, data, values):
    time = timestamps(data)
    if stamps.min() < time[0] or stamps.max() > time[-1]:
        raise ValueError("pairing requires ULog coverage at both ends")
    return np.column_stack([np.interp(stamps, time, axis) for axis in values.T])


def metrics(error):
    norm = np.linalg.norm(error, axis=1)
    return dict(mean_xyz=error.mean(axis=0).tolist(), min_xyz=error.min(axis=0).tolist(),
                max_xyz=error.max(axis=0).tolist(), peak=float(norm.max()),
                rms=float(np.sqrt(np.mean(norm ** 2))))


def classic_global_truth(data):
    """Invert the Classic ground-truth plugin's small-area projection."""
    latitude, longitude = np.radians((47.397742, 8.545594))
    radius = 6353000.0
    lat, lon = np.radians(data["lat"]), np.radians(data["lon"])
    north = radius * (lat - latitude)
    east = radius * np.cos(latitude) * (lon - longitude)
    return np.column_stack((east, north, data["alt"] - 488.0))


def scored_summary(scored, local, translation, goal):
    sim = np.array([entry[1] for entry in scored])
    elapsed = sim - sim[0]
    actual = np.array([entry[2] for entry in scored])
    estimated = interpolate(sim, local, enu(local)) + translation
    errors = (actual - goal, actual - estimated, estimated - goal)
    minute = (elapsed / 60).astype(int)
    trend = np.polyfit(elapsed, actual, 1)[0] if elapsed[-1] > 0 else np.zeros(3)
    result = dict(
        trend_xyz_m_per_sim_min=(60 * trend).tolist(),
        net_xyz_m=(actual[-1] - actual[0]).tolist(), samples=len(scored),
        full_interval=dict(zip(("target", "estimator", "tracking"), map(metrics, errors))),
        per_minute=[],
    )
    for index in np.unique(minute):
        selected = minute == index
        result["per_minute"].append(dict(
            minute=int(index) + 1, start_sim_s=float(elapsed[selected][0]),
            end_sim_s=float(elapsed[selected][-1]), samples=int(selected.sum()),
            **dict(zip(("target", "estimator", "tracking"),
                       (metrics(error[selected]) for error in errors))),
        ))
    return result


def audit(run):
    path, = run.rglob("*.ulg")
    topics = ["vehicle_local_position", "vehicle_local_position_groundtruth",
              "vehicle_global_position_groundtruth", "trajectory_setpoint",
              "vehicle_gps_position", "vehicle_air_data", "estimator_status_flags",
              "estimator_aid_src_baro_hgt", "estimator_aid_src_gnss_hgt",
              "actuator_outputs_sim", "actuator_motors"]
    ulog = ULog(str(path), message_name_filter_list=topics)
    dataset = lambda name: ulog.get_dataset(name).data
    local, truth = dataset("vehicle_local_position"), dataset("vehicle_local_position_groundtruth")
    setpoint = dataset("trajectory_setpoint")
    gps = dataset("vehicle_gps_position")
    world = ET.parse(str(run / "px4.world"))
    spawn = np.fromstring(world.findtext(".//model[@name='static_uav']/pose"), sep=" ")[:3]
    rows = [json.loads(line) for line in (run / "position-telemetry.jsonl").read_text().splitlines()]
    hold = [row for row in rows if row["phase"] == "FIXED_HOLD"]
    if len(hold) < 2:
        raise ValueError("run does not contain fixed-hold telemetry")
    field = lambda name: np.array([row[name] for row in hold])
    truth_xyz, estimate, goal = field("gazebo"), field("world_estimate"), field("world_goal")
    local_goal = field("received_local_goal")
    pose_time, truth_time = field("pose_stamp"), field("gazebo_sim")
    transform = estimate - field("raw_local")

    score_path = run / "position-hold-truth.jsonl"
    if score_path.exists():
        scored = [json.loads(line) for line in score_path.read_text().splitlines()]
        start, end = scored[0][1], scored[-1][1]
    else:
        start, end = truth_time[0], truth_time[-1]

    truth_values = enu(truth) + spawn
    truth_source = "vehicle_local_position_groundtruth"
    # Upstream SimulatorMavlink sometimes receives an initial (0, 0, 0) HIL
    # ground-truth packet and latches it as its local logging origin.
    if truth["ref_lat"][0] == 0 and truth["ref_lon"][0] == 0:
        truth_source = "vehicle_global_position_groundtruth"
        truth = dataset(truth_source)
        truth_values = classic_global_truth(truth)
    pair_error = metrics(interpolate(truth_time, truth, truth_values) - truth_xyz)["peak"]
    if pair_error > 0.04:
        raise ValueError(f"ULog truth disagrees with Gazebo by {pair_error:.3f} m; check its origin")
    dense_mask = (timestamps(truth) >= start) & (timestamps(truth) <= end)
    dense_time = timestamps(truth)[dense_mask]
    dense_truth = truth_values[dense_mask]
    dense_estimate = interpolate(dense_time, local, enu(local)) + transform[0]
    setpoint_time = timestamps(setpoint)
    wire = np.column_stack((setpoint["position[1]"], setpoint["position[0]"],
                            -setpoint["position[2]"]))
    command_index = np.searchsorted(setpoint_time, dense_time, side="right") - 1
    if command_index.min() < 0:
        raise ValueError("ULog trajectory_setpoint does not cover start of hold")
    active_wire = wire[command_index]
    waypoint_wire = []
    for index in range(5):
        phase = [row for row in rows if row["phase"] == f"WAYPOINT_{index}"
                 and row["world_goal"] is not None]
        if phase:
            sample = phase[-1]
            wire_index = np.searchsorted(setpoint_time, sample["sim"], side="right") - 1
            if wire_index >= 0:
                goal_world = wire[wire_index] + transform[0]
                waypoint_wire.append(dict(index=index, requested=sample["world_goal"],
                                          px4_world=goal_world.tolist(), sim_s=sample["sim"],
                                          error_m=float(np.linalg.norm(goal_world - sample["world_goal"]))))

    source_metrics = {}
    for name in ("baro", "gnss"):
        aid = dataset(f"estimator_aid_src_{name}_hgt")
        sample_time = aid["timestamp_sample"] / 1e6
        mask = (sample_time >= start) & (sample_time <= end)
        fused = mask & (aid["fused"] != 0)
        matched = interpolate(sample_time[fused], truth, truth_values)[:, 2]
        residual = aid["observation"][fused] + matched
        source_metrics[name] = dict(samples=int(mask.sum()), fused=int(fused.sum()),
                                    observation_variance=float(np.median(aid["observation_variance"][fused])),
                                    truth_referenced_bias_m=float(residual.mean()),
                                    truth_referenced_std_m=float(residual.std()))
    air = dataset("vehicle_air_data")
    air_time = air["timestamp_sample"] / 1e6
    air_mask = (air_time >= start) & (air_time <= end)
    source_metrics["baro"]["raw_altitude_residual_std_m"] = float(np.std(
        air["baro_alt_meter"][air_mask] - interpolate(air_time[air_mask], truth, truth_values)[:, 2]))
    gps_time = timestamps(gps)  # This SITL HIL receiver leaves timestamp_sample at zero.
    gps_mask = (gps_time >= start) & (gps_time <= end)
    gps_altitude = gps["alt"][gps_mask] * .001
    source_metrics["gnss"]["raw_altitude_residual_std_m"] = float(np.std(
        gps_altitude - interpolate(gps_time[gps_mask], truth, truth_values)[:, 2]))
    align = [row for row in rows if row["phase"] == "ALIGN"]
    airborne = [row for row in rows if row["armed"]]
    flags = dataset("estimator_status_flags")
    state_changes = {}
    for key in ("cs_baro_hgt", "cs_gps_hgt", "cs_gnd_effect"):
        indices = np.flatnonzero(np.diff(flags[key])) + 1
        state_changes[key] = [[float(timestamps(flags)[i]), bool(flags[key][i])] for i in indices]
    effect_window = state_changes["cs_gnd_effect"][:2]
    ground_effect = None
    if len(effect_window) == 2 and effect_window[0][1] and not effect_window[1][1]:
        begin, finish = effect_window[0][0], effect_window[1][0]
        baro = dataset("estimator_aid_src_baro_hgt")
        baro_time = baro["timestamp_sample"] / 1e6
        raw_residual = air["baro_alt_meter"][(air_time >= begin - 5) & (air_time < finish)]
        selected_time = air_time[(air_time >= begin - 5) & (air_time < finish)]
        raw_residual -= interpolate(selected_time, truth, truth_values)[:, 2]
        active = (baro_time >= begin) & (baro_time < finish)
        ground_effect = dict(
            sim_s=[begin, finish], baro_samples=int(active.sum()),
            zero_baro_innovations=int(np.count_nonzero(baro["innovation"][active] == 0)),
            pre_raw_baro_mean=float(raw_residual[selected_time < begin].mean()),
            active_raw_baro_mean=float(raw_residual[selected_time >= begin].mean()),
            active_raw_baro_std=float(raw_residual[selected_time >= begin].std()),
        )
    reset = {}
    for key in ("xy_reset_counter", "z_reset_counter", "heading_reset_counter"):
        changes = np.flatnonzero(np.diff(local[key])) + 1
        reset[key] = timestamps(local)[changes].tolist()

    motor_outputs = None
    available = {entry.name for entry in ulog.data_list}
    motor_topic = "actuator_outputs_sim" if "actuator_outputs_sim" in available else "actuator_motors"
    if motor_topic in available:
        outputs = dataset(motor_topic)
        motors = (timestamps(outputs) >= start) & (timestamps(outputs) <= end)
        if np.any(motors):
            channel_prefix = "output" if motor_topic == "actuator_outputs_sim" else "control"
            channels = np.column_stack([outputs[f"{channel_prefix}[{i}]"][motors] for i in range(4)])
            motor_outputs = dict(topic=motor_topic, samples=len(channels), min=channels.min(axis=0).tolist(),
                                 max=channels.max(axis=0).tolist())

    peak_index = np.argmax(np.linalg.norm(dense_truth - goal[0], axis=1))
    scored_peak = None
    scored_errors = None
    if score_path.exists():
        wall, sim, actual = max(scored, key=lambda row: np.linalg.norm(np.subtract(row[2], goal[0])))
        stamp = np.array([sim])
        actual = np.array(actual)
        if timestamps(local)[0] <= sim <= timestamps(local)[-1]:
            estimated = interpolate(stamp, local, enu(local))[0] + transform[0]
            scored_peak = dict(sim_s=sim, wall=wall, truth_minus_target=(actual - goal[0]).tolist(),
                               truth_minus_estimate=(actual - estimated).tolist(),
                               estimate_minus_target=(estimated - goal[0]).tolist())
        if timestamps(local)[0] <= start < end <= timestamps(local)[-1]:
            scored_errors = scored_summary(scored, local, transform[0], goal[0])
    return dict(
        params={key: value for key, value in ulog.initial_parameters.items()
                if key in ("EKF2_HGT_REF", "EKF2_BARO_CTRL", "EKF2_GPS_CTRL", "EKF2_BARO_NOISE",
                           "EKF2_GPS_P_NOISE", "EKF2_GPS_DELAY", "EKF2_GND_EFF_DZ")},
        gazebo_scored_peak=scored_peak,
        gazebo_scored_errors=scored_errors,
        waypoint_wire=waypoint_wire,
        gps_reported_epv_m=np.unique(gps["epv"][gps_mask]).tolist(),
        px4_hold_yaw_ned_rad=np.unique(setpoint["yaw"][command_index]).tolist(),
        px4_hold_sim_motor_outputs=motor_outputs,
        ulog_dropouts_ms=[dropout.duration for dropout in ulog.dropouts],
        resets_sim_s=reset, height_fusion_changes=state_changes,
        takeoff_ground_effect=ground_effect,
        alignment_observed_sim_s=[align[0]["sim"], align[-1]["sim"]],
        armed_first_observed_sim_s=airborne[0]["sim"],
        origin_altitude_amsl_m=float(local["ref_alt"][-1]),
        hold_interval_sim_s=[start, end], source_metrics=source_metrics,
        alignment_world_local=transform[0].tolist(),
        alignment_variation_m=metrics(transform - transform[0])["peak"],
        ros_goal_mapping_error_m=metrics(local_goal + transform[0] - goal)["peak"],
        px4_goal_mapping_error_m=metrics(active_wire + transform[0] - goal[0])["peak"],
        ros_estimate_ulog_pair_error_m=metrics(
            interpolate(pose_time, local, enu(local)) - field("raw_local"))["peak"],
        ros_gazebo_ulog_pair_error_m=pair_error, ulog_truth_topic=truth_source,
        ros_estimate_truth_max_stamp_skew_s=float(np.max(np.abs(pose_time - truth_time))),
        ros_snapshot_truth_max_gap_s=float(np.max(np.diff(truth_time))),
        ulog_truth_max_gap_s=float(np.max(np.diff(dense_time))),
        target_error=metrics(dense_truth - goal[0]),
        estimator_error=metrics(dense_estimate - dense_truth),
        tracking_error=metrics(dense_estimate - goal[0]),
        target_peak_sim_s=float(dense_time[peak_index]),
        peak_truth_minus_target=(dense_truth[peak_index] - goal[0]).tolist(),
        peak_estimate_minus_truth=(dense_estimate[peak_index] - dense_truth[peak_index]).tolist(),
        peak_estimate_minus_target=(dense_estimate[peak_index] - goal[0]).tolist(),
        from_first_peak_m=metrics(dense_truth - dense_truth[0])["peak"],
        sampled_target_error=metrics(truth_xyz - goal),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    (args.run / "position-audit.json").write_text(json.dumps(audit(args.run), indent=2) + "\n")
