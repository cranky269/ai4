#!/usr/bin/env python3
"""Plot startup convergence and the hold peak on the PX4 simulation clock."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

from audit_position import audit, timestamps


def height_aids(axis, baro, gnss, bias, start, end):
    for aid, name in ((baro, "Barometer"), (gnss, "GNSS")):
        sample = aid["timestamp_sample"] * 1e-6
        used = (sample >= start) & (sample <= end)
        axis.plot(sample[used], -aid["innovation"][used], label=f"{name} innovation (up)")
    stamp = timestamps(bias)
    used = (stamp >= start) & (stamp <= end)
    if np.any(used):
        value = bias["bias"][used]
        axis.plot(stamp[used], value - value[0], label="Barometer bias change (PX4 sign)")


def windowed(axis, data, values, start, end, label):
    stamp = timestamps(data)
    used = (stamp >= start) & (stamp <= end)
    axis.plot(stamp[used], values[used], label=label)


def plot(run, output):
    rows = [json.loads(line) for line in (run / "position-telemetry.jsonl").read_text().splitlines()]
    names = ["vehicle_local_position", "vehicle_local_position_setpoint",
             "estimator_aid_src_baro_hgt", "estimator_aid_src_gnss_hgt",
             "estimator_baro_bias", "control_allocator_status"]
    log = ULog(str(next(run.rglob("*.ulg"))), message_name_filter_list=names)
    local, control, baro, gnss, bias, allocator = [log.get_dataset(name).data for name in names]
    locked = next(row for row in rows if row["world_estimate"] is not None)
    origin = np.subtract(locked["world_estimate"], locked["raw_local"])
    armed = next(row["sim"] for row in rows if row["armed"])
    lift = next((r["gazebo_sim"] for r in rows if r["armed"] and r["gazebo"]
                 and r["gazebo"][2] - locked["gazebo"][2] > 0.07), armed)
    end = max(armed + 6, lift + 3)
    axes = plt.subplots(3, 1, sharex=True, figsize=(11, 8))[1]
    valid = [r for r in rows if r["sim"] <= end and r["raw_local"] and r["gazebo"]]
    axes[0].plot([r["gazebo_sim"] for r in valid], [r["gazebo"][2] for r in valid], label="Gazebo")
    axes[0].plot([r["pose_stamp"] for r in valid], [r["raw_local"][2] + origin[2] for r in valid],
                 ".", label="MAVROS with frozen translation")
    windowed(axes[0], local, origin[2] - local["z"], 0, end, "PX4 EKF")
    for aid, name in ((baro, "Barometer"), (gnss, "GNSS")):
        sample = aid["timestamp_sample"] * 1e-6
        used = (sample > 0) & (sample <= end)
        axes[1].plot(sample[used], origin[2] - aid["observation"][used], label=name)
    height_aids(axes[2], baro, gnss, bias, 0, end)
    for axis in axes[1:]:
        axis.set_yscale("symlog", linthresh=.25)
    for axis, label in zip(axes, ("Height (m)", "EKF observation (m)", "Innovation / bias (m)")):
        axis.set_ylabel(label)
        axis.axvline(locked["sim"], color="k", linestyle=":", label="Freeze first observed")
        axis.axvline(armed, color="grey", linestyle="--", label="Arm first observed")
        axis.axvline(lift, color="tab:purple", linestyle="-.", label="Lift first observed")
        resets = timestamps(local)[np.flatnonzero(np.diff(local["z_reset_counter"])) + 1]
        for index, reset in enumerate(resets[resets <= end]):
            axis.axvline(reset, color="tab:red", alpha=.5,
                         label="EKF Z reset" if index == 0 else None)
        axis.legend(loc="best")
    axes[0].set_xlim(0, end)
    axes[-1].set_xlabel("Simulation time (s)")
    axes[0].figure.tight_layout()
    axes[0].figure.savefig(output / f"{run.name}-startup.png")
    plt.close(axes[0].figure)

    previous = [r for r in valid if locked["sim"] <= r["gazebo_sim"] < armed]
    if previous:
        state = np.array([r["raw_local"] for r in previous])
        actual = np.array([r["gazebo"] for r in previous])
        print(run.name, "freeze/arm", locked["sim"], armed, "stationary EKF span ENU",
              np.ptp(state, axis=0), "Gazebo span", np.ptp(actual, axis=0))
    if not any(r["phase"] == "FIXED_HOLD" for r in rows):
        return
    result = audit(run)
    peak = result["target_peak_sim_s"]
    hold = [r for r in rows if r["phase"] == "FIXED_HOLD" and abs(r["gazebo_sim"] - peak) <= 5]
    score = run / "position-hold-truth.jsonl"
    if score.exists():
        points = [json.loads(line) for line in score.open()]
        dense = [(sim, position[2]) for _, sim, position in points if abs(sim - peak) <= 5]
        t, z = np.array(dense).T
    else:
        t = np.array([r["gazebo_sim"] for r in hold])
        z = np.array([r["gazebo"][2] for r in hold])
    target = hold[0]["world_goal"][2]
    est = np.interp(t, timestamps(local), origin[2] - local["z"])
    truth_velocity = [r["gazebo_velocity"][2] for r in hold]
    start, end = peak - 5, peak + 5
    axes = plt.subplots(4, 1, sharex=True, figsize=(11, 9))[1]
    axes[0].plot(t, z - target, label="Actual − target")
    axes[0].plot(t, z - est, label="Actual − estimate")
    axes[0].plot(t, est - target, label="Estimate − target")
    axes[1].plot([r["gazebo_sim"] for r in hold], truth_velocity, label="Gazebo vz")
    windowed(axes[1], local, -local["vz"], start, end, "EKF vz")
    windowed(axes[1], control, -control["vz"], start, end, "Velocity target")
    windowed(axes[2], control, -control["thrust[2]"], start, end, "Vertical thrust (up)")
    windowed(axes[2], allocator, 1 - allocator["thrust_setpoint_achieved"], start, end,
             "Unachieved thrust")
    height_aids(axes[3], baro, gnss, bias, start, end)
    for axis, label in zip(axes, ("Height error (m)", "Speed (m/s)", "Normalized thrust", "EKF (m)")):
        axis.set_ylabel(label)
        axis.axvline(peak, color="k", linestyle=":")
        axis.legend(loc="best")
    axes[0].set_xlim(start, end)
    axes[-1].set_xlabel("Simulation time (s)")
    axes[0].figure.tight_layout()
    axes[0].figure.savefig(output / f"{run.name}-hold-peak.png")
    plt.close(axes[0].figure)
    for key in ("peak_truth_minus_target", "peak_estimate_minus_truth", "peak_estimate_minus_target"):
        print(run.name, key, result[key])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for directory in args.run:
        plot(directory, args.output)
