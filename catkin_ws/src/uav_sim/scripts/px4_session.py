#!/usr/bin/env python3
"""Own one isolated simulation run, including graceful landing before process teardown."""
import argparse
import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from prepare_px4_scene import generate
from build_px4_gnss_plugin import PLUGIN, VERTICAL_ACCURACY_M, build_overlay


def position_test_startup(build, run, ground_effect_dz, baro_noise, gnss_epv=None):
    """Apply the Classic Iris test calibration before EKF2 starts."""
    if ground_effect_dz is None and baro_noise is None and gnss_epv is None:
        return []
    source = build / "etc/init.d-posix/rcS"
    startup = source.read_text()
    anchor = "\n. px4-rc.params\n"
    if startup.count(anchor) != 1:
        raise RuntimeError(f"unexpected PX4 v1.14.0 startup layout: {source}")
    settings = []
    if ground_effect_dz is not None:
        settings.append(f"param set EKF2_GND_EFF_DZ {ground_effect_dz} || exit 1")
    if baro_noise is not None:
        settings.append(f"param set EKF2_BARO_NOISE {baro_noise} || exit 1")
    if gnss_epv is not None:
        # GNSS height has a floor of 1.5 * EKF2_GPS_P_NOISE in v1.14.
        # Classic's unchanged horizontal accuracy (1 m) still sets XY variance.
        settings.append(f"param set EKF2_GPS_P_NOISE {gnss_epv / 1.5:.6f} || exit 1")
    script = run / "px4-position-test.rcS"
    script.write_text(startup.replace(anchor, anchor + "\n".join(settings) + "\n"))
    return ["-s", str(script)]


def check_ports():
    for kind, ports in ((socket.SOCK_STREAM, (11357, 11358, 4560)),
                        (socket.SOCK_DGRAM, (14540, 14580, 18570, 14280, 13030))):
        for port in ports:
            with socket.socket(socket.AF_INET, kind) as probe:
                probe.bind(("0.0.0.0", port))


def stop_group(child):
    for sig, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 4), (signal.SIGKILL, 4)):
        try:
            os.killpg(child.pid, sig)
        except ProcessLookupError:
            break
        try:
            child.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        try:
            os.killpg(child.pid, 0)
        except ProcessLookupError:
            break
    child.wait(timeout=4)


def process_sample(children):
    """Read CPU ticks, RSS and scheduler wait for the run's process trees."""
    pending = [child.pid for child in children]
    records = []
    while pending:
        pid = pending.pop()
        proc = Path(f"/proc/{pid}")
        try:
            raw = (proc / "stat").read_text()
            name, fields = raw.rsplit(")", 1)
            stat = fields.split()
            pending.extend(map(int, (proc / f"task/{pid}/children").read_text().split()))
            records.append(dict(pid=pid, name=name.split("(", 1)[1], state=stat[0],
                                cpu_ticks=int(stat[11]) + int(stat[12]), rss_pages=int(stat[21]),
                                scheduler_ns=(proc / "schedstat").read_text().split()))
        except (OSError, ProcessLookupError):
            continue
    return dict(wall=time.monotonic(), processes=records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "build", "classic"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--mode", choices=("basic", "business", "position-test"), default="basic")
    parser.add_argument("--position-ground-effect-dz", type=float,
                        help="Position test: override Classic barometer ground-effect deadzone in metres")
    parser.add_argument("--position-baro-noise", type=float,
                        help="Position test: compare barometer observation weights in metres")
    parser.add_argument("--sim-gnss-height-accuracy", action="store_true",
                        help="Use the M0 Classic Iris GNSS height accuracy profile")
    parser.add_argument("--trace-resources", action="store_true")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--world-x", type=float, default=0.7)
    parser.add_argument("--world-y", type=float, default=0.45)
    parser.add_argument("--world-z", type=float, default=0.16)
    parser.add_argument("--world-yaw", type=float, default=0.15)
    parser.add_argument("--seconds", type=float, default=0, help="Wall seconds after takeoff/handoff")
    parser.add_argument("--position-hold-sim", type=float, default=0,
                        help="Position test: minimum fixed hold in simulation seconds")
    parser.add_argument("--check-setpoint-loss", action="store_true", help="Basic test: stop setpoints and observe PX4 failsafe")
    parser.add_argument("--radar-only", action="store_true", help="Business diagnostic without live detections")
    parser.add_argument("--vision-imgsz", type=int, choices=(320, 640), default=320,
                        help="Detector input size; camera resolution stays at 640x480")
    parser.add_argument("--model-path", type=Path, help="Existing detector model for business mode")
    args = parser.parse_args()
    if args.sim_gnss_height_accuracy and (args.position_baro_noise is not None
                                         or args.position_ground_effect_dz is not None):
        parser.error("GNSS accuracy profile requires native barometer parameters")
    for option, value, minimum, maximum in (
        ("--position-ground-effect-dz", args.position_ground_effect_dz, 0, 10),
        ("--position-baro-noise", args.position_baro_noise, 0.01, 15),
    ):
        if value is not None and (args.mode != "position-test" or not minimum <= value <= maximum):
            parser.error(f"{option} requires position-test and {minimum}–{maximum} m")
    if args.mode == "business":
        if args.radar_only == bool(args.model_path):
            parser.error("business mode requires either --radar-only or --model-path")
        if args.model_path and not args.model_path.is_file():
            parser.error("--model-path must point to existing weights")
    if args.mode != "basic" and args.check_setpoint_loss:
        parser.error("--check-setpoint-loss is only available in basic mode")
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error("--seconds must be nonnegative")
    if (not math.isfinite(args.position_hold_sim) or args.position_hold_sim < 0
            or (args.position_hold_sim and (args.mode != "position-test" or args.seconds))):
        parser.error("--position-hold-sim requires position-test and a nonnegative duration")

    data = args.root / "data/px4_sitl"
    data.mkdir(parents=True, exist_ok=True)
    with (data / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_ports()
        overlay = (build_overlay(args.build, args.classic, data / "classic-gps-overlay")
                   if args.sim_gnss_height_accuracy else None)
        if args.model_path:
            args.model_path = args.model_path.resolve()
            subprocess.run(["bash", str(args.root / "test/flow/M0-M4/run.sh"),
                            "--model", str(args.model_path), "--check"],
                           check=True, timeout=60)
        run = data / datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        run.mkdir()
        (run / "px4").mkdir()
        (run / "connection.bash").write_text(
            'export ROS_MASTER_URI=http://127.0.0.1:11357 ROS_IP=127.0.0.1\n'
            'export GAZEBO_MASTER_URI=http://127.0.0.1:11358\n'
        )
        os.environ["ROS_HOME"] = str(run / "ros")
        os.environ["ROS_LOG_DIR"] = str(run / "ros/log")
        print(f"PX4 data directory: {run}", flush=True)
        generate(args.root, args.classic / "models/iris/iris.sdf", run,
                 (args.world_x, args.world_y, args.world_z, args.world_yaw))
        startup = position_test_startup(args.build, run, args.position_ground_effect_dz,
                                        args.position_baro_noise,
                                        VERTICAL_ACCURACY_M if overlay else None)
        if overlay:
            (run / "classic-gps-overlay.txt").write_text(str(overlay / PLUGIN) + "\n")
        children = []
        stopping = False

        def request_stop(*_):
            nonlocal stopping
            stopping = True

        def start(name, command, cwd=run, env=None):
            with (run / (name + ".log")).open("w") as log:
                child = subprocess.Popen(command, cwd=cwd, stdin=subprocess.DEVNULL,
                                         stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True, env=env)
            children.append(child)
            return child

        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, request_stop)
        controller = viewer = None
        try:
            scene_env = None
            if overlay:
                scene_env = dict(os.environ)
                scene_env["GAZEBO_PLUGIN_PATH"] = f"{overlay}:{os.environ['GAZEBO_PLUGIN_PATH']}"
            start("scene", ["roslaunch", "uav_sim", "px4_scene.launch",
                            f"run_dir:={run}", f"gui:={str(args.gui).lower()}"], env=scene_env)
            start("px4", [str(args.build / "bin/px4"), "-d", *startup, str(args.build / "etc")],
                  run / "px4")
            cmd = [sys.executable, str(Path(__file__).with_name("px4_flight.py")),
                   str(run), args.mode, str(args.seconds), str(args.check_setpoint_loss).lower(),
                   str(args.vision_imgsz)]
            if args.mode == "position-test":
                cmd[1] = str(args.root / "test/uav_sim/px4_sitl/check_position.py")
                cmd[4] = str(args.position_hold_sim)
                if args.gui:
                    viewer = start("viewer", ["rosrun", "uav_sim", "sensor_viewer.py", "--run", str(run)])
            if args.model_path:
                cmd.append(str(args.model_path.resolve()))
            controller = start("flight", cmd)
            with (run / "process-resources.jsonl").open("w") if args.trace_resources else open(os.devnull, "w") as trace:
                while not stopping and all(child.poll() is None for child in children):
                    if args.trace_resources:
                        trace.write(json.dumps(process_sample(children)) + "\n")
                        trace.flush()
                    time.sleep(0.2)
            failed = [name for name, child in zip(("scene", "px4"), children)
                      if child.poll() is not None]
            if viewer and viewer.poll() is not None and controller.poll() is None and not stopping:
                failed.append("viewer")
            if controller.poll() is None:
                controller.send_signal(signal.SIGINT)
                controller.wait(timeout=135)
            if failed:
                raise RuntimeError(f"unexpected process exit: {failed}; see {run}")
            if controller.returncode != 0:
                raise RuntimeError(f"flight exited {controller.returncode}, see {run / 'flight.log'}")
        finally:
            for child in reversed(children):
                stop_group(child)


if __name__ == "__main__":
    main()
