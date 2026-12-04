#!/usr/bin/env python3
"""Own one isolated simulation run, including graceful landing before process teardown."""
import argparse
import datetime
import fcntl
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

from prepare_px4_scene import generate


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "build", "classic"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--mode", choices=("basic", "business"), default="basic")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--world-x", type=float, default=0.7)
    parser.add_argument("--world-y", type=float, default=0.45)
    parser.add_argument("--world-z", type=float, default=0.16)
    parser.add_argument("--world-yaw", type=float, default=0.15)
    parser.add_argument("--seconds", type=float, default=0, help="Wall seconds after takeoff/handoff")
    parser.add_argument("--check-setpoint-loss", action="store_true", help="Basic test: stop setpoints and observe PX4 failsafe")
    parser.add_argument("--radar-only", action="store_true", help="Business diagnostic without live detections")
    parser.add_argument("--vision-imgsz", type=int, choices=(320, 640), default=320,
                        help="Detector input size; camera resolution stays at 640x480")
    parser.add_argument("--model-path", type=Path, help="Existing detector model for business mode")
    args = parser.parse_args()
    if args.mode == "business":
        if args.radar_only == bool(args.model_path):
            parser.error("business mode requires either --radar-only or --model-path")
        if args.model_path and not args.model_path.is_file():
            parser.error("--model-path must point to existing weights")
    if args.mode != "basic" and args.check_setpoint_loss:
        parser.error("--check-setpoint-loss is only available in basic mode")
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error("--seconds must be nonnegative")

    data = args.root / "data/px4_sitl"
    data.mkdir(parents=True, exist_ok=True)
    with (data / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_ports()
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
        children = []
        stopping = False

        def request_stop(*_):
            nonlocal stopping
            stopping = True

        def start(name, command, cwd=run):
            with (run / (name + ".log")).open("w") as log:
                child = subprocess.Popen(command, cwd=cwd, stdin=subprocess.DEVNULL,
                                         stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
            children.append(child)
            return child

        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, request_stop)
        controller = None
        try:
            start("scene", ["roslaunch", "uav_sim", "px4_scene.launch",
                            f"run_dir:={run}", f"gui:={str(args.gui).lower()}"])
            start("px4", [str(args.build / "bin/px4"), "-d", str(args.build / "etc")],
                  run / "px4")
            cmd = [sys.executable, str(Path(__file__).with_name("px4_flight.py")),
                   str(run), args.mode, str(args.seconds), str(args.check_setpoint_loss).lower(),
                   str(args.vision_imgsz)]
            if args.model_path:
                cmd.append(str(args.model_path.resolve()))
            controller = start("flight", cmd)
            while not stopping and all(child.poll() is None for child in children):
                time.sleep(0.2)
            failed = [name for name, child in zip(("scene", "px4"), children)
                      if child.poll() is not None]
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
