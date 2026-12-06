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

import yaml

from prepare_px4_scene import generate
from build_px4_gnss_plugin import PLUGIN, VERTICAL_ACCURACY_M, build_overlay


def position_test_startup(build, run, ground_effect_dz, baro_noise, gnss_epv=None,
                          mpc_xy_vel_max=None, gnd_eff_dz=None):
    """在 EKF2 启动前写入测试/覆写参数；任一参数非空即生成定制 rcS。"""
    if (ground_effect_dz is None and baro_noise is None and gnss_epv is None
            and mpc_xy_vel_max is None and gnd_eff_dz is None):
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
    if mpc_xy_vel_max is not None:
        # 用 param set（非 set-default）插在 anchor 后执行，覆盖 parameters_backup.bson。
        settings.append(f"param set MPC_XY_VEL_MAX {mpc_xy_vel_max} || exit 1")
    if gnd_eff_dz is not None:
        settings.append(f"param set EKF2_GND_EFF_DZ {gnd_eff_dz} || exit 1")
    script = run / "px4-position-test.rcS"
    script.write_text(startup.replace(anchor, anchor + "\n".join(settings) + "\n"))
    return ["-s", str(script)]


def check_ports():
    for kind, ports in ((socket.SOCK_STREAM, (11357, 11358, 4560)),
                        (socket.SOCK_DGRAM, (14540, 14580, 18570, 14280, 13030))):
        for port in ports:
            with socket.socket(socket.AF_INET, kind) as probe:
                if kind == socket.SOCK_STREAM:
                    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                try:
                    probe.bind(("0.0.0.0", port))
                except OSError as exc:
                    raise RuntimeError(f"could not reserve local PX4 session port {port}: {exc}") from exc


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


def capture_batch(args, scenarios):
    output = (args.root / args.capture_output).resolve() if args.capture_output else (
        args.root / "data/px4_sitl" / datetime.datetime.now().strftime("capture-%Y%m%d-%H%M%S-%f"))
    if (args.root / "data").resolve() not in output.parents:
        raise ValueError("batch output must be a new directory below data/")
    output.mkdir(parents=True, exist_ok=args.capture_resume)
    config = dict(scenarios=scenarios, camera_profile=args.capture_camera, capture_start_sim=args.capture_start_sim,
                  capture_rate_hz=args.capture_rate_hz, capture_count=args.capture_count,
                  radar=Path(args.radar_config).read_text())
    plan = output / "batch-plan.json"
    if plan.exists():
        saved_plan = json.loads(plan.read_text())
        saved_plan.setdefault("camera_profile", "wide")
        if saved_plan != config:
            raise ValueError("capture resume requires the original scene, timing and radar configuration")
    else:
        plan.write_text(json.dumps(config, indent=2))
    index_path = output / "batch.jsonl"
    previous = ({row["scene_id"]: row for row in map(json.loads, index_path.read_text().splitlines())}
                if args.capture_resume and index_path.exists() else {})
    print(f"Capture batch directory: {output}", flush=True)
    with index_path.open("a" if args.capture_resume else "x") as index:
        failed = False
        for scene in scenarios["scenes"]:
            if not scene or Path(scene).name != scene or scene in (".", ".."):
                raise ValueError(f"invalid scene directory: {scene}")
            prior = previous.get(scene)
            folder = output / scene
            if prior and prior["exit_code"] == 0:
                completed = output / prior.get("directory", scene)
                saved_config = json.loads((completed / "configuration.json").read_text())
                saved_result = json.loads((completed / "result.json").read_text())
                if (saved_config["scene"] == scenarios["scenes"][scene] and
                        saved_config.get("camera_profile", "wide") == args.capture_camera and
                        all(saved_config[key] == config[key] for key in
                            ("capture_start_sim", "capture_rate_hz", "capture_count")) and
                        saved_result["status"] == "passed" and saved_result["saved"] == args.capture_count):
                    print(f"Retained completed capture: {completed}", flush=True)
                    continue
            if folder.exists():
                suffix = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                folder = output / f"{scene}-retry-{suffix}"
            command = [sys.executable, __file__, str(args.root), str(args.build), str(args.classic),
                       "--mode", "capture", "--capture-scene", scene, "--capture-camera", args.capture_camera,
                       "--capture-output", str(folder), "--radar-config", str(args.radar_config),
                       "--capture-start-sim", str(args.capture_start_sim),
                       "--capture-rate-hz", str(args.capture_rate_hz),
                       "--capture-count", str(args.capture_count)]
            if args.capture_scenes:
                command += ["--capture-scenes", str(args.capture_scenes.resolve())]
            if args.gazebo_gui:
                command.append("--gazebo-gui")
            if args.viewer:
                command.append("--viewer")
            for option, value in (("--mpc-xy-vel-max", args.mpc_xy_vel_max),
                                  ("--ekf2-gnd-eff-dz", args.ekf2_gnd_eff_dz)):
                if value is not None:
                    command.extend((option, str(value)))
            if args.trace_resources:
                command.append("--trace-resources")
            with subprocess.Popen(command, start_new_session=True) as child:
                interrupted = False

                def stop(*_):
                    nonlocal interrupted
                    interrupted = True
                    child.send_signal(signal.SIGINT)

                signals = (signal.SIGTERM, signal.SIGINT)
                handlers = [signal.signal(sig, stop) for sig in signals]
                try:
                    status = child.wait()
                finally:
                    for sig, handler in zip(signals, handlers):
                        signal.signal(sig, handler)
            index.write(json.dumps(dict(scene_id=scene, directory=folder.name, exit_code=status)) + "\n")
            index.flush()
            if interrupted:
                return 130
            failed |= status != 0
    return int(failed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "build", "classic"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--mode", choices=("basic", "business", "position-test", "capture"), default="basic")
    parser.add_argument("--position-ground-effect-dz", type=float,
                        help="Position test: override Classic barometer ground-effect deadzone in metres")
    parser.add_argument("--position-baro-noise", type=float,
                        help="Position test: compare barometer observation weights in metres")
    parser.add_argument("--sim-gnss-height-accuracy", action="store_true",
                        help="Use the M0 Classic Iris GNSS height accuracy profile")
    parser.add_argument("--trace-resources", action="store_true")
    parser.add_argument("--gui", action="store_true",
                        help="兼容旧参数：等价于同时开启 --gazebo-gui 与 --viewer")
    parser.add_argument("--gazebo-gui", action="store_true",
                        help="开启 Gazebo 图形界面（gzclient）；与传感器查看器相互独立")
    parser.add_argument("--viewer", action="store_true",
                        help="开启传感器查看器窗口（相机画面 + world 系雷达点云）；与 Gazebo 界面相互独立")
    parser.add_argument("--world-x", type=float, default=0.7)
    parser.add_argument("--world-y", type=float, default=0.45)
    parser.add_argument("--world-z", type=float, default=0.16)
    parser.add_argument("--world-yaw", type=float, default=0.15)
    parser.add_argument("--seconds", type=float, default=0, help="Wall seconds after takeoff/handoff")
    parser.add_argument("--position-hold-sim", type=float, default=0,
                        help="Position test: minimum fixed hold in simulation seconds")
    parser.add_argument("--check-setpoint-loss", action="store_true", help="Basic test: stop setpoints and observe PX4 failsafe")
    parser.add_argument("--mpc-xy-vel-max", type=float,
                        help="启动前 rcS 注入 MPC_XY_VEL_MAX（m/s），覆盖 parameters_backup.bson 中的旧值")
    parser.add_argument("--ekf2-gnd-eff-dz", type=float,
                        help="启动前 rcS 注入 EKF2_GND_EFF_DZ（m）；任意模式可用，可与 --sim-gnss-height-accuracy 共存")
    parser.add_argument("--radar-only", action="store_true", help="Business diagnostic without live detections")
    parser.add_argument("--vision-imgsz", type=int, choices=(320, 640), default=320,
                        help="Detector input size; camera resolution stays at 640x480")
    parser.add_argument("--model-path", type=Path, help="Existing detector model for business mode")
    parser.add_argument("--radar-profile", choices=("long", "legacy"))
    parser.add_argument("--radar-config", type=Path)
    parser.add_argument("--camera-profile", "--capture-camera", dest="capture_camera",
                        choices=("wide", "tele10"), default="wide")
    parser.add_argument("--capture-batch", action="store_true")
    parser.add_argument("--capture-resume", action="store_true")
    parser.add_argument("--capture-scene", default="near-front")
    parser.add_argument("--capture-scenes", type=Path)
    parser.add_argument("--capture-start-sim", type=float, default=32)
    parser.add_argument("--capture-rate-hz", type=float, default=1)
    parser.add_argument("--capture-count", type=int, default=30)
    parser.add_argument("--capture-output", type=Path)
    args = parser.parse_args()
    if args.gui:  # 向后兼容：旧的 --gui 等价于同时开 Gazebo 界面与传感器查看器
        args.gazebo_gui = True
        args.viewer = True
    config = args.root / "catkin_ws/src/uav_sim/config"
    profile = args.radar_profile or ("legacy" if args.mode in ("position-test", "business") else "long")
    radar = (args.radar_config.resolve() if args.radar_config else
             config / ("radar_long.yaml" if profile == "long" else "radar_3d.yaml"))
    capture = None
    if args.capture_resume and (not args.capture_batch or not args.capture_output):
        parser.error("--capture-resume requires --capture-batch and --capture-output")
    if args.capture_batch and args.mode != "capture":
        parser.error("--capture-batch requires --mode capture")
    if args.mode == "capture":
        args.sim_gnss_height_accuracy = True
        if args.seconds or args.model_path or args.radar_only:
            parser.error("capture duration is controlled by its frame schedule")
        if not (math.isfinite(args.capture_start_sim) and args.capture_start_sim >= 0
                and 0 < args.capture_rate_hz <= 15 and args.capture_count > 0):
            parser.error("capture needs finite start >=0, rate in (0,15] and positive count")
        scenarios = json.loads((args.capture_scenes or config / "capture_scenes.json").read_text())
        if args.capture_batch:
            args.radar_config = radar
            return capture_batch(args, scenarios)
        if args.capture_scene not in scenarios["scenes"]:
            parser.error("unknown capture scene")
        scene = scenarios["scenes"][args.capture_scene]
        hold = scene.get("observer_world_xyz_m", [0.7, 0.45, 1.3])
        args.world_x, args.world_y = hold[:2]
        args.world_z = 0.16
        args.world_yaw = math.radians(scene["observer_yaw_deg"])
        output = (args.root / args.capture_output).resolve() if args.capture_output else None
        if output and (args.root / "data").resolve() not in output.parents:
            parser.error("--capture-output must be a new directory below data/")
        capture = dict(scene_id=args.capture_scene, scene=scene, coordinates=scenarios["coordinates"],
                       camera_profile=args.capture_camera, gui=args.viewer,
                       capture_start_sim=args.capture_start_sim, capture_rate_hz=args.capture_rate_hz,
                       capture_count=args.capture_count,
                       observer_spawn=[args.world_x, args.world_y, args.world_z, args.world_yaw],
                       observer_hold=hold)
    if args.sim_gnss_height_accuracy and (args.position_baro_noise is not None
                                         or args.position_ground_effect_dz is not None):
        parser.error("GNSS accuracy profile requires native barometer parameters")
    for option, value, minimum, maximum in (
        ("--position-ground-effect-dz", args.position_ground_effect_dz, 0, 10),
        ("--position-baro-noise", args.position_baro_noise, 0.01, 15),
    ):
        if value is not None and (args.mode != "position-test" or not minimum <= value <= maximum):
            parser.error(f"{option} requires position-test and {minimum}–{maximum} m")
    if args.ekf2_gnd_eff_dz is not None:
        if not 0 <= args.ekf2_gnd_eff_dz <= 10:
            parser.error("--ekf2-gnd-eff-dz must be within 0–10 m")
        if args.position_ground_effect_dz is not None:
            parser.error("use either --ekf2-gnd-eff-dz or --position-ground-effect-dz, not both")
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
            # 已改用 ultralytics .pt 加载（见 px4_business.launch），不再做 onnx SHA 校验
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
                 (args.world_x, args.world_y, args.world_z, args.world_yaw), radar, capture,
                 camera_profile=args.capture_camera)
        target_args = []
        if capture:
            out = output or run / "capture"
            out.mkdir(parents=True)
            capture["output"] = str(out)
            capture["run_dir"] = str(run)
            (run / "capture.json").write_text(json.dumps(capture, indent=2))
            cx, cy, height = scene["target_world_xyz_m"]
            scale = min(.8, scene["horizontal_m"] * .025)
            target = run / "target.yaml"
            target.write_text(yaml.safe_dump(dict(center_x=cx, center_y=cy, height=height,
                yaw=math.radians(scene["target_yaw_deg"]), scale_x=scale, scale_y=scale * .75)))
            target_args.append(f"target_config:={target}")
        startup = position_test_startup(args.build, run, args.position_ground_effect_dz,
                                        args.position_baro_noise,
                                        VERTICAL_ACCURACY_M if overlay else None,
                                        args.mpc_xy_vel_max, args.ekf2_gnd_eff_dz)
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
                            f"run_dir:={run}", f"gui:={str(args.gazebo_gui).lower()}", *target_args], env=scene_env)
            start("px4", [str(args.build / "bin/px4"), "-d", *startup, str(args.build / "etc")],
                  run / "px4")
            cmd = [sys.executable, str(Path(__file__).with_name("px4_flight.py")),
                   str(run), args.mode, str(args.seconds), str(args.check_setpoint_loss).lower(),
                   str(args.vision_imgsz)]
            if args.mode == "position-test":
                cmd[1] = str(args.root / "test/uav_sim/px4_sitl/check_position.py")
                cmd[4] = str(args.position_hold_sim)
            if capture:
                cmd[1] = str(Path(__file__).with_name("px4_capture.py"))
            if args.model_path:
                cmd.append(str(args.model_path.resolve()))
            if args.viewer:
                viewer_command = ["rosrun", "uav_sim", "sensor_viewer.py", "--run", str(run)]
                if args.mode in ("basic", "capture"):
                    viewer_command.append("--separate-windows")
                viewer = start("viewer", viewer_command)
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
    sys.exit(main())
