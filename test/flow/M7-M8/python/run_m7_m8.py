#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""M7/M8 联调编排：接 M0 master，起 guidance_modules.launch（模块 1-8）+ pose_relay。

前置（见 readme.md）：
- M0 已启动（``start_mounted_radar.sh``）。

本脚本起两个进程（方案 A）：
- ``guidance_modules.launch``：一次性启动模块 1-8（含 state_machine / control_mux，即 M7/M8 本体）；
- ``pose_relay.py``：``/radar/uav_pose_world -> /mavros/local_position/pose``（解锁 navigator 发布）。

不启动 M0、不启动 MAVROS、不控制无人机。可视化另用 ``live_panel.py``。

用法（在 source 了 M0 connection.bash 的终端里）::

    source /opt/ros/noetic/setup.bash
    source catkin_ws/devel/setup.bash
    source data/radar/<run_dir>/connection.bash
    /usr/bin/python3 test/flow/M7-M8/python/run_m7_m8.py
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
POSE_RELAY = HERE / "pose_relay.py"


def source_env(script: str):
    """返回 source 指定脚本后的环境变量字典（用于接 M0 的独立 master）。"""
    cmd = 'source "%s" >/dev/null 2>&1 && env' % script
    try:
        out = subprocess.check_output(["bash", "-c", cmd], text=True)
    except subprocess.CalledProcessError as exc:
        raise SystemExit("[run_m7_m8] failed to source %s: %s" % (script, exc))
    env = dict(os.environ)
    for line in out.splitlines():
        if "=" in line and not line.startswith("_="):
            key, value = line.split("=", 1)
            env[key] = value
    return env


def start_process(command, env):
    process = subprocess.Popen(command, env=env, start_new_session=True)
    return process


def stop_process(name, process):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=4)
        except ProcessLookupError:
            pass
    print("[run_m7_m8] %s stopped (exit=%s)" % (name, process.returncode))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connection", default="",
                        help="M0 本次运行目录下的 connection.bash 绝对路径（可选）")
    args = parser.parse_args()

    env = os.environ.copy()
    if args.connection:
        env = source_env(args.connection)
        print("[run_m7_m8] sourced connection: %s" % args.connection)

    commands = [
        ("guidance_modules", ["roslaunch", "uav_tracking", "guidance_modules.launch"]),
        ("pose_relay", [sys.executable, str(POSE_RELAY)]),
    ]

    processes = []
    try:
        for name, cmd in commands:
            print("[run_m7_m8] starting %s: %s" % (name, " ".join(cmd)))
            processes.append((name, start_process(cmd, env)))
        print("[run_m7_m8] all nodes started, Ctrl+C to stop")
        # 前台等待；节点日志直接打到当前终端，便于观察状态切换
        while True:
            time.sleep(1)
            for name, process in processes:
                if process.poll() is not None:
                    print("[run_m7_m8] %s exited (exit=%s)" % (name, process.returncode))
                    return 2
    except KeyboardInterrupt:
        pass
    finally:
        for name, process in reversed(processes):
            stop_process(name, process)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
