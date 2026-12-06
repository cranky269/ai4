#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""M7/M8 联调可视化仪表盘（OpenCV 风格，参考 M5-M6 live_panel）。

一个 1280x720 窗口同时呈现：
- 左上：detector 调试图 ``/detector/debug_image``（摄像头识别信息，带 bbox）；
- 右上：mux 接收的两路命令实时数值
  - ``/ctrl/radar``（位置类）：position x/y/z；
  - ``/ctrl/visual``（速度类）：velocity x/y/z + yaw_rate；
- 下排：M8 状态时间线 + M7 放行通道时间线。

只订阅、不发布、不控制任何节点。必须用系统 ``/usr/bin/python3`` 运行。

用法::

    source /opt/ros/noetic/setup.bash
    source catkin_ws/devel/setup.bash
    source data/radar/<run_dir>/connection.bash
    /usr/bin/python3 test/flow/M7-M8/python/live_panel.py \
        --duration 60 --save image/live_panel.png --csv log/timeline.csv

常用参数::

    --duration 0       运行秒数，0 = 直到按 q / Esc / Ctrl+C（默认）
    --window 60        时间线显示窗口（秒）
    --save OUT.png     退出前保存画面
    --csv OUT.csv      把状态/通道时间线落 CSV
"""
from __future__ import annotations

import argparse
import csv
import threading
import time
from collections import deque

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget
from sensor_msgs.msg import Image
from std_msgs.msg import String

# --- 窗口与话题 ---
WIDTH, HEIGHT = 1280, 720
TOPIC_DEBUG = "/detector/debug_image"
TOPIC_RADAR = "/ctrl/radar"
TOPIC_VISUAL = "/ctrl/visual"
TOPIC_STATE = "/state"
TOPIC_SETPOINT = "/mavros/setpoint_raw/local"
TOPIC_TRUTH = "/target/ground_truth/pose"

# --- 状态/通道编码 ---
STATE_CODES = {"RADAR_GUIDE": 0, "VISUAL_LOCK": 1, "SEARCH/RTH": 2}
STATE_NAMES = {0: "RADAR_GUIDE", 1: "VISUAL_LOCK", 2: "SEARCH/RTH"}
CH_RADAR = 0
CH_VISUAL = 1
CH_UNKNOWN = -1
CH_NAMES = {CH_RADAR: "radar", CH_VISUAL: "visual", CH_UNKNOWN: "unknown"}

# type_mask 判据（navigator 位置类 3576 含 IGNORE_VX=0x8；pid 速度类 1479 含 IGNORE_PX=0x1）
MASK_IGNORE_VX = 0x8
MASK_IGNORE_PX = 0x1


def channel_from_mask(mask: int) -> int:
    if mask & MASK_IGNORE_VX:
        return CH_RADAR
    if mask & MASK_IGNORE_PX:
        return CH_VISUAL
    return CH_UNKNOWN


def recent_rate(times, now, window=5.0) -> float:
    rows = [t for t in times if now - t <= window]
    if len(rows) < 2 or rows[-1] <= rows[0]:
        return 0.0
    return (len(rows) - 1) / (rows[-1] - rows[0])


class LivePanel:
    """订阅调试图 + 两路命令 + 状态/放行，渲染成 OpenCV 仪表盘。"""

    def __init__(self, args):
        self.args = args
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.started = time.monotonic()

        # 最新值缓存
        self.debug_image = None      # (H, W, 3) BGR
        self.radar_cmd = None        # {"x","y","z"}
        self.visual_cmd = None       # {"vx","vy","vz","yaw_rate"}
        self.truth = None            # {"x","y","z"} 目标机真值（world）
        self.last_state = None       # int
        self.last_channel = None     # int

        # 时间线历史（只存变化点）
        self.state_history = deque()    # (wall_t, code)
        self.channel_history = deque()  # (wall_t, code)

        # 频率
        self.debug_times = deque(maxlen=500)
        self.radar_times = deque(maxlen=1000)
        self.visual_times = deque(maxlen=1000)
        self.setpoint_times = deque(maxlen=1000)
        self.state_count = 0

        rospy.Subscriber(TOPIC_DEBUG, Image, self.on_debug, queue_size=1)
        rospy.Subscriber(TOPIC_RADAR, PositionTarget, self.on_radar, queue_size=1)
        rospy.Subscriber(TOPIC_VISUAL, PositionTarget, self.on_visual, queue_size=1)
        rospy.Subscriber(TOPIC_STATE, String, self.on_state, queue_size=20)
        rospy.Subscriber(TOPIC_TRUTH, PoseStamped, self.on_truth, queue_size=1)
        rospy.Subscriber(TOPIC_SETPOINT, PositionTarget,
                         self.on_setpoint, queue_size=200)

    def wall(self) -> float:
        return time.monotonic() - self.started

    # ---- 回调：只缓存，不绘图 ----
    def on_debug(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with self.lock:
            self.debug_image = img.copy()
            self.debug_times.append(self.wall())

    def on_radar(self, msg):
        with self.lock:
            self.radar_cmd = {
                "x": float(msg.position.x),
                "y": float(msg.position.y),
                "z": float(msg.position.z),
            }
            self.radar_times.append(self.wall())

    def on_visual(self, msg):
        with self.lock:
            self.visual_cmd = {
                "vx": float(msg.velocity.x),
                "vy": float(msg.velocity.y),
                "vz": float(msg.velocity.z),
                "yaw_rate": float(msg.yaw_rate),
            }
            self.visual_times.append(self.wall())

    def on_truth(self, msg):
        with self.lock:
            self.truth = {
                "x": float(msg.pose.position.x),
                "y": float(msg.pose.position.y),
                "z": float(msg.pose.position.z),
            }

    def on_state(self, msg):
        now = self.wall()
        code = STATE_CODES.get(msg.data, -1)
        with self.lock:
            self.state_count += 1
            if code != self.last_state:
                self.last_state = code
                self.state_history.append((now, code))

    def on_setpoint(self, msg):
        now = self.wall()
        code = channel_from_mask(int(msg.type_mask))
        with self.lock:
            self.setpoint_times.append(now)
            if code != self.last_channel:
                self.last_channel = code
                self.channel_history.append((now, code))

    # ---- 时间线 ----
    @staticmethod
    def _step_px(history, now, window, box, y_of_code, last_code):
        """把变化点历史转成 step 折线的像素点（保留窗口左边界前一点）。"""
        if not history:
            return []
        cut = now - window if window and window > 0 else -float("inf")
        rows = [r for r in history if r[0] >= cut]
        if not rows:
            rows = [history[-1]]
        else:
            # 回退一个，让状态从窗口前延续进窗口
            prev = [r for r in history if r[0] < cut]
            if prev:
                rows = [prev[-1]] + rows
        x0, y0, x1, y1 = box
        points = []
        for idx, (t, code) in enumerate(rows):
            x = int(x0 + (t - cut) / window * (x1 - x0))
            y = y_of_code(code)
            if idx == 0:
                points.append((x0, y))  # 起点从窗口左边界开始
            else:
                points.append((x, points[-1][1]))  # 水平段
                points.append((x, y))              # 垂直跳变
        # 尾点延伸到当前时刻
        points.append((x1, y_of_code(rows[-1][1])))
        return points

    def _draw_timeline(self, frame, box, title, history, now, window,
                       codes, names, y_of_code, color, last_code):
        x0, y0, x1, y1 = box
        cv2.rectangle(frame, (x0, y0), (x1, y1), (75, 85, 100), 1)
        cv2.putText(frame, title, (x0 + 6, y0 + 20),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (225, 225, 225), 1, cv2.LINE_AA)
        # 水平分界线（每个 code 一条，标签画在右侧避免与左侧标题重叠）
        for code in codes:
            yy = y_of_code(code)
            cv2.line(frame, (x0, yy), (x1, yy), (60, 70, 80), 1)
            cv2.putText(frame, names[code], (x1 - 130, yy - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, .4, (170, 170, 170), 1, cv2.LINE_AA)
        pts = self._step_px(history, now, window, box, y_of_code, last_code)
        if len(pts) >= 2:
            cv2.polylines(frame, [np.asarray(pts, np.int32)], False, color, 2)

    # ---- 渲染 ----
    def render(self):
        with self.lock:
            debug_image = None if self.debug_image is None else self.debug_image.copy()
            radar_cmd = None if self.radar_cmd is None else dict(self.radar_cmd)
            visual_cmd = None if self.visual_cmd is None else dict(self.visual_cmd)
            truth = None if self.truth is None else dict(self.truth)
            last_state = self.last_state
            last_channel = self.last_channel
            state_history = list(self.state_history)
            channel_history = list(self.channel_history)
            state_count = self.state_count
            debug_times = list(self.debug_times)
            radar_times = list(self.radar_times)
            visual_times = list(self.visual_times)
            setpoint_times = list(self.setpoint_times)

        now = self.wall()
        window = self.args.window
        frame = np.full((HEIGHT, WIDTH, 3), (20, 25, 34), np.uint8)

        # ---- 左上：detector 调试图 ----
        view_box = (20, 55, 660, 535)
        cv2.rectangle(frame, view_box[:2], view_box[2:], (75, 85, 100), 1)
        if debug_image is not None:
            view = cv2.resize(debug_image, (640, 480), interpolation=cv2.INTER_LINEAR)
            frame[55:535, 20:660] = view
            # 叠加坐标轴（图像像素系：x 向右、y 向下）+ 画面中心十字
            ox, oy = 45, 80
            cv2.arrowedLine(frame, (ox, oy), (ox + 70, oy), (0, 255, 255), 2, tipLength=0.2)
            cv2.putText(frame, "x", (ox + 75, oy + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1, cv2.LINE_AA)
            cv2.arrowedLine(frame, (ox, oy), (ox, oy + 70), (0, 255, 255), 2, tipLength=0.2)
            cv2.putText(frame, "y", (ox + 5, oy + 88),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1, cv2.LINE_AA)
            cx, cy = 340, 295
            cv2.line(frame, (cx - 60, cy), (cx + 60, cy), (0, 255, 255), 1, cv2.LINE_AA)
            cv2.line(frame, (cx, cy - 60), (cx, cy + 60), (0, 255, 255), 1, cv2.LINE_AA)
            h, w = debug_image.shape[:2]
            cv2.putText(frame, "%dx%d px" % (w, h), (26, 525),
                        cv2.FONT_HERSHEY_SIMPLEX, .4, (200, 200, 200), 1, cv2.LINE_AA)
        else:
            cv2.putText(frame, "WAITING /detector/debug_image", (120, 295),
                        cv2.FONT_HERSHEY_SIMPLEX, .8, (80, 80, 255), 2, cv2.LINE_AA)

        # ---- 右上：两路命令数值 ----
        cmd_box = (680, 55, 1260, 535)
        cv2.rectangle(frame, cmd_box[:2], cmd_box[2:], (75, 85, 100), 1)
        cv2.putText(frame, "MUX INPUT COMMANDS", (700, 82),
                    cv2.FONT_HERSHEY_SIMPLEX, .6, (235, 235, 235), 1, cv2.LINE_AA)

        y = 130
        cv2.putText(frame, "/ctrl/radar (position)", (700, y),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (80, 230, 255), 1, cv2.LINE_AA)
        y += 30
        if radar_cmd is not None:
            for k, label in (("x", "x"), ("y", "y"), ("z", "z")):
                text = "  %s = %+8.3f m" % (label, radar_cmd[k])
                if truth is not None:
                    text += "  [truth %+8.3f  d%+8.3f]" % (
                        truth[k], radar_cmd[k] - truth[k])
                cv2.putText(frame, text, (700, y), cv2.FONT_HERSHEY_SIMPLEX, .5,
                            (225, 225, 225), 1, cv2.LINE_AA)
                y += 26
        else:
            cv2.putText(frame, "  -- no data --", (700, y),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (130, 130, 130), 1, cv2.LINE_AA)
            y += 26

        y += 20
        cv2.putText(frame, "/ctrl/visual (velocity)", (700, y),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (100, 255, 120), 1, cv2.LINE_AA)
        y += 30
        if visual_cmd is not None:
            for k, label in (("vx", "vx"), ("vy", "vy"), ("vz", "vz")):
                cv2.putText(frame, "  %s = %+8.3f m/s" % (label, visual_cmd[k]),
                            (700, y), cv2.FONT_HERSHEY_SIMPLEX, .5,
                            (225, 225, 225), 1, cv2.LINE_AA)
                y += 26
            cv2.putText(frame, "  yaw_rate = %+8.3f rad/s" % visual_cmd["yaw_rate"],
                        (700, y), cv2.FONT_HERSHEY_SIMPLEX, .5,
                        (225, 225, 225), 1, cv2.LINE_AA)
            y += 26
        else:
            cv2.putText(frame, "  -- no data --", (700, y),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (130, 130, 130), 1, cv2.LINE_AA)
            y += 26

        # 当前状态 / 放行通道
        state_txt = STATE_NAMES.get(last_state, "?") if last_state is not None else "?"
        ch_txt = CH_NAMES.get(last_channel, "?") if last_channel is not None else "?"
        cv2.putText(frame, "state = %s" % state_txt, (700, 470),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (60, 220, 255), 2, cv2.LINE_AA)
        cv2.putText(frame, "channel = %s" % ch_txt, (700, 505),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (100, 255, 140), 2, cv2.LINE_AA)

        # ---- 下排：状态时间线 + 放行通道时间线 ----
        state_box = (20, 550, 1260, 620)
        ch_box = (20, 635, 1260, 705)

        def state_y(code):
            span = state_box[3] - state_box[1] - 20
            return state_box[1] + 12 + int((2 - code) * span / 2.0)

        def ch_y(code):
            span = ch_box[3] - ch_box[1] - 20
            return ch_box[1] + 12 + int((1 - code) * span)

        self._draw_timeline(
            frame, state_box, "M8 state", state_history, now, window,
            [0, 1, 2], STATE_NAMES, state_y, (80, 180, 255), last_state)
        self._draw_timeline(
            frame, ch_box, "M7 channel", channel_history, now, window,
            [0, 1], CH_NAMES, ch_y, (100, 255, 140), last_channel)

        # ---- 标题 ----
        cv2.putText(frame, "M7/M8 LIVE", (20, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, .7, (60, 80, 255), 2, cv2.LINE_AA)
        cv2.putText(
            frame,
            "state=%s channel=%s | debug %.1fHz | radar %.1fHz | visual %.1fHz | "
            "setpoint %.1fHz | state_msgs=%d" % (
                state_txt, ch_txt,
                recent_rate(debug_times, now), recent_rate(radar_times, now),
                recent_rate(visual_times, now), recent_rate(setpoint_times, now),
                state_count),
            (140, 32), cv2.FONT_HERSHEY_SIMPLEX, .5, (225, 225, 225), 1, cv2.LINE_AA)

        return frame

    # ---- 主循环 ----
    def run(self):
        window_name = "M7/M8 live panel"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window_name, WIDTH, HEIGHT)
        deadline = (
            time.monotonic() + self.args.duration
            if self.args.duration > 0 else None
        )
        try:
            while not rospy.is_shutdown():
                cv2.imshow(window_name, self.render())
                key = cv2.waitKey(30) & 0xFF
                if key in (27, ord("q")):
                    break
                if deadline is not None and time.monotonic() >= deadline:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            if self.args.save:
                cv2.imwrite(self.args.save, self.render())
                print("[live_panel] saved %s" % self.args.save)
            if self.args.csv:
                self._write_csv(self.args.csv)
                print("[live_panel] saved %s" % self.args.csv)
            cv2.destroyWindow(window_name)

    def _write_csv(self, path):
        with open(path, "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(["t", "state", "channel"])
            rows = []
            for t, c in self.state_history:
                rows.append((t, "state", c))
            for t, c in self.channel_history:
                rows.append((t, "channel", c))
            rows.sort(key=lambda r: r[0])
            for t, kind, code in rows:
                if kind == "state":
                    writer.writerow([t, STATE_NAMES.get(code, code), ""])
                else:
                    writer.writerow([t, "", CH_NAMES.get(code, code)])


def parse_args():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--duration", type=float, default=0.0,
                        help="运行秒数，0 = 直到按 q/Esc/Ctrl+C")
    parser.add_argument("--window", type=float, default=60.0,
                        help="时间线显示窗口（秒）")
    parser.add_argument("--save", default="",
                        help="退出前保存图片路径")
    parser.add_argument("--csv", default="",
                        help="退出前保存时间线 CSV 路径")
    return parser.parse_args()


def main():
    args = parse_args()
    rospy.init_node("m7_m8_live_panel", anonymous=True, disable_signals=False)
    panel = LivePanel(args)
    # 回调放独立线程，避免 cv2 渲染阻塞订阅
    threading.Thread(target=rospy.spin, daemon=True).start()
    panel.run()


if __name__ == "__main__":
    main()
