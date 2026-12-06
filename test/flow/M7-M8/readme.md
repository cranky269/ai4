# M7-M8 联调：状态机判定 + 仲裁机放行 · 真实数据流验证

在 M0 真实仿真数据流下，验证两件事：
- **M8 状态机判定正确**：三路上游（`/detections` `/visual/tracks` `/radar/tracks`）→ `/state` 切换符合第四章 N/M/K 规则；
- **M7 仲裁机放行正确**：`/state` 变化时，mux 是否立即放行对应通道（雷达/视觉）到 `/mavros/setpoint_raw/local`。

不涉及 MAVROS/PX4、不控制无人机、不起飞。全程纯 ROS 话题流。

## 目录

| 路径 | 内容 |
|---|---|
| `python/pose_relay.py` | 位姿适配：`/radar/uav_pose_world` → `/mavros/local_position/pose`（解锁 navigator 发布） |
| `python/run_m7_m8.py` | 编排：`guidance_modules.launch`（模块 1–8）+ `pose_relay.py` |
| `python/live_panel.py` | 实时可视化：状态时间线 + mux 放行通道时间线 |
| `image/` | live_panel 截图 |
| `log/` | 运行日志（可选 `--csv` 时间线） |

## 前置检查

1. M0 已启动并持续出数据（`/radar/points`、`/radar/uav_pose_world`、`/camera/image_raw`）；
2. `guidance_modules.launch` 能正常拉起（其中 `detector` 的 `model_path` 默认取
   `<仓库根>/yolov8n.pt`，若模型在别处，需在 `guidance_modules.launch` 里追加
   `model_path:=` 覆盖，或单独起 `detector`）；
3. 必须用系统 `/usr/bin/python3`（rospy 装在系统 Python 下）。

## 一键启动（推荐）

```bash
bash test/flow/M7-M8/start.sh
```

脚本自动完成：清理残留业务节点 → 启动 M0（若未运行，`gui:=false`）→ 等待 M0 就绪 →
启动业务节点（模块 1-8 + 位姿适配）→ 启动可视化。

可视化窗口按 `Ctrl+C` 退出（自动保存截图到 `image/`、时间线到 `log/`），并停掉业务节点；
M0 如需一并停，按脚本提示执行 `pkill -f start_mounted_radar.sh`。

## 一键启动（PX4 场景，能真控制飞机）

```bash
bash test/flow/M7-M8/start_px4.sh                        # 雷达模式（默认）
bash test/flow/M7-M8/start_px4.sh --model-path <模型路径>  # 完整雷达+视觉
bash test/flow/M7-M8/start_px4.sh --gui                    # 开 Gazebo GUI
```

脚本自动完成：启动 PX4 SITL（内置 M7/M8 及全部上游节点）→ 等待起飞进入 BUSINESS →
启动可视化。退出可视化窗口自动停 PX4 场景。

## 启动方法（三个终端，手动）

### 终端 A：启动 M0 仿真

```bash
cd /home/demo/桌面/ai4
bash catkin_ws/src/uav_sim/scripts/start_mounted_radar.sh
```

记下它打印的「雷达/相机数据目录：$RUN_DIR」，等待点云/相机持续更新。

### 终端 B：起模块 1–8 + 位姿适配

```bash
cd /home/demo/桌面/ai4
source /opt/ros/noetic/setup.bash
source catkin_ws/devel/setup.bash
source data/radar/<RUN_DIR>/connection.bash
/usr/bin/python3 test/flow/M7-M8/python/run_m7_m8.py
```

`run_m7_m8.py` 起 `guidance_modules.launch`（含 state_machine、control_mux 在内的模块
1–8）与 `pose_relay.py`。Ctrl+C 一并停止。

### 终端 C：实时可视化

```bash
cd /home/demo/桌面/ai4
source /opt/ros/noetic/setup.bash
source catkin_ws/devel/setup.bash
source data/radar/<RUN_DIR>/connection.bash
/usr/bin/python3 test/flow/M7-M8/python/live_panel.py \
    --save test/flow/M7-M8/image/live_panel.png \
    --csv  test/flow/M7-M8/log/timeline.csv
```

## 验证判据

| 验证项 | 观测 | 判据 |
|---|---|---|
| 状态机判定 | 上图 `/state` 时间线 | 切换符合 N/M/K；启动初值 `RADAR_GUIDE`；按变化发布 |
| 仲裁机放行 | 下图放行通道时间线 | `type_mask=3576`（位置类）→ radar；`type_mask=1479`（速度类）→ visual |
| 放行跟随状态 | 两轨上下对齐 | 状态切 `VISUAL_LOCK` → 立即放行 visual；切回 → 放行 radar |

放行通道判据：navigator 位置指令 `type_mask=3576`（含 `IGNORE_VX=0x8`），pid 速度指令
`type_mask=1479`（含 `IGNORE_PX=0x1`）。

## 预期（M0 真实场景，以实际为准）

- 常态 `RADAR_GUIDE`（雷达稳定见 8 字目标 → 有航迹 → 放行 radar）；
- M4 检测满足「置信度>0.8 且 BBox 面积>2%」连续 N 帧 → `VISUAL_LOCK`（放行 visual）——
  能否真实触发取决于目标在画面中的实际表现，触发不了不等于判定错；
- 雷达连续 K 帧丢失 → `SEARCH/RTH`（M0 里目标常在雷达视野，通常不触发）。

## 已知边界

1. ENU/NED 轴差异（M3-01，见 `design/方案设计/一些待修改内容.md`）不阻塞本环节；
2. navigator 位姿硬门槛（M3-02）由 `pose_relay.py` 临时绕过，不改 M3 代码；
3. M0 无 MAVROS（M0-03），`/mavros/setpoint_raw/local` 无订阅者，但发布正常、可视化可订阅；
4. 视觉链节拍 ≈3Hz（M4），状态切换节奏随 M4。
