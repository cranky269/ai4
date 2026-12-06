# PX4 SITL 与项目控制接口

## 流程与隔离

`start_px4_sitl.sh` 复用 v1.14.0 的 Iris 动力学、四个电机、IMU、磁力计、气压计、
GPS 和 Gazebo Classic MAVLink 插件，将现有相机与所选 Ray 雷达配置挂载到
Iris `base_link`。Ray 使用 0.02 米径向高斯标准差。场景沿用无柱版本，
`static_uav` 是启动后动态飞行的模型名。目标脚本只写 `target_uav`。

| 接口 | 配置 |
| --- | --- |
| ROS master | `127.0.0.1:11357` |
| Gazebo master | `127.0.0.1:11358` |
| Iris 模拟器 MAVLink | TCP `127.0.0.1:4560` |
| MAVROS ↔ PX4 onboard | UDP `127.0.0.1:14540` ↔ `127.0.0.1:14580` |
| 飞控目标 | PX4 instance 0，系统 1，组件 1 |
| ROS 飞控命名空间 | `/mavros` |

准备阶段核验端口并锁定同工作区的第二实例。PX4 使用逐轮运行目录和参数文件。
Classic 的 TCP 插件对 `inet_addr` 结果再次调用 `htonl`，本机小端版本在生成场景时
按这一实现配置模拟器回环绑定。MAVROS 连接串直接指定两个回环地址。

M0 的 `--sim-gnss-height-accuracy` 通过该启动入口加载本地 Classic GPS 插件，并在
EKF2 启动前设置 GNSS 位置噪声下限。Gazebo GPS 继续使用原有噪声及延迟，垂直精度
声明从 1 m 改为 0.10 m。PX4 v1.14.0 取垂直精度与 `1.5 × EKF2_GPS_P_NOISE` 的
较大值，故两处合起来调整 GNSS 高度观测方差。水平精度声明 1 m 仍决定水平融合权重。
配置限于该仿真机型。省略选项可运行原生参数基线。

## 位姿和命令边界

`/mavros/local_position/pose` 保留 native local ENU / body FLU。
Gazebo Classic GPS 用 world Y 计算北向、world X 计算东向。适配器在有效估计且
模型着地时用约两秒仿真样本估计 world/local 平移。非零出生点和落稳后的高度
都进入标定。机头朝向可非零，机头航向和 ENU 轴定义分别处理。四元数源于 MAVROS
估计。磁航向或高度估计偏差可通过飞行 CSV 与同轮 Gazebo 真值比较。

M3 的位置输出位于 `/px4_sitl/radar_world`。适配后的本地位置候选发布至
`/ctrl/radar`，保持 position-only 掩码。M6 的机体速度位于
`/px4_sitl/visual_body`，适配后的 `/ctrl/visual` 使用 PX4 v1.14 支持的
`FRAME_BODY_NED`。两路仍按 ROS ENU 或 FLU 填值，MAVROS 执行 ENU/NED 或 FLU/FRD
转换，PX4 按当前航向处理机体速度。M7 原样转发选中候选。[MAVROS 1.19.0 源码](https://github.com/mavlink/mavros/blob/1.19.0/mavros/src/plugins/setpoint_raw.cpp)

`/radar/points` 由原 Ray bridge 按真实扫描的 world 姿态生成。
`/radar/uav_pose_world` 是该扫描反解的模型位姿。M3 输入
`/px4_sitl/observer_pose_world` 是 MAVROS 位姿变换得到的世界估计。
相机光学轴和雷达安装轴通过机体固定外参表达。

## 运行阶段

墙钟循环以 50 Hz 发布可用 setpoint，同时用 `/clock` 和真实估计状态核对预流及起飞。
同一业务运行中，由 M7 先转发起飞候选，再接收原 M8 的状态与原算法候选。
基础验飞模式单独启动，最终话题唯一发布者为 `/px4_basic_test`。
位姿不新鲜或候选断流时，适配不再发送该流，PX4 自行应用其 OFFBOARD 失效保护。
停机请求进入 `AUTO.LAND`，以状态遥测核对着地和自动上锁。[PX4 v1.14 OFFBOARD](https://docs.px4.io/v1.14/en/flight_modes/offboard)

受控 M8 切换验证在单独的 `--radar-only` 会话进行。待起来后，从新终端加载该轮
`connection.bash` 与 ROS/Catkin 环境，运行
`/usr/bin/python3 test/uav_sim/px4_sitl/check_controlled_switch.py <本轮目录>`。
输出 `controlled_switch.csv` 记录受控检测、M8 状态、最终 MAVROS setpoint 帧和
Gazebo 真值位移。

## 依赖与首次构建

当前入口使用 Ubuntu 20.04、ROS Noetic、Gazebo Classic 11、MAVROS 1.19.0 和已构建的 PX4 v1.14.0 Classic Iris。安装与构建步骤见 [M0 PX4 依赖](../../../scripts/冲突库下载/冲突库汇总.md#m0-px4-sitl-联调2026-12-03)。启动脚本默认查找 `~/PX4-Autopilot`，也可用 `PX4_ROOT` 选择同版本安装。GNSS 高度 overlay 需要已构建的 Classic 插件及其 `compile_commands.json` 和 Ninja，生成物位于 `data/px4_sitl/classic-gps-overlay/`。

M0 的隔离依赖位于 `lib/venv/sensor_python`，使用如下入口核对现有环境。可视化另需能连接图形桌面，以及 ROS Noetic 的 RViz Python bindings 和 PyQt5。

```bash
bash scripts/冲突库下载/install_m0_deps.sh --check
```

## 传感器与场景

基础及采集模式使用 `--radar-profile long` 时加载 [长距雷达 YAML](../../../catkin_ws/src/uav_sim/config/radar_long.yaml)，量程 225 m，扫描 7°×3°，57×121 射线，标称 2 次/仿真秒。点云为首个碰撞面上的几何回波，含独立 0.02 m 径向高斯噪声。目标出扫描扇区时仍可能收到地面回波。相机可见性与雷达目标盒命中分别判定。

`--camera-profile wide` 为原 640×480、60° 广角，`tele10` 为 Gazebo 原生 1920×1080、10° 长焦，采集及长焦的远裁剪面为 250 m。实时接口为 `/camera/image_raw`、`/camera/camera_info`、`/radar/points` 和 `/radar/uav_pose_world`，雷达点云为 world XYZ 米制坐标。加载本次运行目录中的 `connection.bash` 后，可在另一终端用 ROS 工具订阅。基础模式使用 `--world-x`、`--world-y`、`--world-z` 设置出生位置（米），以 `--world-yaw` 设置出生航向（弧度），`--seconds` 以完成基础航点后的墙钟秒计。采集模式以场景表中的 world ENU 米与航向度数为准。

`--gui` 启动 Gazebo GUI 和订阅相同话题的相机、雷达窗口。查看器只订阅实时数据，独立采集器负责写原始 PNG 和点云。旧运动学适配接口见 [雷达逐帧世界位姿](雷达逐帧世界位姿.md)。

## 采集记录

逐组 `configuration.json` 保存实际场景和相机配置，`calibration.json` 保存实测内参与固定安装外参。`frames.jsonl` 与结束后的 `frames.json` 保存计划仿真时刻、原始相机时间戳、双机和相机的 world 位姿、标定、目标像素框及可见性标签。双机位姿从同一条 `/gazebo/model_states` 按接收仿真时钟在 100 ms 内配对。相机消息按递增源时间戳去重，相同内容的不同时间戳仍保留并标 `repeated_png`。

`radar.jsonl` 索引含 world XYZ 和目标盒匹配掩码的 `radar-*.npz`。近时扫描引用容差为 ±320 ms，时差为雷达减相机。是否配对和扫描内目标盒匹配点数分别保存在 `radar_status` 和 `radar_target_box_points`。目标像素框基于原图绿色像素，出视场、贴边、遮挡和投影可见但像素证据不足均有独立标签。

批量中断后，用原场景、相机、雷达、拍摄计划和输出目录追加 `--capture-resume`。运行尝试保留在 `batch.jsonl`，重试另建目录，验收通过后生成 `selected-frames.jsonl`。索引内的图像与清单路径相对于批次目录。正式数据 ZIP 保留分组文件，并在 `run-evidence/` 携带离线审计所需的飞行日志。把解压后的批次目录作为 `audit_capture.py` 的输入即可回读。预检或少量采集可省略 `--capture-batch` 并用 `--capture-scene` 指定场景名，另设 `--capture-count` 及独立的 `--capture-output`。

## 测试索引

- [PX4 位置控制检查](../../../test/uav_sim/px4_sitl/check_position.py) 由启动脚本的 `--mode position-test --sim-gnss-height-accuracy` 运行。加 `--position-hold-sim 600` 验证 600 仿真秒固定保持及 0.18 m 真值误差，记录位置真值、遥测、节点图和传感器 bag。需要时可加 `--trace-resources` 保存进程资源轨迹。
- [传感器回读](../../../test/uav_sim/px4_sitl/inspect_position_sensors.py) 接受位置测试运行目录和 `--total-check`，导出 PNG、NPZ 和配对记录。[位置与 ULog 审计](../../../test/uav_sim/px4_sitl/audit_position.py) 使用安装脚本的 `--position-audit` 隔离依赖，运行时将 `lib/venv/position_audit` 加入 `PYTHONPATH`。
- [雷达 world 回归](../../../test/uav_sim/radar_pose/README.md) 包含物理步真值对照、真实扫描 XYZ 独立重建和离线记录器测试。

## 联调启动选项

`--gui` 同时启用 Gazebo 和实时传感器窗口。联调时也可单独用 `--gazebo-gui` 开启 Gazebo，或用 `--viewer` 开启相机与 world 雷达点云。基础和采集模式的相机与雷达使用独立显示窗口。

上游联调参数 `--mpc-xy-vel-max`（m/s）和 `--ekf2-gnd-eff-dz`（m）写入本轮 PX4 启动脚本。默认不覆写，后者与位置测试参数 `--position-ground-effect-dz` 互斥。联调入口见 [M7–M8 测试说明](../../../test/flow/M7-M8/readme.md)。
