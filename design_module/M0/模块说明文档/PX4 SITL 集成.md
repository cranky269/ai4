# PX4 SITL 与项目控制接口

## 流程与隔离

`start_px4_sitl.sh` 复用 v1.14.0 的 Iris 动力学、四个电机、IMU、磁力计、气压计、
GPS 和 Gazebo Classic MAVLink 插件，将现有相机与 181×25 Ray 雷达移植到
Iris `base_link`。Ray 使用项目默认的 0.02 米径向高斯标准差。场景沿用无柱版本，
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
