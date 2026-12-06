#!/usr/bin/env bash
# =============================================================================
# 一键启动 PX4 SITL 场景 + M7/M8 可视化（先停旧环境，再开新的）
#
# 用法（在仓库根或任意目录）：
#   bash test/flow/M7-M8/start_px4.sh                        # 雷达模式（默认）
#   bash test/flow/M7-M8/start_px4.sh --model-path <模型路径>  # 完整雷达+视觉
#   bash test/flow/M7-M8/start_px4.sh --gui                    # 开 Gazebo 界面 + 传感器查看器（兼容等价）
#   bash test/flow/M7-M8/start_px4.sh --gazebo-gui             # 只开 Gazebo 界面
#   bash test/flow/M7-M8/start_px4.sh --viewer                 # 只开传感器查看器
#   bash test/flow/M7-M8/start_px4.sh --mpc-xy-vel-max 2.0     # 限制水平最大速度(m/s)
#   bash test/flow/M7-M8/start_px4.sh --sim-gnss-height-accuracy          # 用 GNSS 高度精度配置（改善高度估计）
#   bash test/flow/M7-M8/start_px4.sh --ekf2-gnd-eff-dz 0.1               # 设气压地效死区(m)，可与上面共存
#
# 说明：
#   - 启动前先停掉已在运行的 PX4 场景，再启动一个全新实例；
#   - PX4 场景（px4_business.launch）已内置 M7/M8 及全部上游节点，本脚本不再单独起；
#   - 退出可视化窗口（q / Esc / Ctrl+C）后，脚本会停掉 PX4 场景。
# =============================================================================
set -euo pipefail

REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$REPO"
export DISPLAY="${DISPLAY:-:0}"

MODE="radar-only"
MODEL_PATH=""
GUI_ARGS=""
MPC_ARG=""
GNSS_ARG=""
GND_ARG=""
while [ $# -gt 0 ]; do
  case "$1" in
    --model-path) MODEL_PATH="$2"; MODE="model"; shift ;;
    --radar-only) MODE="radar-only" ;;
    --gui) GUI_ARGS="$GUI_ARGS --gui" ;;
    --gazebo-gui) GUI_ARGS="$GUI_ARGS --gazebo-gui" ;;
    --viewer) GUI_ARGS="$GUI_ARGS --viewer" ;;
    --mpc-xy-vel-max) MPC_ARG="--mpc-xy-vel-max $2"; shift ;;
    --sim-gnss-height-accuracy) GNSS_ARG="--sim-gnss-height-accuracy" ;;
    --ekf2-gnd-eff-dz) GND_ARG="--ekf2-gnd-eff-dz $2"; shift ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
  shift
done

LOG_DIR="$REPO/test/flow/M7-M8/log"
mkdir -p "$LOG_DIR"

stop_scene() {
  pkill -f "start_px4_sitl.sh" 2>/dev/null || true
  pkill -f "px4_session.py" 2>/dev/null || true
  pkill -f "px4_flight.py" 2>/dev/null || true
  pkill -f "roslaunch.*uav_sim" 2>/dev/null || true
  sleep 6
  # 降落清理较慢，超时后强杀；含 roslaunch/业务节点/rosmaster，避免端口残留
  pkill -9 -f "px4_session.py" 2>/dev/null || true
  pkill -9 -f "px4_flight.py" 2>/dev/null || true
  pkill -9 -f "roslaunch.*uav_sim" 2>/dev/null || true
  pkill -9 -f "uav_tracking/scripts/" 2>/dev/null || true
  pkill -9 -f "rosmaster" 2>/dev/null || true
  pkill -9 -f "mavros_node" 2>/dev/null || true
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -x gzclient 2>/dev/null || true
  pkill -9 -f "bin/px4" 2>/dev/null || true
  pkill -9 -f "sitl_gazebo" 2>/dev/null || true
  sleep 3
}
trap 'echo; echo "[start_px4] 停止 PX4 场景..."; stop_scene' EXIT INT TERM

# ---- 0. 检查残留 PID，有则先清理 ----
STALE="$( { pgrep -f "start_px4_sitl.sh|px4_session.py|px4_flight.py|roslaunch.*uav_sim|rosmaster|mavros_node|bin/px4|sitl_gazebo|uav_tracking/scripts/|figure_eight_target|ray_cloud_bridge" 2>/dev/null || true; pgrep -x gzserver 2>/dev/null || true; pgrep -x gzclient 2>/dev/null || true; } | sort -u )"
if [ -n "$STALE" ]; then
  echo "[start_px4] 检测到残留进程 PID：$(echo "$STALE" | tr '\n' ' ')"
  echo "[start_px4] 先清理残留..."
  stop_scene
else
  echo "[start_px4] 未检测到残留进程。"
fi

# ---- 0b. 端口占用自检（清理后仍被占则按 PID 强杀）----
BUSY="$( { ss -ltnp 2>/dev/null | grep -E ':11357|:11358|:4560' || true; ss -lunp 2>/dev/null | grep -E ':14540|:14580' || true; } )"
if [ -n "$BUSY" ]; then
  echo "[start_px4] 警告：端口仍被占用，尝试强制清理：" >&2
  echo "$BUSY" | sed 's/^/    /' >&2
  BUSY_PIDS="$(echo "$BUSY" | grep -oE 'pid=[0-9]+' | cut -d= -f2 | sort -u | tr '\n' ' ' || true)"
  if [ -n "$BUSY_PIDS" ]; then
    kill -9 $BUSY_PIDS 2>/dev/null || true
  fi
  sleep 1
fi

# ---- 1. 记录旧 run 目录，用于区分新实例 ----
OLD_RUN="$(ls -td "$REPO"/data/px4_sitl/20*/ 2>/dev/null | head -1)"

# ---- 2. 启动全新 PX4 场景 ----
launch_scene() {
  rm -f "$LOG_DIR/px4_start.log"
  if [ "$MODE" = "model" ]; then
    nohup bash catkin_ws/src/uav_sim/scripts/start_px4_sitl.sh \
      --mode business --model-path "$MODEL_PATH" $GUI_ARGS $MPC_ARG $GNSS_ARG $GND_ARG \
      > "$LOG_DIR/px4_start.log" 2>&1 &
  else
    nohup bash catkin_ws/src/uav_sim/scripts/start_px4_sitl.sh \
      --mode business --radar-only $GUI_ARGS $MPC_ARG $GNSS_ARG $GND_ARG \
      > "$LOG_DIR/px4_start.log" 2>&1 &
  fi
}

echo "[start_px4] 启动 PX4 场景（mode=$MODE${GUI_ARGS:+ gui:$GUI_ARGS}）..."
launch_scene

# 启动后若因端口占用失败（check_ports 报 Errno 98），清理残留后自动重试一次
sleep 5
if grep -q "Address already in use" "$LOG_DIR/px4_start.log" 2>/dev/null; then
  echo "[start_px4] 检测到端口占用，清理残留后重试启动..."
  stop_scene
  OLD_RUN="$(ls -td "$REPO"/data/px4_sitl/20*/ 2>/dev/null | head -1)"
  launch_scene
fi

# ---- 3. 等待新 run 目录生成 + 起飞进入 BUSINESS ----
echo "[start_px4] 等待场景就绪（PX4 启动 + 起飞约 60-180 秒）..."
RUN=""
for _ in $(seq 1 90); do
  RUN="$(ls -td "$REPO"/data/px4_sitl/20*/ 2>/dev/null | head -1)"
  if [ -n "$RUN" ] && [ "$RUN" != "$OLD_RUN" ] \
     && [ -f "$RUN/connection.bash" ] \
     && grep -q "BUSINESS" "$RUN/flight.log" 2>/dev/null; then
    break
  fi
  sleep 2
done
if [ -z "$RUN" ] || [ "$RUN" = "$OLD_RUN" ] || [ ! -f "$RUN/connection.bash" ]; then
  echo "[start_px4] 错误：场景未能就绪，请查看 $LOG_DIR/px4_start.log" >&2
  exit 1
fi
echo "[start_px4] 场景就绪: $RUN"

# ---- 4. source 环境 ----
source /opt/ros/noetic/setup.bash
source catkin_ws/devel/setup.bash
source "$RUN/connection.bash"

# ---- 5. 起可视化（前台，q/Esc/Ctrl+C 退出）----
echo "[start_px4] 启动 M7/M8 可视化 live_panel（q / Esc / Ctrl+C 退出）..."
/usr/bin/python3 test/flow/M7-M8/python/live_panel.py \
  --save "$REPO/test/flow/M7-M8/image/live_panel.png" \
  --csv  "$REPO/test/flow/M7-M8/log/timeline.csv"
