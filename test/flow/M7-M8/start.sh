#!/usr/bin/env bash
# =============================================================================
# 一键启动 M7/M8 联调：M0 仿真 → 业务节点(1-8 + 位姿适配) → 可视化
#
# 用法（普通 Ubuntu 终端，需图形桌面）：
#   bash test/flow/M7-M8/start.sh
#
# 退出：可视化窗口按 Ctrl+C。脚本会自动停业务节点；M0 如需一并停，
#       按提示执行 pkill -f start_mounted_radar.sh。
# =============================================================================
set -euo pipefail

REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$REPO"
export DISPLAY="${DISPLAY:-:0}"

LOG_DIR="$REPO/test/flow/M7-M8/log"
mkdir -p "$LOG_DIR"

# ---- 0. 清理残留业务节点（保留 M0 / gzserver）----
echo "[start] 清理残留业务节点（保留 M0）..."
pkill -INT -f "run_m7_m8.py" 2>/dev/null || true
pkill -f "guidance_modules.launch" 2>/dev/null || true
pkill -f "pose_relay.py" 2>/dev/null || true
sleep 3

# ---- 1. 启动 M0（若未运行）----
RUN_DIR=""
if pgrep -x gzserver >/dev/null 2>&1; then
    RUN_DIR="$(ls -td "$REPO"/data/radar/20*/ 2>/dev/null | head -1)"
    echo "[start] M0 已在运行，运行目录: ${RUN_DIR:-未知}"
else
    echo "[start] 启动 M0 仿真（gui:=false）..."
    nohup bash catkin_ws/src/uav_sim/scripts/start_mounted_radar.sh gui:=false \
        > "$LOG_DIR/m0_start.log" 2>&1 &
    echo "[start] 等待 M0 就绪（约 30-60 秒）..."
    for _ in $(seq 1 60); do
        RUN_DIR="$(ls -td "$REPO"/data/radar/20*/ 2>/dev/null | head -1)"
        if [ -n "$RUN_DIR" ] && [ -f "$RUN_DIR/connection.bash" ] \
           && grep -q "READY" "$LOG_DIR/m0_start.log" 2>/dev/null; then
            break
        fi
        sleep 2
    done
    if [ -z "$RUN_DIR" ] || [ ! -f "$RUN_DIR/connection.bash" ]; then
        echo "[start] 错误：M0 未能就绪，请查看 $LOG_DIR/m0_start.log" >&2
        exit 1
    fi
    echo "[start] M0 就绪: $RUN_DIR"
fi

# ---- 2. source 环境 ----
source /opt/ros/noetic/setup.bash
source catkin_ws/devel/setup.bash
source "$RUN_DIR/connection.bash"

# ---- 3. 启动业务节点（后台）----
echo "[start] 启动业务节点（模块 1-8 + 位姿适配）..."
nohup /usr/bin/python3 test/flow/M7-M8/python/run_m7_m8.py \
    > "$LOG_DIR/run_m7_m8.log" 2>&1 &
RUNNER_PID=$!
echo "[start] 业务节点已启动（PID $RUNNER_PID），日志: $LOG_DIR/run_m7_m8.log"

# ---- 4. 可视化（前台，Ctrl+C 退出）----
cleanup() {
    echo
    echo "[start] 停止业务节点..."
    kill -INT "$RUNNER_PID" 2>/dev/null || true
    echo "[start] M0 仍在后台；如需一并停，执行：pkill -f start_mounted_radar.sh"
}
trap cleanup EXIT INT TERM

echo "[start] 等待业务节点起来（detector 加载模型约需 30 秒）..."
sleep 8
echo "[start] 启动可视化 live_panel（Ctrl+C 退出）..."
/usr/bin/python3 test/flow/M7-M8/python/live_panel.py \
    --save "$REPO/test/flow/M7-M8/image/live_panel.png" \
    --csv  "$REPO/test/flow/M7-M8/log/timeline.csv"
