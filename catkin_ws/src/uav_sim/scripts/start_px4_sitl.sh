#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)
setup_environment() {
    source /opt/ros/noetic/setup.bash
    source "$root/catkin_ws/devel/setup.bash"
    source "$root/lib/venv/env.bash"
}
setup_environment
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
px4_root=${PX4_ROOT:-"$HOME/PX4-Autopilot"}
build="$px4_root/build/px4_sitl_default"
classic="$px4_root/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
if [[ ! -x "$build/bin/px4" || ! -f "$build/build_gazebo-classic/libgazebo_mavlink_interface.so" ]]; then
    echo "缺少已构建的 PX4 SITL 或 Gazebo Classic 插件：$build" >&2
    exit 1
fi
if [[ $(git -C "$px4_root" describe --tags --exact-match HEAD) != v1.14.0 ]]; then
    echo "需要 PX4 v1.14.0 源码及对应 Classic 构建：$px4_root" >&2
    exit 1
fi
export ROS_MASTER_URI=http://127.0.0.1:11357 ROS_IP=127.0.0.1
unset ROS_HOSTNAME ROS_NAMESPACE
export GAZEBO_MASTER_URI=http://127.0.0.1:11358 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=
export GAZEBO_MODEL_PATH="$root/catkin_ws/src/uav_description/models:$classic/models:/usr/share/gazebo-11/models:$HOME/.gazebo/models"
export GAZEBO_PLUGIN_PATH="$build/build_gazebo-classic:/opt/ros/noetic/lib"
export PX4_SIM_MODEL=gazebo-classic_iris PX4_SIM_HOSTNAME=127.0.0.1
exec /usr/bin/python3 "$root/catkin_ws/src/uav_sim/scripts/px4_session.py" "$root" "$build" "$classic" "$@"
