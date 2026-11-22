#!/usr/bin/env bash
# 让 gazebo_ros / gazebo_plugins 在系统没有安装的情况下可用。
#
# 背景：这台机器只装了 gazebo classic 本体（/usr/bin/gzserver），没有
# ros-humble-gazebo-ros-pkgs，而且当前会话没有 sudo。所以把三个 deb
# 解包到了 ~/.gazebo_ros_local/root/opt/ros/humble，这里把它挂进环境。
#
# 用法（每个新终端都要 source 一次，bash / zsh 都支持）：
#     source src/gps_sim/scripts/sim_env.sh
#
# 注意：zsh 里不能 source setup.bash（它靠 BASH_SOURCE 定位自己，在 zsh 里
# 是空的，结果什么也不做），必须用 setup.zsh，所以下面按当前 shell 选文件。

GAZEBO_ROS_PREFIX="${GAZEBO_ROS_PREFIX:-$HOME/.gazebo_ros_local/root/opt/ros/humble}"
GPS_WS="${GPS_WS:-$HOME/projects/projects/gps_ws}"

if [ ! -d "$GAZEBO_ROS_PREFIX" ]; then
  echo "[sim_env] 找不到 $GAZEBO_ROS_PREFIX，请先解包 gazebo_ros 的 deb" >&2
  return 1 2>/dev/null || exit 1
fi

if [ -n "${ZSH_VERSION:-}" ]; then
  _sim_setup="zsh"
else
  _sim_setup="bash"
fi

# shellcheck disable=SC1090
source "/opt/ros/humble/setup.${_sim_setup}"
if [ -f "$GPS_WS/install/setup.${_sim_setup}" ]; then
  # shellcheck disable=SC1090
  source "$GPS_WS/install/setup.${_sim_setup}"
fi
unset _sim_setup

export AMENT_PREFIX_PATH="$GAZEBO_ROS_PREFIX:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$GAZEBO_ROS_PREFIX:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$GAZEBO_ROS_PREFIX/lib:${LD_LIBRARY_PATH:-}"
export GAZEBO_PLUGIN_PATH="$GAZEBO_ROS_PREFIX/lib:${GAZEBO_PLUGIN_PATH:-}"
export PYTHONPATH="$GAZEBO_ROS_PREFIX/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:${GAZEBO_MODEL_PATH:-}"

echo "[sim_env] gazebo_ros -> $GAZEBO_ROS_PREFIX"
