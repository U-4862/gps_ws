#!/usr/bin/env bash
# 一条命令起仿真：自动 source 环境，再把参数原样转给 ros2 launch。
#
#     ./src/gps_sim/scripts/run_sim.sh                 # 带界面
#     ./src/gps_sim/scripts/run_sim.sh gui:=false      # 无界面
#     ./src/gps_sim/scripts/run_sim.sh gui:=false \
#         odom_topic:=/odom_map motion_model:=planar
set -e

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "$HERE/sim_env.sh"

exec ros2 launch gps_sim gps_sim.launch.py "$@"
