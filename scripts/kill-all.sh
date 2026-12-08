#!/usr/bin/env bash
# -*- coding: utf-8 -*-
# 一键完全关闭：雷达驱动 → FAST_LIO → odom relay → 测试/点动脚本 → 底盘节点。
#
# 为什么要它：FAST_LIO 漏关一个，/Odometry 就会有两个发布者（各 10 Hz，合起来
# 20 Hz），odom_to_map 交替转发，位姿在两个平行地图之间来回跳 —— 表现是车明明
# 在直走，odom 位置却瞬移 1 m，纯追踪于是疯狂打转、末端绕圈、判不了到达。
# 每轮真机测试前，先把我这个脚本跑一遍。
#
# 用法：
#   bash scripts/kill-all.sh              # 只清本工作空间 + 雷达/LIO 链路
#   bash scripts/kill-all.sh --all-ros    # 顺带清掉所有 ros2 launch/run 与 daemon
#   bash scripts/kill-all.sh --dry-run    # 只列出会杀谁，不动手
#   bash scripts/kill-all.sh --keep-lio   # 保留 FAST_LIO/雷达（只停测试脚本）
#
# 退出码：0 全清干净；1 还有残留。

set -uo pipefail

DRY=0
ALL_ROS=0
KEEP_LIO=0
for a in "$@"; do
  case "$a" in
    --dry-run) DRY=1 ;;
    --all-ros) ALL_ROS=1 ;;
    --keep-lio) KEEP_LIO=1 ;;
    -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "未知参数：$a" >&2; exit 2 ;;
  esac
done

# 先杀上层包装（ros2 run / ros2 launch），再杀真身，避免包装层反复拉起
WRAPPERS=(
  'ros2 run '
  'ros2 launch '
)

NODES=(
  'fastlio_mapping'
  'livox_ros_driver2_node'
  'odom_to_map\.py'
  'path-follow\.py'
  'chassis-jog\.py'
  'chassis-scan\.py'
  'chassis-spin\.py'
  'axis-probe\.py'
  'gpsnode_sim\.py'
  'gps_pp_test'
  'gps-test-bag\.sh'
  'test-gpsnode\.sh'
  'ros2 bag record'
  'rosbag2_transport'
)

LIO=(
  'fastlio_mapping'
  'livox_ros_driver2_node'
  'odom_to_map\.py'
)

JOIN=''
for p in "${WRAPPERS[@]}" "${NODES[@]}"; do JOIN+="${JOIN:+|}$p"; done

snapshot() {
  ps -eo pid,etimes,args --no-headers 2>/dev/null \
    | grep -E "$JOIN" \
    | grep -vE 'grep|kill-all' \
    || true
}

echo "=== 杀之前 ==="
BEFORE="$(snapshot)"
if [ -z "$BEFORE" ]; then
  echo "（没有相关进程）"
else
  echo "$BEFORE" | awk '{pid=$1; et=$2; sub(/^[ \t]*[0-9]+[ \t]+[0-9]+[ \t]+/, ""); printf "  %-7s %5ss  %s\n", pid, et, $0}'
fi

if [ "$DRY" = 1 ]; then
  echo "（--dry-run，不动手）"
  exit 0
fi

# 1) TERM 包装层
for p in "${WRAPPERS[@]}"; do
  pkill -TERM -f -- "$p" 2>/dev/null || true
done
sleep 1.2

# 2) TERM 真身
for p in "${NODES[@]}"; do
  if [ "$KEEP_LIO" = 1 ]; then
    keep=0
    for l in "${LIO[@]}"; do [ "$p" = "$l" ] && keep=1; done
    [ "$keep" = 1 ] && continue
  fi
  pkill -TERM -f -- "$p" 2>/dev/null || true
done
sleep 1.8

# 3) 还没走的，KILL
for p in "${WRAPPERS[@]}" "${NODES[@]}"; do
  if [ "$KEEP_LIO" = 1 ]; then
    keep=0
    for l in "${LIO[@]}"; do [ "$p" = "$l" ] && keep=1; done
    [ "$keep" = 1 ] && continue
  fi
  pkill -KILL -f -- "$p" 2>/dev/null || true
done
sleep 1.0

# 清 FastDDS 共享内存残留：端口文件被删/残留会让新进程报
#   [RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_portXXXX: open_and_lock_file failed
# 此时即使话题对，节点之间也连不上。全清之后再删才安全。
shm_n=0
for f in /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_port*; do
  [ -e "$f" ] || continue
  rm -f "$f" 2>/dev/null && shm_n=$((shm_n + 1))
done
[ "$shm_n" -gt 0 ] && echo "✓ 清掉 $shm_n 个 /dev/shm FastDDS 残留文件"

if [ "$ALL_ROS" = 1 ]; then
  pkill -TERM -f -- 'ros2 ' 2>/dev/null || true
  sleep 1.0
  pkill -KILL -f -- 'ros2 ' 2>/dev/null || true
  if command -v ros2 >/dev/null 2>&1; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash 2>/dev/null || true
    timeout 8 ros2 daemon stop >/dev/null 2>&1 || true
  fi
fi

echo
echo "=== 杀之后 ==="
AFTER="$(snapshot)"
if [ -z "$AFTER" ]; then
  echo "✓ 清干净了"
else
  echo "$AFTER" | awk '{pid=$1; et=$2; sub(/^[ \t]*[0-9]+[ \t]+[0-9]+[ \t]+/, ""); printf "  ✗ %-7s %5ss  %s\n", pid, et, $0}'
fi

echo
if fuser -v /dev/ttyUSB0 >/dev/null 2>&1; then
  echo "⚠ /dev/ttyUSB0 仍被占用："
  fuser -v /dev/ttyUSB0 2>&1 | sed 's/^/    /'
else
  echo "✓ /dev/ttyUSB0 已释放"
fi

echo "提示：ros2 topic list 里如果还挂着 /odometry 之类的幽灵话题，是 DDS 缓存，"
echo "      不影响；确认干净后按下面的顺序重起。"
echo
echo "  # 1) 雷达 + LIO"
echo "  setsid bash -c 'source /home/w/ws_livox/install/setup.bash && exec ros2 launch livox_ros_driver2 msg_MID360_launch.py' >/tmp/gpsup/livox.log 2>&1 &"
echo "  setsid bash -c 'source /home/w/scurmlio_ws/install/setup.bash && exec ros2 run fast_lio fastlio_mapping --ros-args --params-file /home/w/projects/projects/gps_ws/config/fastlio_mid360.yaml' >/tmp/gpsup/lio.log 2>&1 &"
echo "  # 2) 等 IMU Initial Done，再起 relay"
echo "  setsid python3 scripts/odom_to_map.py >/tmp/gpsup/relay.log 2>&1 &"
echo "  # 3) 确认只有一个发布者、10 Hz"
echo "  ros2 topic info /Odometry | head -3; ros2 topic hz /odom_map"

[ -z "$AFTER" ] && exit 0 || exit 1
