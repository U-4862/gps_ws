#!/usr/bin/env bash
# ============================================================================
# test-pp.sh —— PurePursuit 测试入口（离线仿真 / 实机跑）
#
# 两种模式：
#   --sim   离线仿真（默认）：g++ 直编 src/gps/test/pp_sim.cpp，不需要 ROS、
#           不需要串口、不需要车。扫参数网格，出「到没到 / 偏多远 / 抖不抖」。
#   --live  实机跑 gps_pp_test（要 /dev/ttyUSB0 + ROS 2 + 已构建的包）。
#
# 用法：
#   scripts/test-pp.sh                    # 仿真，完整报告
#   scripts/test-pp.sh --trace            # 仿真 + 打印前 1.5s 的逐帧指令
#   scripts/test-pp.sh --live             # 实机跑一遍（30s 超时）
#   scripts/test-pp.sh --live --bag       # 实机跑并录 rosbag（推荐）
#   scripts/test-pp.sh --live --device /dev/ttyUSB1   # 只做占用/权限预检
#
# 退出码：
#   0  仿真跑完 / 实机正常结束
#   1  编译失败
#   2  实机前置条件不满足（设备不存在 / 无权限 / 被占用 / 没找到可执行文件）
#
# 提醒：Gps_node.cpp 里串口路径是硬编码的 /dev/ttyUSB0，--device 只用于预检，
#       改不了它实际打开的口。
# ============================================================================
set -euo pipefail

HERE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
WS="$(dirname "$HERE")"
SRC="$WS/src/gps/src"
TEST="$WS/src/gps/test"
BUILD_DIR="$WS/.build-test"
BIN="$BUILD_DIR/pp_sim"

MODE=sim
DO_TRACE=0
DO_BAG=0
DEVICE=/dev/ttyUSB0

while [ "$#" -gt 0 ]; do
    arg="$1"
    shift
    case "$arg" in
        --sim)     MODE=sim ;;
        --live)    MODE=live ;;
        --trace)   DO_TRACE=1 ;;
        --bag)     DO_BAG=1 ;;
        --device)
            DEVICE="${1:-}"
            if [ -z "$DEVICE" ]; then echo "✗ --device 需要参数" >&2; exit 2; fi
            shift
            ;;
        -h|--help)
            awk 'NR==1{next} /^#/ { sub(/^# ?/, ""); print; next } { exit }' "$0"
            exit 0
            ;;
        *) echo "未知参数: $arg（用 --help 看用法）" >&2; exit 2 ;;
    esac
done

# ============================================================================
# 离线仿真
# ============================================================================
run_sim() {
    if ! command -v g++ >/dev/null 2>&1; then
        echo "✗ 没装 g++" >&2
        exit 1
    fi

    mkdir -p "$BUILD_DIR"
    echo "→ 编译 pp_sim（g++ 直编，不经过 colcon）"
    if ! g++ -std=c++17 -O2 -Wall -Wextra \
            -I "$SRC" \
            "$TEST/pp_sim.cpp" "$SRC/Nav/PurePursuit.cpp" \
            -o "$BIN"; then
        echo "✗ 编译失败" >&2
        exit 1
    fi
    echo "  ✓ $BIN"
    echo

    if [ "$DO_TRACE" -eq 1 ]; then
        "$BIN" --trace
    else
        "$BIN"
    fi
}

# ============================================================================
# 实机
# ============================================================================
run_live() {
    local fail=0

    echo "→ 实机前置检查"
    echo "  串口: $DEVICE"

    if [ ! -e "$DEVICE" ]; then
        echo "  ✗ 设备不存在（没插 / 没枚举）"
        fail=1
    else
        echo "  ✓ 设备存在"
        if [ ! -r "$DEVICE" ] || [ ! -w "$DEVICE" ]; then
            echo "  ✗ 当前用户没有读写权限；修法：sudo usermod -aG dialout \$USER 后重新登录"
            fail=1
        else
            echo "  ✓ 当前用户可读写"
        fi
        # 一条 tty 只能有一个读者，被占着会互相踩
        if command -v fuser >/dev/null 2>&1; then
            local users
            users="$(fuser "$DEVICE" 2>/dev/null || true)"
            if [ -n "$users" ]; then
                echo "  ✗ 已被这些进程占用: $users"
                fail=1
            else
                echo "  ✓ 没被占用"
            fi
        fi
    fi

    if [ -z "${ROS_DISTRO:-}" ]; then
        if [ -f /opt/ros/humble/setup.bash ]; then
            echo "  ! 当前 shell 没 source ROS，脚本内临时 source"
            set +u
            # shellcheck disable=SC1091
            . /opt/ros/humble/setup.bash
            set -u
        else
            echo "  ✗ 找不到 /opt/ros/humble/setup.bash"
            fail=1
        fi
    fi

    if [ -f "$WS/install/setup.bash" ]; then
        set +u
        # shellcheck disable=SC1091
        . "$WS/install/setup.bash"
        set -u
    fi

    if ! ros2 pkg executables gps 2>/dev/null | grep -q gps_pp_test; then
        echo "  ✗ 没找到 gps_pp_test，先跑： colcon build --packages-select gps"
        fail=1
    else
        echo "  ✓ gps_pp_test 可执行"
    fi

    if [ "$fail" -ne 0 ]; then
        echo
        echo "✗ 前置条件不满足，不启动（避免车突然动）" >&2
        exit 2
    fi

    echo
    echo "→ 启动 gps_pp_test（30s 超时，相机/雷达别乱动）"
    echo "  提醒：Ctrl-C 也会走 main 末尾的零速帧"
    echo "------------------------------------------------------------"

    if [ "$DO_BAG" -eq 1 ]; then
        local bag="$WS/.roslog/pp_$(date +%Y%m%d_%H%M%S)"
        mkdir -p "$WS/.roslog"
        echo "→ 同时录 bag 到 $bag"
        echo "------------------------------------------------------------"
        set +e
        ros2 run gps gps_pp_test &
        local pid=$!
        timeout 35s ros2 bag record -o "$bag" /odom_map /livox/imu 2>/dev/null
        wait "$pid"
        local rc=$?
        set -e
        echo "------------------------------------------------------------"
        echo "  bag: $bag   退出码: $rc"
    else
        set +e
        ros2 run gps gps_pp_test
        local rc=$?
        set -e
        echo "------------------------------------------------------------"
        echo "  退出码: $rc"
    fi
}

case "$MODE" in
    sim)  run_sim ;;
    live) run_live ;;
esac
