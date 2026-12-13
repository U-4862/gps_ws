#!/usr/bin/env bash
# ============================================================================
# debug-gps-node.sh —— 在终端里用 gdb 起带符号的 gps_node（CLion 之外的兜底）
#
# 为什么需要：
#   CLion 的 Debug 配置是图形界面里点出来的，换个 IDE / 换台机器就没了。
#   这个脚本把"带符号的二进制 + 正确的 ROS 环境 + gdb"固定成一条命令，
#   既能在终端直接断点，也能把下面的参数照着填进 CLion 的 Run Configuration。
#
# 前提：先构建带调试符号的版本（与 build/ 隔离，不覆盖 Release 产物）：
#   scripts/rosenv colcon build --packages-select gps \
#     --build-base build-debug --install-base install-debug \
#     --cmake-args -DCMAKE_BUILD_TYPE=Debug
#
# 用法：
#   scripts/clion/debug-gps-node.sh                       # gdb 里 run
#   scripts/clion/debug-gps-node.sh --ros-args -p motion_port:=/dev/ttyUSB0
#   GDB_BATCH=1 scripts/clion/debug-gps-node.sh -ex bt    # 非交互，适合 CI 冒烟
# ============================================================================
set -euo pipefail

HERE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd -- "$HERE/../.." && pwd)"
CANDIDATES=(
    "$ROOT/install-debug/gps/lib/gps/gps_node"
    "$ROOT/build-debug/gps/gps_node"
    "$ROOT/build-debug/gps/gps_pp_test"
    "$ROOT/install-debug/gps/lib/gps/gps_pp_test"
)
BIN=""
for c in "${CANDIDATES[@]}"; do
    if [ -x "$c" ]; then BIN="$c"; break; fi
done

if [ -z "$BIN" ]; then
    cat >&2 <<EOF
✗ 没找到任何带调试符号的二进制。先构建一份（不会动 build/ 与 install/）：
    $ROOT/scripts/rosenv colcon build --packages-select gps \\
      --build-base build-debug --install-base install-debug \\
      --cmake-args -DCMAKE_BUILD_TYPE=Debug
  若卡在 undefined reference to SerialChassis::…，那是 gps_node target
  缺 src/Chassis/SerialChassis.cpp（迁移未完成），细节见 docs/clion-setup.md 4.1。
  这个缺口存在时可以先只编测试目标：
    $ROOT/scripts/rosenv cmake --build build-debug/gps --target gps_pp_test
EOF
    exit 1
fi

case "$BIN" in
    *gps_pp_test)
        echo "· 用的调试目标是 gps_pp_test（gps_node 当前链接缺 SerialChassis.cpp，见 docs/clion-setup.md 4.1）" >&2
        ;;
esac

# 确认符号真的在（Release 的 -O3 -DNDEBUG 会让断点乱跳，这里直接拦下来）
if command -v file >/dev/null 2>&1; then
    if ! file "$BIN" | grep -q 'not stripped'; then
        echo "⚠ $BIN 看起来被 strip 了，断点可能不可用" >&2
    fi
fi

GDB_ARGS=(-q)
if [ "${GDB_BATCH:-0}" = "1" ]; then
    GDB_ARGS+=(-batch)
fi
if [ "${GDB_NO_RUN:-0}" = "1" ]; then
    # 只加载符号不启动程序，用来验证调试信息是否可用（CI / 自检）
    GDB_ARGS+=(-ex 'info line main')
else
    GDB_ARGS+=(-ex run)
fi

# 环境交给 rosenv（隔离，零残留），gdb 拿到的就是 ros2 run 同等环境
exec "$ROOT/scripts/rosenv" gdb "${GDB_ARGS[@]}" --args "$BIN" "$@"
