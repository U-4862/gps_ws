#!/usr/bin/env bash
# ============================================================================
# build-test.sh —— 单独构建 TestChassis 自测程序（g++ 直编，不经 CMake/colcon）
#
# 为什么不再走 CMake：
#   src/Test/ 已经从 colcon 编译链里移出去了（src/gps/CMakeLists.txt 里没有
#   test_chassis target）。移出去的原因见那份 CMakeLists 的注释：TestChassis.cpp
#   里有一份与 SerialChassis.cpp 逐行重复的 encode()，两份同时参与编译等于给
#   协议留两个真值源。现在协议的唯一实现是 src/Chassis/SerialChassis.cpp。
#
#   所以本脚本不再 `cmake --target test_chassis`（那条 target 已经不存在，
#   而目标路径上留着旧二进制时 make 会静默返回 0，属于假成功），
#   改成用 g++ 直接把这些源文件编成一个自测程序。
#
#   好处：不需要 source ROS、不需要串口、不碰 colcon 的 build/install。
#
# 用法：
#   scripts/build-test.sh               # 构建（Debug，不运行）
#   scripts/build-test.sh --run         # 构建后跑一遍自测
#   scripts/build-test.sh --release     # Release 构建
#   scripts/build-test.sh --clean       # 删掉独立构建目录重来
#   scripts/build-test.sh --install     # 装到 install/gps/lib/gps/
#   scripts/build-test.sh --clean --release --run
#
#   # 把参数透传给 test_chassis 本身（-- 之后的部分原样传递，隐含 --run）
#   scripts/build-test.sh -- --live /dev/ttyUSB0
#   scripts/build-test.sh -- --live /dev/ttyUSB0 50 5   # 摇杆量 50，发 5 秒
#
# 退出码（和 test_chassis 一致，方便脚本判断）：
#   0  自测（及实发）全部成功
#   1  编译失败 / 自测有失败项
#   2  实发阶段失败：串口设备不存在 / 无权限 / 打不开 / 写失败
#   3  参数错误
#
# 产物：
#   .build-test/test_chassis
#
# 注意：这个脚本和 colcon 的 build/ install/ 完全隔离，互不干扰。
# ============================================================================
set -euo pipefail

HERE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
WS="$(dirname "$HERE")"
SRC="$WS/src/gps/src"
BUILD_DIR="$WS/.build-test"
TARGET="test_chassis"

# ---------------------------------------------------------------- 源文件
# 只编这一份自测程序需要的东西，不拉 gps_node / 行为树 / ROS。
# SerialChassis.cpp 必须在内：TestChassis.cpp 现在转发 chassis_protocol::encode /
# check_sum_of，把重复实现删掉了，符号只由 SerialChassis.cpp 提供。
SRCS=(
    "$SRC/Test/test.cpp"
    "$SRC/Test/TestChassis.cpp"
    "$SRC/Chassis/SerialChassis.cpp"
    "$SRC/SerialPort/usart.cpp"
)

# ---------------------------------------------------------------- 参数
DO_RUN=0
DO_CLEAN=0
DO_INSTALL=0
BUILD_TYPE=Debug
EXTRA_ARGS=()          # "--" 之后的参数，原样交给 test_chassis

while [ "$#" -gt 0 ]; do
    arg="$1"
    shift
    case "$arg" in
        --)
            # 剩余全部透传给二进制（典型：-- --live /dev/ttyUSB0）
            EXTRA_ARGS=("$@")
            break
            ;;
        --run|-r)     DO_RUN=1 ;;
        --clean|-c)   DO_CLEAN=1 ;;
        --install|-i) DO_INSTALL=1 ;;
        --release)    BUILD_TYPE=Release ;;
        --debug)      BUILD_TYPE=Debug ;;
        -h|--help)
            # 打印文件头注释，直到第一行非注释（不写死行号，改注释不会错位）
            awk 'NR==1{next} /^#/ { sub(/^# ?/, ""); print; next } { exit }' "$0"
            exit 0
            ;;
        *)
            echo "未知参数: $arg（用 --help 看用法）" >&2
            echo "提示：要传参数给 test_chassis，用 -- 分隔，例如：" >&2
            echo "      $0 --run -- --live /dev/ttyUSB0" >&2
            exit 3
            ;;
    esac
done

# 带了透传参数就意味着要跑程序
if [ "${#EXTRA_ARGS[@]}" -gt 0 ]; then
    DO_RUN=1
fi

# ---------------------------------------------------------------- 环境检查
if ! command -v g++ >/dev/null 2>&1; then
    echo "✗ 没装 g++" >&2
    exit 1
fi

for f in "${SRCS[@]}"; do
    if [ ! -f "$f" ]; then
        echo "✗ 找不到源文件: $f" >&2
        exit 1
    fi
done

# ---------------------------------------------------------------- 清理
if [ "$DO_CLEAN" -eq 1 ] && [ -d "$BUILD_DIR" ]; then
    echo "→ 清理 $BUILD_DIR"
    rm -rf "$BUILD_DIR"
fi

mkdir -p "$BUILD_DIR"
BIN="$BUILD_DIR/$TARGET"

# ---------------------------------------------------------------- 编译
if [ "$BUILD_TYPE" = "Release" ]; then
    OPT_FLAGS=(-O2 -DNDEBUG)
else
    OPT_FLAGS=(-O0 -g)
fi

echo "→ 编译 $TARGET（$BUILD_TYPE，g++ 直编）"
set +e
g++ -std=c++17 -Wall -Wextra \
    "${OPT_FLAGS[@]}" \
    -I "$SRC" -I "$SRC/Test" \
    "${SRCS[@]}" \
    -pthread \
    -o "$BIN"
rc=$?
set -e

if [ "$rc" -ne 0 ]; then
    echo "✗ 编译失败（g++ 退出码 $rc）" >&2
    exit 1
fi

if [ ! -x "$BIN" ]; then
    echo "✗ 编译完成但找不到可执行文件: $BIN" >&2
    exit 1
fi
echo "  ✓ $BIN"

# ---------------------------------------------------------------- 安装
if [ "$DO_INSTALL" -eq 1 ]; then
    DEST="$WS/install/gps/lib/gps"
    echo "→ 安装到 $DEST/"
    mkdir -p "$DEST"
    cp -f "$BIN" "$DEST/$TARGET"
    chmod +x "$DEST/$TARGET"
    echo "  ✓ $DEST/$TARGET"
fi

# ---------------------------------------------------------------- 运行
if [ "$DO_RUN" -eq 1 ]; then
    if [ "${#EXTRA_ARGS[@]}" -gt 0 ]; then
        echo "→ 运行（透传参数：${EXTRA_ARGS[*]}）"
    else
        echo "→ 运行自测"
    fi
    echo "------------------------------------------------------------"
    set +e
    # ${arr[@]+...} 防止老 bash 在 set -u 下把空数组当未定义变量
    "$BIN" ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}
    rc=$?
    set -e
    echo "------------------------------------------------------------"
    # 退出码和 test_chassis 约定一致：0 成功 / 1 自测失败 / 2 实发失败
    case "$rc" in
        0) echo "✓ 运行成功" ;;
        1) echo "✗ 自测有失败项（见上）" >&2 ;;
        2) echo "✗ 实发失败：串口设备不存在 / 无权限 / 打不开 / 写失败（见上）" >&2 ;;
        *) echo "✗ 退出码 $rc（见上）" >&2 ;;
    esac
    exit "$rc"
fi

echo "✓ 完成。运行： $BIN"
echo "  带参数运行： $BIN --live /dev/ttyUSB0 [摇杆量] [秒数]"
