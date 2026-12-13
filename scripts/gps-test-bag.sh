#!/usr/bin/env bash
# =============================================================================
#  gps-test-bag.sh —— Gps 测试 + rosbag 录制，一键跑
#
#  把「跑一次 gps 测试」和「同一时间窗内录一份 rosbag」合成一个进程入口：
#     起 bag recorder → 跑测试/节点 → 停 bag → 校验 bag → 合并成一份报告
#
#  三种被测对象（--sim / --live / --node 三选一）：
#    --sim    默认。无硬件：pty 垫片 + 假 odom，跑真二进制 gps_pp_test。
#             录的是 gpsnode_sim.py 发的 /odom_map（约 50 Hz）。
#    --live   真机：pty 中继到 /dev/ttyUSB0，跑 gps_pp_test（需 --yes-move 才真发帧）。
#             录真实底盘链路 + 真实 FAST_LIO 的 /livox/imu 等。
#    --node   真机：直接跑生产节点 gps_node（行为树整条链路），录一段 bag 用于调参。
#             必须给 --duration（默认 60 s），否则不知道录到什么时候。
#
#  用法：
#    scripts/gps-test-bag.sh                          # 无硬件跑测试 + 录 bag
#    scripts/gps-test-bag.sh --live --yes-move        # 真机测试 + 录 bag（车会动！）
#    scripts/gps-test-bag.sh --node --duration 120    # 跑 gps_node 录 2 分钟
#    scripts/gps-test-bag.sh --topics /odom_corrected,/livox/imu
#    scripts/gps-test-bag.sh --compress               # zstd 压缩（省盘，调参时基本不用）
#    scripts/gps-test-bag.sh --bag-dir /data/bags/run1
#
#  产物（默认都在 test-reports/<时间戳>/ 下，已在 .gitignore）：
#    gpsnode/            测试自身的归档（report.md / frames.csv / summary.json）
#    bag/                rosbag2（sqlite3），内含 metadata.yaml
#    bag.log             recorder 的原始日志
#    bag-info.txt        ros2 bag info 原文
#    bag-report.md       两者合并的结论表
#
#  退出码：0 测试 PASS（bag 至少有消息）、1 测试 FAIL、2 前置条件不满足、
#          3 仅告警且 --strict、4 bag 一条消息都没有（测试结论另算）
# =============================================================================
set -uo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPORT_ROOT="$WS/test-reports"
TEST_SH="$WS/scripts/test-gpsnode.sh"

MODE="sim"
STRICT=0
QUIET=0
YES_MOVE=0
ALLOW_NO_ODOM=0
COMPRESS=0
DURATION=0
TIMEOUT=50
TOPICS_OVERRIDE=""
BAG_DIR=""
# 真机到达判定：终点取 Gps_node.cpp 里 tst_path_1 的最后一个点 (1.5, 0.8)。
# --live 下 summary.json 的 arrived 只在仿真有效（odom_sent=0），所以到没到要从 bag 里算。
GOAL_XY="1.5,0.8"
ARRIVE_TOL="0.15"
REQUIRE_ARRIVAL=0
ODOM_CHECK="$WS/scripts/bag-odom-check.py"

# 值得录的白名单：gps 链路读的、行为树要看的、复盘时要对齐的。
# 不存在的 topic 不用管——recorder 会等；一直没出现就等于没录到，报告里会写。
# /livox/lidar 必须在列：它是雷达原始点云，事后复算建图/净空/障碍的唯一依据，
# 没有它就只能拿到 /livox/imu（2026-12-13 用户要求：每次实测原始保留雷达数据）。
DEFAULT_TOPICS=(/livox/lidar /livox/imu /odom_corrected /Odometry /odom_map /cmd_vel /tf /tf_static /joy)

if [ -t 1 ]; then
    C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'; C_D=$'\033[2m'; C_0=$'\033[0m'
else
    C_R=""; C_G=""; C_Y=""; C_D=""; C_0=""
fi

usage() { awk 'NR>1 && /^#/ { sub(/^# ?/, ""); print; next } NR>1 { exit }' "${BASH_SOURCE[0]}"; }

while [ $# -gt 0 ]; do
    case "$1" in
        --sim)       MODE="sim" ;;
        --live)      MODE="live" ;;
        --node)      MODE="node" ;;
        --yes-move)  YES_MOVE=1 ;;
        --allow-no-odom) ALLOW_NO_ODOM=1 ;;
        --compress)  COMPRESS=1 ;;
        --goal)      GOAL_XY="${2:?--goal 需要 x,y}"; shift ;;
        --arrive-tol) ARRIVE_TOL="${2:?--arrive-tol 需要米数}"; shift ;;
        --require-arrival) REQUIRE_ARRIVAL=1 ;;
        --strict)    STRICT=1 ;;
        --quiet|-q)  QUIET=1 ;;
        --duration)  DURATION="${2:?--duration 需要秒数}"; shift ;;
        --timeout)   TIMEOUT="${2:?--timeout 需要秒数}"; shift ;;
        --topics)    TOPICS_OVERRIDE="${2:?--topics 需要逗号分隔的 topic 名}"; shift ;;
        --bag-dir)   BAG_DIR="${2:?--bag-dir 需要路径}"; shift ;;
        -h|--help)   usage; exit 0 ;;
        *) echo "未知参数：$1（--help 看用法）" >&2; exit 2 ;;
    esac
    shift
done

say() { [ "$QUIET" = 1 ] || printf '%s\n' "$*"; }

# 某个 topic 当前的 publisher 数量（没有就打印 0）
topic_pubs() {
    timeout "${ROS_INFO_TIMEOUT:-5}" ros2 topic info "$1" 2>/dev/null \
        | sed -n 's/.*Publisher count:[[:space:]]*\([0-9][0-9]*\).*/\1/p' \
        | head -1 | grep . || echo 0
}

# 上位机在不在：被测链路真正要吃的 odom 有没有发布者。
# live/sim 跑的是 gps_pp_test，它订阅 /odom_map；node 跑的是 gps_node，默认 /odom_corrected。
require_odom() {
    # sim 模式下 gpsnode_sim.py 自己发 /odom_map（除非 --no-odom），不需要外部上游
    [ "$MODE" = "sim" ] && return 0
    [ "$ALLOW_NO_ODOM" = 1 ] && return 0
    local want_pubs fallback
    if [ "$MODE" = "node" ]; then
        want_pubs=$(topic_pubs /odom_corrected)
        [ "${want_pubs:-0}" != "0" ] && return 0
        fallback=$(topic_pubs /Odometry)
        echo "✗ /odom_corrected 没有发布者（gps_node 默认吃它）。" >&2
        echo "  先起 slam_bridge 的 odom_relay：ros2 launch slam_bridge slam_bringup.launch.py" >&2
        [ "${fallback:-0}" != "0" ] && echo "  或直接改喂 /Odometry：--ros-args -p odom_topic:=/Odometry" >&2
        return 1
    fi
    want_pubs=$(topic_pubs /odom_map)
    [ "${want_pubs:-0}" != "0" ] && return 0
    echo "✗ /odom_map 没有发布者：车不会动。" >&2
    echo "  gps_pp_test 订阅 /odom_map，没 odom 时 30 s 只发一帧停车帧。" >&2
    echo "  起上游后搬一下名字：" >&2
    echo "    ros2 launch fast_lio mapping.launch.py      # 发 /Odometry、/livox/imu" >&2
    echo "    python3 scripts/odom_to_map.py              # /Odometry -> /odom_map" >&2
    echo "    ros2 topic hz /odom_map                     # 确认有 Hz" >&2
    echo "  只想拍个 bag、不管测试结果：--allow-no-odom" >&2
    return 1
}

# ---------------------------------------------------------------- 前置检查
need_ros() {
    # ROS 的 setup.bash 引用了未定义变量，set -u 下会炸——临时关掉
    set +u
    if [ -z "${ROS_DISTRO:-}" ]; then
        for d in /opt/ros/*/setup.bash; do [ -f "$d" ] && source "$d" && break; done
    fi
    if ! command -v ros2 >/dev/null 2>&1; then
        echo "找不到 ros2（先 source /opt/ros/humble/setup.bash）" >&2
        set -u; return 1
    fi
    if [ ! -f "$WS/install/setup.bash" ]; then
        echo "还没构建过：先 colcon build --packages-select gps" >&2
        set -u; return 1
    fi
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash" >/dev/null 2>&1
    set -u

    if [ ! -x "$WS/install/gps/lib/gps/gps_pp_test" ] || [ ! -x "$WS/install/gps/lib/gps/gps_node" ]; then
        echo "install/ 里缺可执行文件（先 colcon build --packages-select gps）" >&2
        return 1
    fi
    if ! ros2 bag record --help >/dev/null 2>&1; then
        echo "ros2 bag 不可用（没装 rosbag2？）" >&2
        return 1
    fi
    if [ "$MODE" = "live" ] || [ "$MODE" = "node" ]; then
        local dev="/dev/ttyUSB0"
        [ -e "$dev" ] || { echo "$dev 不存在（板子没插？）" >&2; return 1; }
        [ -r "$dev" ] && [ -w "$dev" ] || { echo "$dev 不可读写（dialout 组？）" >&2; return 1; }
        if command -v fuser >/dev/null 2>&1 && [ -n "$(fuser "$dev" 2>/dev/null || true)" ]; then
            echo "$dev 被占用：$(fuser "$dev" 2>&1)（一条 tty 只能有一个读者）" >&2
            return 1
        fi
    fi
    return 0
}

# ---------------------------------------------------------------- bag 生命周期
BAG_PID=""
BAG=""
OUT=""

stop_bag() {
    [ -n "$BAG_PID" ] || return 0
    if kill -0 "$BAG_PID" 2>/dev/null; then
        # SIGINT 才会触发 rosbag2 的干净收尾（刷缓存 + 写 metadata.yaml）
        kill -INT "$BAG_PID" 2>/dev/null
        local i
        for i in $(seq 1 200); do
            kill -0 "$BAG_PID" 2>/dev/null || break
            sleep 0.1
        done
        if kill -0 "$BAG_PID" 2>/dev/null; then
            say "${C_Y}recorder 20 s 内没退，升级信号${C_0}"
            kill -TERM "$BAG_PID" 2>/dev/null; sleep 1
            kill -KILL "$BAG_PID" 2>/dev/null
        fi
    fi
    wait "$BAG_PID" 2>/dev/null
    BAG_PID=""
}

on_signal() { say ""; say "${C_Y}收到中断，收尾 bag…${C_0}"; stop_bag; exit 130; }

start_bag() {
    local extra=()
    if [ "$COMPRESS" = 1 ]; then
        extra+=(--compression-mode file --compression-format zstd)
    fi
    : >"$OUT/bag.log"
    ros2 bag record -s sqlite3 "${extra[@]}" -o "$BAG" "${TOPICS[@]}" \
        >>"$OUT/bag.log" 2>&1 &
    BAG_PID=$!

    # 等 recorder 真正进 Recording 状态，别让测试抢跑把开头 1 s 丢掉
    local i
    for i in $(seq 1 100); do
        kill -0 "$BAG_PID" 2>/dev/null || break
        grep -q 'Recording\.\.\.' "$OUT/bag.log" 2>/dev/null && break
        sleep 0.1
    done
    sleep 0.3
    if ! kill -0 "$BAG_PID" 2>/dev/null; then
        echo "bag recorder 起不来，看 $OUT/bag.log：" >&2
        tail -5 "$OUT/bag.log" >&2
        BAG_PID=""
        return 1
    fi
    say "${C_D}bag → ${BAG#"$WS"/}  topics: ${TOPICS[*]}${C_0}"
    return 0
}

bag_stats() {
    # 输出：messages<TAB>duration<TAB>size；info 文件顺手落盘
    ros2 bag info "$BAG" >"$OUT/bag-info.txt" 2>&1
    python3 - "$OUT/bag-info.txt" <<'PY'
import re, sys
txt = open(sys.argv[1], encoding="utf-8", errors="replace").read()
m = re.search(r"^Messages:\s+(\d+)", txt, re.M)
dur = re.search(r"^Duration:\s+([0-9.]+)s", txt, re.M)
size = re.search(r"^Bag size:\s+(.+)$", txt, re.M)
print(f"{m.group(1) if m else 0}\t{dur.group(1) if dur else '0'}\t{size.group(1).strip() if size else '?'}")
PY
}

render_bag_report() {
    local msgs="$1" dur="$2" size="$3" test_rc="$4"
    local meta="缺"
    [ -f "$BAG/metadata.yaml" ] && meta="有"
    local verdict="✓ PASS" level="PASS"
    if [ ! -d "$BAG" ] || [ "$meta" = "缺" ]; then
        verdict="✗ FAIL"; level="FAIL"
    elif [ "$msgs" -eq 0 ] 2>/dev/null; then
        verdict="✗ FAIL"; level="FAIL"
    fi

    {
        echo "# Gps 测试 + bag 记录 · $(basename "$OUT")"
        echo
        echo "- 模式：\`$MODE\`"
        echo "- bag：\`${BAG#"$WS"/}\`（sqlite3$([ "$COMPRESS" = 1 ] && echo " + zstd" )）"
        echo "- topics：\`${TOPICS[*]}\`"
        echo "- 测试退出码：\`$test_rc\`"
        echo
        echo "## 结论"
        echo
        echo "| 项 | 结果 | 说明 |"
        echo "|---|---|---|"
        echo "| bag 有内容 | $verdict | $msgs 条消息 / ${dur}s / $size |"
        echo "| metadata.yaml | $([ "$meta" = 有 ] && echo '✓ PASS' || echo '✗ FAIL') | 缺了说明 recorder 没干净退出，bag 不可回放 |"
        echo "| 测试本身 | $([ "$test_rc" -eq 0 ] && echo '✓ PASS' || echo "✗ FAIL") | 详见 \`gpsnode/report.md\` |"
        echo
        echo "## 每条 topic 录到的量"
        echo
        echo '```'
        sed -n '/^Topic information/,$p' "$OUT/bag-info.txt" | sed 's/ | /\n    /g'
        echo '```'
        echo
        echo "## 怎么用这份 bag"
        echo
        echo '```bash'
        echo "ros2 bag play ${BAG#"$WS"/}"
        echo "ros2 bag info ${BAG#"$WS"/}"
        echo '```'
    } >"$OUT/bag-report.md"

    LAST_BAG_LEVEL="$level"
}

# ---------------------------------------------------------------- 主流程
[ "$MODE" = "node" ] && [ "$DURATION" -le 0 ] && DURATION=60
[ "$MODE" = "node" ] && [ "$TIMEOUT" -le 0 ] && TIMEOUT=90

need_ros || exit 2
require_odom || exit 2
if [ "$MODE" = "live" ] && [ "$YES_MOVE" = 0 ]; then
    say "${C_Y}live 预检通过。${C_0}真发帧会让车动，确认后加 --yes-move："
    say "  scripts/gps-test-bag.sh --live --yes-move"
    exit 0
fi

STAMP=$(date +%Y%m%d-%H%M%S)
OUT="$REPORT_ROOT/$STAMP"
mkdir -p "$OUT"
BAG="${BAG_DIR:-$OUT/bag}"

if [ -n "$TOPICS_OVERRIDE" ]; then
    IFS=',' read -r -a TOPICS <<<"$TOPICS_OVERRIDE"
else
    TOPICS=("${DEFAULT_TOPICS[@]}")
fi

trap 'stop_bag' EXIT
trap on_signal INT TERM

say "▶ 起 bag recorder"
start_bag || { say "${C_Y}bag 录制失败，仍继续跑测试（没有 bag 覆盖）${C_0}"; }

say "▶ 跑 ${MODE} 测试"
set +e
if [ "$MODE" = "node" ]; then
    ( cd "$WS" && timeout -s INT "$DURATION" ros2 run gps gps_node --ros-args \
        -p motion_port:=/dev/ttyUSB0 -p odom_topic:=/odom_corrected -p imu_topic:=/livox/imu \
        -p tick_period_ms:=50 ) >"$OUT/node.log" 2>&1 &
    NODE_PID=$!
    [ "$QUIET" = 1 ] || tail -f "$OUT/node.log" &
    TAIL_PID=$!
    wait "$NODE_PID"; TEST_RC=$?
    [ -n "${TAIL_PID:-}" ] && kill "$TAIL_PID" 2>/dev/null
    # --node 是「录一段时间」，被 timeout 掐断是预期收尾，不算失败
    case "$TEST_RC" in 124|130|143) TEST_RC=0 ;; esac
else
    ARGS=(--dir "$OUT/gpsnode" --timeout "$TIMEOUT")
    [ "$MODE" = "sim" ] && ARGS+=(--sim)
    [ "$MODE" = "live" ] && ARGS+=(--live --yes-move)
    [ "$QUIET" = 1 ] && ARGS+=(--quiet)
    [ "$STRICT" = 1 ] && ARGS+=(--strict)
    "$TEST_SH" "${ARGS[@]}" 2>&1 | tee "$OUT/gpsnode-run.log"
    TEST_RC=${PIPESTATUS[0]}
fi
set -u

say "▶ 停 bag"
stop_bag

# ---------------------------------------------------------------- zstd 收尾自检
# rosbag2 用 zstd 时，SIGINT 之后还要把块压完才落 metadata；压到一半被 TERM/KILL
# 就会留下截断的 .db3.zstd（`zstd -t` 报 "premature end"）。
# 但截断的流前缀是好的，`zstd -d` 能解出全部已写消息——所以能救就救，救不了才报错。
ZSTD_NOTE=""
for f in "$BAG"/*.db3.zstd; do
    [ -f "$f" ] || continue
    if ! zstd -t "$f" >/dev/null 2>&1; then
        if zstd -d -q -f "$f" -o "${f%.zstd}" 2>/dev/null; then
            mv -f "$f" "$f.broken"
            ZSTD_NOTE="zstd 流被截断，已解出可用部分为 $(basename "${f%.zstd}")（原件留成 .broken）"
            say "${C_Y}△ WARN${C_0} $ZSTD_NOTE"
        else
            ZSTD_NOTE="zstd 流被截断且解不出来"
            say "${C_R}✗${C_0} $ZSTD_NOTE"
        fi
    fi
done

# ---------------------------------------------------------------- 校验 + 报告
MSGS=0; DUR="0"; SIZE="?"
if [ -d "$BAG" ]; then
    read -r MSGS DUR SIZE < <(bag_stats)
else
    echo "bag 目录没生成（recorder 提前死了？看 $OUT/bag.log）" >"$OUT/bag-info.txt"
fi

T_BAG="?"; T_FAKE=""
if [ -f "$OUT/gpsnode/summary.json" ]; then
    read -r T_BAG T_FAKE < <(python3 - "$OUT/gpsnode/summary.json" <<'PY'
import json, sys
s = json.load(open(sys.argv[1], encoding="utf-8"))
print(f"{s.get('duration_s', 0)}\t{s.get('frames_total', 0)}")
PY
)
fi

# ------------------------------------------------- 真机到没到：从 bag 的 odom 轨迹算
ARRIVE_LINE=""; ARRIVE_RC=0
if [ -x "$ODOM_CHECK" ] && [ -d "$BAG" ] && [ "$MSGS" -gt 0 ] 2>/dev/null; then
    if ARRIVE_LINE="$("$ODOM_CHECK" "$BAG" --goal "$GOAL_XY" --tol "$ARRIVE_TOL" 2>&1)"; then
        ARRIVE_RC=0
    else
        ARRIVE_RC=1
    fi
    say ""
    printf '%s\n' "$ARRIVE_LINE" | sed 's/^/  /'
fi

render_bag_report "$MSGS" "$DUR" "$SIZE" "$TEST_RC"

# 把到达结论追加进 bag 报告
if [ -n "$ARRIVE_LINE" ]; then
    {
        echo ""
        echo "## 真机到达（从 bag 的 odom 轨迹算）"
        echo ""
        echo "终点 ($GOAL_XY)，容差 ${ARRIVE_TOL} m。"
        echo ""
        echo '```'
        printf '%s\n' "$ARRIVE_LINE"
        echo '```'
    } >>"$OUT/bag-report.md"
    [ -z "$ZSTD_NOTE" ] || printf '\n> %s\n' "$ZSTD_NOTE" >>"$OUT/bag-report.md"
fi

say ""
say "  bag 消息：${C_D}${MSGS} 条 / ${DUR}s / ${SIZE}${C_0}"
if [ -n "${T_FAKE:-}" ]; then
    say "  测试时长：${C_D}${T_BAG}s，抓帧 ${T_FAKE}${C_0}"
fi
say "  bag：${BAG#"$WS"/}"
say "  报告：${OUT#"$WS"/}/bag-report.md"

if [ ! -f "$BAG/metadata.yaml" ]; then
    say "${C_R}✗ FAIL${C_0} bag 没有 metadata.yaml（recorder 未干净退出），这份 bag 不可回放"
    exit 4
fi
if [ "$MSGS" -eq 0 ] 2>/dev/null; then
    say "${C_Y}△ WARN${C_0} bag 里 0 条消息：topics 都不存在，或者都在录制窗口外"
    exit 4
fi
if [ "$TEST_RC" -ne 0 ]; then
    say "${C_R}✗ FAIL${C_0} 测试退出码 $TEST_RC（bag 本身可用）"
    exit "$TEST_RC"
fi
if [ "$REQUIRE_ARRIVAL" = 1 ] && [ "$ARRIVE_RC" -ne 0 ]; then
    say "${C_R}✗ FAIL${C_0} 没到终点（--require-arrival 要求到达）：$GOAL_XY 容差 ${ARRIVE_TOL} m"
    exit 5
fi
say "${C_G}✓ PASS${C_0} 测试通过，bag 可用"
exit 0
