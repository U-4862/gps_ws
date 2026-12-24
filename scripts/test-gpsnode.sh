#!/usr/bin/env bash
# =============================================================================
#  test-gpsnode.sh —— Gps_node（gps_pp_test）测试 + 记录
#
#  被测对象：src/gps/src/Gps_node.cpp 编出来的 gps_pp_test。
#  它把 "/dev/ttyUSB0" 写死在全局构造函数里，且不允许改源码——所以本脚本用
#  LD_PRELOAD 垫片（src/gps/test/fake_serial.c）把 open() 劫持到一根 pty 上。
#  测的是**真二进制**，不是替身；垫片只改路径字符串，串口语义全走内核 pty。
#
#  三种模式：
#    --sim      默认。pty + 假 /odom_map + 运动学积分 = 无硬件闭环跑一遍
#    --live     真机。pty 再中继到 /dev/ttyUSB0，旁路录下每一帧（需 --yes-move）
#               真机还要求 /odom_map 上有发布者（Gps_node 订阅的就是它），否则
#               30 s 一帧都不发。--allow-no-odom 跳过这条检查（空跑）。
#    --replay   不解算，只把 --dir 里已有的 summary.json 重新判定
#
#  用法：
#    scripts/test-gpsnode.sh                       # 无硬件跑，默认参数
#    scripts/test-gpsnode.sh --keep 5              # 只保留最近 5 次归档
#    scripts/test-gpsnode.sh --live                # 只做前置预检，不动车
#    scripts/test-gpsnode.sh --live --yes-move     # 真发帧（车会动！）
#    scripts/test-gpsnode.sh --replay --dir test-reports/20261205-201556/gpsnode
#
#  退出码：0 PASS（或仅 WARN）、1 FAIL、2 前置条件不满足、3 仅 WARN 且 --strict
# =============================================================================
set -uo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_SRC="$WS/src/gps/src"
HEADER="$PKG_SRC/Chassis/SerialChassis.hpp"
NODE_SRC="$PKG_SRC/Gps_node.cpp"
BIN="$WS/install/gps/lib/gps/gps_pp_test"
SHIM_SRC="$WS/src/gps/test/fake_serial.c"
SIM="$WS/scripts/gpsnode_sim.py"
REPORT_ROOT="$WS/test-reports"

MODE="sim"
STRICT=0
QUIET=0
KEEP=20
DIR=""
YES_MOVE=0
ALLOW_NO_ODOM=0
TIMEOUT=50
REALISTIC=0
NODE_ARGS=""
# 控制器订阅的 odom 话题（Gps_node.cpp 默认 /Odometry）
ODOM_TOPIC="${GPS_ODOM_TOPIC:-/Odometry}"
# 延迟到参数解析后按 MODE 决定默认 Δ（先记住外部是否显式传入）
FRAME_DELTA_DEG="${GPS_FRAME_DELTA_DEG:-}"
# C4：底盘固件自己用陀螺仪做 world->robot 旋转，FROM_YAW 必须默认 0（禁止重复扣旋转）
FRAME_DELTA_FROM_YAW="${GPS_FRAME_DELTA_FROM_YAW:-0}"

if [ -t 1 ]; then
    C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'; C_D=$'\033[2m'; C_0=$'\033[0m'
else
    C_R=""; C_G=""; C_Y=""; C_D=""; C_0=""
fi

while [ $# -gt 0 ]; do
    case "$1" in
        --sim)          MODE="sim" ;;
        --live)         MODE="live" ;;
        --replay)       MODE="replay" ;;
        --strict)       STRICT=1 ;;
        --quiet|-q)     QUIET=1 ;;
        --yes-move)     YES_MOVE=1 ;;
        --allow-no-odom) ALLOW_NO_ODOM=1 ;;
        --realistic)    REALISTIC=1 ;;
        --node-args)    NODE_ARGS="${2:?--node-args 需要参数}"; shift ;;
        --frame-delta-deg) FRAME_DELTA_DEG="${2:?--frame-delta-deg 需要角度}"; shift ;;
        --dir)          DIR="${2:?--dir 需要路径}"; shift ;;
        --keep)         KEEP="${2:?--keep 需要数字}"; shift ;;
        --timeout)      TIMEOUT="${2:?--timeout 需要秒数}"; shift ;;
        -h|--help)      awk 'NR>1 && /^#/ { sub(/^# ?/, ""); print; next } NR>1 { exit }' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "未知参数：$1（--help 看用法）" >&2; exit 2 ;;
    esac
    shift
done

say() { [ "$QUIET" = 1 ] || printf '%s\n' "$*"; }

# 在 MODE 解析完之后再落默认值（修掉原先 --live 下误落 0 的顺序 bug）
if [ -z "$FRAME_DELTA_DEG" ]; then
    if [ "$MODE" = "live" ]; then
        FRAME_DELTA_DEG="162"
    else
        FRAME_DELTA_DEG="0"
    fi
fi

export GPS_FRAME_DELTA_DEG="$FRAME_DELTA_DEG"
export GPS_FRAME_DELTA_FROM_YAW="$FRAME_DELTA_FROM_YAW"

# 某个 topic 当前的 publisher 数量（没有就打印 0）
topic_pubs() {
    timeout "${ROS_INFO_TIMEOUT:-5}" ros2 topic info "$1" 2>/dev/null \
        | sed -n 's/.*Publisher count:[[:space:]]*\([0-9][0-9]*\).*/\1/p' \
        | head -1 | grep . || echo 0
}

# 上位机还在不在：Gps_node.cpp:85 现在直接订阅 $ODOM_TOPIC（默认 /Odometry，已去掉 relay 中间层）
odom_source_hint() {
    local n
    ODOM_HINT=""
    n=$(topic_pubs "$ODOM_TOPIC")
    [ "${n:-0}" != "0" ] && return 0
    # 兜底：上游只有回环修正版时，提示可搬
    n=$(topic_pubs /odom_corrected)
    if [ "${n:-0}" != "0" ]; then
        ODOM_HINT="python3 scripts/odom_to_map.py -i /odom_corrected -o $ODOM_TOPIC"
    fi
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
        echo "找不到 ros2（请先 source /opt/ros/humble/setup.bash）" >&2
        return 1
    fi
    if [ ! -f "$WS/install/setup.bash" ]; then
        echo "还没构建过：先 colcon build --packages-select gps" >&2
        return 1
    fi
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
    if [ ! -x "$BIN" ]; then
        echo "找不到 $BIN（先 colcon build --packages-select gps）" >&2
        return 1
    fi
    local rc=0
    python3 -c "import rclpy" 2>/dev/null || { echo "rclpy 不可用" >&2; rc=1; }
    set -u
    return $rc
}

build_shim() {
    local out="$WS/.build-test/libfake_serial.so"
    if [ ! -f "$out" ] || [ "$SHIM_SRC" -nt "$out" ]; then
        mkdir -p "$WS/.build-test"
        if ! gcc -shared -fPIC -O2 -Wall -Wextra -o "$out" "$SHIM_SRC" -ldl 2>"$WS/.build-test/shim.err"; then
            echo "垫片编译失败：" >&2
            cat "$WS/.build-test/shim.err" >&2
            return 1
        fi
    fi
    printf '%s' "$out"
}

# 从源码抓"真值"，不在这里复制常数（兼容新 kDefaultCruiseSpeedMps 与旧 compute()）
grep_expect_v() {
    local v
    v=$(grep -oE 'kDefaultCruiseSpeedMps\s*=\s*[0-9.]+f?' "$NODE_SRC" | head -1 \
        | sed -E 's/.*=\s*([0-9.]+)f?/\1/')
    if [ -z "$v" ]; then
        v=$(grep -oE 'compute\([^)]*,[^)]*,\s*[0-9.]+f?\s*\)' "$NODE_SRC" | head -1 \
            | sed -E 's/.*,\s*([0-9.]+)f?\s*\)/\1/')
    fi
    [ -n "$v" ] || { echo "抓不到默认巡航速度参数" >&2; return 1; }
    printf '%s' "$v"
}

grep_path_json() {
    python3 - "$NODE_SRC" <<'PY'
import re, sys, json
src = open(sys.argv[1], encoding="utf-8").read()
m = re.search(r"std::vector<Location>\s+tst_path_3_odom\s*\{(.*?)\};", src, re.S)
if not m:
    sys.exit("抓不到 tst_path_3_odom")
pts = [(float(a), float(b)) for a, b in re.findall(r"\{\s*(-?[0-9.]+)f?\s*,\s*(-?[0-9.]+)f?\s*\}", m.group(1))]
if not pts:
    sys.exit("tst_path_3_odom 解析出 0 个点")
print(json.dumps(pts))
PY
}

# ---------------------------------------------------------------- 判定
verdict_fail=0
verdict_warn=0
declare -a ROWS=()

row() { ROWS+=("$1|$2|$3"); }

judge() {
    local json="$1"
    python3 - "$json" <<'PY'
import json, sys
s = json.load(open(sys.argv[1], encoding="utf-8"))
c = s["constants"]
fail, warn, rows = [], [], []

def add(level, name, ok, detail):
    rows.append((name, "PASS" if ok else ("FAIL" if level == "fail" else "WARN"), detail))
    if not ok:
        (fail if level == "fail" else warn).append(name)

add("fail", "进程正常退出", s["exit_code"] == 0, f"exit={s['exit_code']} 超时杀={s['killed_by_timeout']}")
rate_ok = 15.0 <= s["frames_per_s"] <= 35.0
add("fail", "帧率 20–30 Hz", rate_ok, f"{s['frames_per_s']} Hz（{s['frames_total']} 帧 / {s['duration_s']} s）")
add("fail", "帧全部合法", s["bad_bytes"] == 0 and s["residual_bytes"] == 0,
    f"脏字节 {s['bad_bytes']}，残留 {s['residual_bytes']}")
if s.get("odom_simulated"):
    add("fail", "闭环到达终点", bool(s["arrived"]),
        f"末位 ({s['sim_final']['x']}, {s['sim_final']['y']})，距目标 {s['dist_to_target']} m（容差 {s['arrive_tol']}）")
else:
    rows.append(("闭环到达终点", "SKIP", "真机模式：odom 由真实 FAST_LIO 提供，仿真不判到达"))
add("fail", "看门狗未误触发", s["zeros_before_end"] == 0,
    f"全零帧共 {s['zeros_total']}（起步 {s.get('zeros_before_first_move', 0)} 个），"
    f"动起来之后又归零的 {s['zeros_before_end']} 个")
exp = s.get("speed_expected")
if exp is not None and exp == exp and exp > 0:
    tol = exp * 0.10
    ok = abs(s["speed_median"] - exp) <= tol
    add("fail", "巡航速度符合源码参数", ok,
        f"回算中位 {s['speed_median']} m/s vs 源码 {exp} m/s（±{tol:.3f}）")
else:
    rows.append(("巡航速度符合源码参数", "SKIP", "调用方没传 --expect-v"))
add("warn", "z 分量恒为 0（全向底盘）", s["z_nonzero"] == 0, f"{s['z_nonzero']} 帧非零")
add("warn", "辅助字段未填充", s["aux_nonzero"] == 0,
    f"{s['aux_nonzero']} 帧 non-zero（translation_distance/high_err/front_err 一直是 0）")

for name, st, detail in rows:
    print(f"{st}|{name}|{detail}")
print(f"COUNT|{len(fail)}|{len(warn)}")
PY
}

render_report() {
    local out="$1" json="$2"
    {
        local label
        label=$(basename "$(dirname "$out")")
        [ "$label" = "$(basename "$REPORT_ROOT")" ] && label=$(basename "$out")
        echo "# Gps_node 测试报告 · $label"
        echo
        echo "被测二进制：\`install/gps/lib/gps/gps_pp_test\`（源 \`src/gps/src/Gps_node.cpp\`）"
        echo "模式：\`$MODE\`"
        echo
        echo "| 项 | 结果 | 说明 |"
        echo "|---|---|---|"
        local f
        for f in "$@"; do :; done
        for r in "${ROWS[@]}"; do
            IFS='|' read -r st name detail <<<"$r"
            case "$st" in
                PASS) echo "| $name | ✓ PASS | $detail |" ;;
                FAIL) echo "| $name | ✗ FAIL | $detail |" ;;
                WARN) echo "| $name | △ WARN | $detail |" ;;
                *)    echo "| $name | – SKIP | $detail |" ;;
            esac
        done
        echo
        echo "## 原始数据"
        echo
        echo "- \`frames.csv\` —— 每一帧解码后的 30 字节全字段（含收到的顺序与时间）"
        echo "- \`summary.json\` —— 判定用的机器可读摘要"
        echo
        echo "## 源码抓来的常数"
        echo
        echo '```'
        python3 -c "import json;print(json.dumps(json.load(open('$json',encoding='utf-8'))['constants'],indent=2))"
        echo '```'
    } > "$out/report.md"
}

print_rows() {
    for r in "${ROWS[@]}"; do
        IFS='|' read -r st name detail <<<"$r"
        case "$st" in
            PASS) say "  ${C_G}✓ PASS${C_0}  $name${C_D} — $detail${C_0}" ;;
            FAIL) say "  ${C_R}✗ FAIL${C_0}  $name${C_D} — $detail${C_0}" ;;
            WARN) say "  ${C_Y}△ WARN${C_0}  $name${C_D} — $detail${C_0}" ;;
            *)    say "  ${C_D}– SKIP${C_0}  $name${C_D} — $detail${C_0}" ;;
        esac
    done
}

# ---------------------------------------------------------------- 主流程
if [ "$MODE" = "replay" ]; then
    [ -n "$DIR" ] || { echo "--replay 需要 --dir" >&2; exit 2; }
    [ -f "$DIR/summary.json" ] || { echo "$DIR/summary.json 不存在" >&2; exit 2; }
    OUT="$DIR"
else
    need_ros || exit 2
    STAMP=$(date +%Y%m%d-%H%M%S)
    OUT="${DIR:-$REPORT_ROOT/$STAMP/gpsnode}"
    mkdir -p "$OUT"

    # ---- live 前置
    LIVE_DEV="/dev/ttyUSB0"
    if [ "$MODE" = "live" ]; then
        [ -e "$LIVE_DEV" ] || { echo "$LIVE_DEV 不存在（板子没插？）" >&2; exit 2; }
        [ -r "$LIVE_DEV" ] && [ -w "$LIVE_DEV" ] || { echo "$LIVE_DEV 不可读写（dialout 组？）" >&2; exit 2; }
        if fuser "$LIVE_DEV" >/dev/null 2>&1; then
            echo "$LIVE_DEV 被占用：$(fuser "$LIVE_DEV" 2>&1)" >&2; exit 2
        fi
        if ! odom_source_hint; then
            if [ "$ALLOW_NO_ODOM" = 0 ]; then
                echo "✗ $ODOM_TOPIC 没有发布者，车不会动。" >&2
                echo "  Gps_node 订阅的是 $ODOM_TOPIC；没 odom 时它在 \`!snap\` 分支直接 continue，" >&2
                echo "  30 s 一帧都不发，只有退出时补一帧停车帧（就是上回 frames.csv 里那唯一一行）。" >&2
                echo "  先把上游起起来，例如：" >&2
                echo "    ros2 launch livox_ros_driver2 msg_MID360_launch.py" >&2
                echo "    ros2 launch fast_lio mapping.launch.py   # 发 /Odometry 和 /livox/imu" >&2
                echo "    ros2 topic hz $ODOM_TOPIC                # 确认有 10~50 Hz" >&2
                echo "  想让脚本照跑（空跑）：--allow-no-odom" >&2
                exit 2
            fi
            say "${C_Y}跳过 odom 检查（--allow-no-odom）：这次大概率一帧不发${C_0}"
        elif [ -n "$ODOM_HINT" ]; then
            say "${C_Y}$ODOM_TOPIC 没发布者，但上游有数据，先搬一下：${C_0}"
            say "  $ODOM_HINT"
            [ "$ALLOW_NO_ODOM" = 0 ] && exit 2
        fi
        if [ "$(topic_pubs /livox/imu)" = "0" ]; then
            say "${C_D}注意：/livox/imu 无发布者（PurePursuit 只用 odom 位姿，可以照跑）${C_0}"
        fi

        if [ "$YES_MOVE" = 0 ]; then
            say "${C_Y}live 预检通过。${C_0}真发帧会让车动，确认后加 --yes-move："
            say "  scripts/test-gpsnode.sh --live --yes-move"
            exit 0
        fi
    fi

    EXPECT_V=""; PATH_JSON=""
    if [ "$MODE" = "sim" ]; then
        EXPECT_V=$(grep_expect_v) || exit 2
        PATH_JSON="$OUT/path.json"
        grep_path_json > "$PATH_JSON" || exit 2
        say "${C_D}源码抓取：巡航速度 $EXPECT_V m/s，路径 $(python3 -c "import json;print(len(json.load(open('$PATH_JSON'))))") 点${C_0}"
    fi

    SHIM=$(build_shim) || exit 2

    say "▶ 运行 gps_pp_test（$MODE，pty 垫片 $SHIM）"
    SIM_ARGS=(--bin "$BIN" --header "$HEADER" --out "$OUT" --timeout "$TIMEOUT")
    if [ "$MODE" = "sim" ]; then
        SIM_ARGS+=(--expect-v "$EXPECT_V" --path-json "$PATH_JSON")
        [ "$REALISTIC" = 1 ] && SIM_ARGS+=(--realistic)
    else
        SIM_ARGS+=(--relay-to "$LIVE_DEV" --no-odom)
    fi
    [ -n "$NODE_ARGS" ] && SIM_ARGS+=(--node-args "$NODE_ARGS")

    if [ "$QUIET" = 1 ]; then
        LD_PRELOAD="$SHIM" python3 "$SIM" "${SIM_ARGS[@]}" >"$OUT/run.log" 2>&1
    else
        LD_PRELOAD="$SHIM" python3 "$SIM" "${SIM_ARGS[@]}" 2>&1 | tee "$OUT/run.log" | grep '^SUMMARY'
    fi

    if [ ! -f "$OUT/summary.json" ]; then
        echo "仿真器没产出 summary.json，看 $OUT/run.log" >&2
        exit 1
    fi
fi

# ---------------------------------------------------------------- 判定 + 报告
JUDGE=$(judge "$OUT/summary.json")
while IFS='|' read -r st a b; do
    case "$st" in
        COUNT) verdict_fail=$a; verdict_warn=$b ;;
        *)     row "$st" "$a" "$b" ;;
    esac
done <<<"$JUDGE"

render_report "$OUT" "$OUT/summary.json"

say ""
print_rows
say ""

if [ "$MODE" != "replay" ]; then
    # 归档裁剪
    mapfile -t ALL < <(ls -1d "$REPORT_ROOT"/*/gpsnode 2>/dev/null | sort)
    if [ "${#ALL[@]}" -gt "$KEEP" ]; then
        for old in "${ALL[@]:0:$((${#ALL[@]} - KEEP))}"; do
            rm -rf "$old"                       # 只删 <stamp>/gpsnode
            rmdir "$(dirname "$old")" 2>/dev/null || true   # 空了才删父目录
        done
    fi
fi

# 机器可读的归档位置：--quiet 时也要打，供 run-tests.sh 抓指标
printf 'REPORT %s\n' "$OUT"

if [ "$verdict_fail" -gt 0 ]; then
    say "${C_R}✗ FAIL${C_0} 失败 $verdict_fail 项，告警 $verdict_warn 项"
    say "报告：${OUT#"$WS"/}/report.md"
    exit 1
fi
if [ "$verdict_warn" -gt 0 ]; then
    say "${C_Y}△ WARN${C_0} 失败 0 项，告警 $verdict_warn 项"
    say "报告：${OUT#"$WS"/}/report.md"
    [ "$STRICT" = 1 ] && exit 3
    exit 0
fi
say "${C_G}✓ PASS${C_0} 全部通过"
say "报告：${OUT#"$WS"/}/report.md"
exit 0
