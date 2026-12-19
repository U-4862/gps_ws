#!/usr/bin/env bash
# ============================================================================
#  live-run.sh —— 真车一条命令跑 tst_path_3（自动拉起雷达 + FAST_LIO）
#
#  它做的顺序（与 RUNBOOK 一致）：
#    1) 摆车前检查（串口/净空/摆位提示，人不确认就不发帧）
#    2) 起雷达驱动（已有就跳过）
#    3) 起 FAST_LIO（已有就跳过），等 /Odometry 真的出数
#    4) 交给 scripts/tst33 --live（门禁 → 录包 → 跑控制器 → 判读 → 归档）
#    5) 只关掉**它自己起的**进程（按 PID，不用 pkill -f）
#
#  用法：
#    scripts/live-run.sh                     # 全自动：起驱动 → 跑 → 收尾
#    scripts/live-run.sh --archive           # 顺带归档到 tmp_data
#    scripts/live-run.sh --no-start          # 驱动已经手动起好了，只跑测
#    scripts/live-run.sh --keep              # 跑完不停驱动（默认停自己起的）
#    scripts/live-run.sh --no-move           # 只做门禁+录包，不动车
#    scripts/live-run.sh -- --speed 0.26     # `--` 之后的参数原样传给 tst33
#
#  退出码：透传 tst33（0 完成 / 1 未到达或归档失败 / 2 用法 / 3 门禁不过），
#          另加 4 = 驱动起不来（超时看不到 /livox/lidar 或 /Odometry）
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"

START=1
KEEP=0
PASS_ARGS=()

while [ $# -gt 0 ]; do
    case "$1" in
        --no-start) START=0 ;;
        --keep)     KEEP=1 ;;
        --)         shift; PASS_ARGS=("$@"); break ;;
        -h|--help)  sed -n "2,$(( $(grep -n '^set -uo pipefail' "${BASH_SOURCE[0]}" | cut -d: -f1) - 2 ))p" \
                        "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)          PASS_ARGS+=("$1") ;;      # 其余原样交给 tst33
    esac
    shift
done

if [ -t 1 ]; then
    C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'; C_D=$'\033[2m'; C_0=$'\033[0m'
else
    C_R=""; C_G=""; C_Y=""; C_D=""; C_0=""
fi
say()  { printf '%s\n' "$*"; }
stage(){ printf '\n%s▶ %s%s\n' "$C_D" "$*" "$C_0"; }
ok()   { printf '  %s✓%s %s\n' "$C_G" "$C_0" "$*"; }
bad()  { printf '  %s✗%s %s\n' "$C_R" "$C_0" "$*"; }
warn() { printf '  %s!%s %s\n' "$C_Y" "$C_0" "$*"; }

LIVOX_PID=""
FASTLIO_PID=""
LIVOX_LOG="/tmp/live_livox_$(date +%H%M%S).log"
FASTLIO_LOG="/tmp/live_fastlio_$(date +%H%M%S).log"

cleanup() {
    [ "$KEEP" = 1 ] && { warn "--keep：驱动留着不动"; return; }
    for pair in "FAST_LIO:$FASTLIO_PID" "雷达:$LIVOX_PID"; do
        name="${pair%%:*}"; pid="${pair##*:}"
        [ -n "$pid" ] || continue
        if kill -0 "$pid" 2>/dev/null; then
            kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null
            for _ in $(seq 1 40); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
            kill -KILL -- "-$pid" 2>/dev/null || true
            ok "已停 $name（pid=$pid）"
        fi
    done
}
trap cleanup EXIT INT TERM

# ----------------------------------------------------------------- 环境
# env.sh 会 source ROS 的 setup.bash，那套不是 set -u 干净的，这一段临时关掉
set +u
source /opt/ros/humble/setup.bash              >/dev/null 2>&1
source /home/w/ws_livox/install/setup.bash     >/dev/null 2>&1
source /home/w/counter/con_ws/install/setup.bash >/dev/null 2>&1   # fast_lio 来源：与 env.sh 同源（原 /home/w/fastlio 已于 2026-12-14 删除，避免同名包双份）
set -u

topic_pubs() {
    local n
    n=$(timeout 5 ros2 topic info "$1" 2>/dev/null \
        | sed -n 's/.*Publisher count:[[:space:]]*\([0-9][0-9]*\).*/\1/p' | head -1)
    echo "${n:-0}"
}

topic_alive() {   # 真有数据才算活；publisher count 可能残留已死节点
    local t="$1" min="${2:-5}" hz
    hz=$(timeout 6 ros2 topic hz "$t" 2>/dev/null \
         | grep -oP 'average rate: \K[0-9.]+' | tail -1)
    awk "BEGIN{exit !((${hz:-0}) >= $min)}"
}

wait_topic() {   # $1=topic $2=超时秒
    local t="$1" secs="${2:-30}" i
    for i in $(seq 1 "$secs"); do
        [ "$(topic_pubs "$t")" != "0" ] && return 0
        sleep 1
    done
    return 1
}

# ----------------------------------------------------------------- 1 出发前检查
stage "出发前检查"
if [ -e /dev/ttyUSB0 ]; then ok "/dev/ttyUSB0 在"
else
    bad "没有 /dev/ttyUSB0 —— 底盘没接？先解决再跑"
    exit 4
fi
say "${C_D}  摆位三条（错了就撞墙，我不代你判断）：${C_0}"
say "    1. 车重心在蓝方 BR 起始区 (10.65, 0.35)，离东墙/南墙各 0.35 m（净空 6 cm）"
say "    2. 上电前就摆好：让**激光/IMU 的 +x 朝场地 +x**（P2 摆法，世界系≈场地系）"
say "    3. 上电后别再推车；首段命令是 +y（往场内），不会朝墙走"
say ""
printf '  摆好了按回车继续（Ctrl-C 退出）：'
read -r _ || exit 2

# ----------------------------------------------------------------- 2 雷达
stage "雷达驱动"
if topic_alive /livox/lidar 5; then
    ok "/livox/lidar 已有数据（≥5 Hz），跳过启动"
else
    if [ "$START" = 0 ]; then bad "--no-start 但雷达没在跑"; exit 4; fi
    setsid nohup ros2 launch livox_ros_driver2 msg_MID360_launch.py \
        >"$LIVOX_LOG" 2>&1 </dev/null &
    LIVOX_PID=$!
    ok "已起雷达 pid=$LIVOX_PID，日志 $LIVOX_LOG"
    if wait_topic /livox/lidar 40; then ok "/livox/lidar 出数"
    else
        bad "40 s 内没等到 /livox/lidar（雷达 IP 192.168.1.123 通不通？看 $LIVOX_LOG）"
        exit 4
    fi
fi

# ----------------------------------------------------------------- 3 FAST_LIO
stage "FAST_LIO"
if topic_alive /Odometry 5; then
    ok "/Odometry 已有数据（≥5 Hz），跳过启动"
else
    if [ "$START" = 0 ]; then bad "--no-start 但 FAST_LIO 没在跑"; exit 4; fi
    setsid nohup ros2 launch fast_lio mapping.launch.py \
        config_path:="$ROOT/config" config_file:=fastlio_mid360.yaml \
        >"$FASTLIO_LOG" 2>&1 </dev/null &
    FASTLIO_PID=$!
    ok "已起 FAST_LIO pid=$FASTLIO_PID，日志 $FASTLIO_LOG"
    if wait_topic /Odometry 60; then ok "/Odometry 出数"
    else
        bad "60 s 内没等到 /Odometry（FAST_LIO 起来了吗？看 $FASTLIO_LOG）"
        exit 4
    fi
fi

# ----------------------------------------------------------------- 4 跑测
stage "交给 tst33（门禁 → 录包 → 控制器 → 判读）"
say "${C_D}  Gps_node 订阅 /Odometry，不需要 odom_to_map 中继；路径是 tst_path_3_odom${C_0}"
"$HERE/tst33" --live ${PASS_ARGS[@]+"${PASS_ARGS[@]}"} || rc=$?
rc=${rc:-0}

stage "结束"
if [ "$rc" = 0 ]; then ok "跑完（rc=0）"; else bad "退出码 $rc（1=未到达/归档失败，3=门禁不过）"; fi
say "${C_D}  产物在 test-reports/tst3-live-*；/tmp 里的东西不算落盘${C_0}"
exit "$rc"
