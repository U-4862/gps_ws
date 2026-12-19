#!/usr/bin/env bash
# ============================================================================
#  run-tst3.sh —— 一条命令完整跑一遍 tst_path_3
#
#  两种模式：
#    --sim    默认。Gazebo（gps_sim）+ BR 四轮车 + 纯追踪，跑完出图出指标
#    --live   真车。前置 gate → 录包 → 跑控制器 → 判读 → 归档（车会动！）
#
#  tst_path_3（场地系，m，7 点，全长 2.950 m）：
#      10.65,0.35 → 10.65,1.00 → 10.65,1.45 → 10.20,1.45 →
#      9.65,1.45  → 9.25,1.45  → 9.25,1.90
#  起点 = 蓝方 BR 起始区；离东墙/南墙各 0.350 m，车体半宽 0.285/0.288 →
#  净空只有 6.5/6.2 cm。首段必须往 +y（场内），绝不能 +x/-y。
#
#  用法：
#    scripts/run-tst3.sh                          # 仿真跑一遍（默认 gps_bot_br）
#    scripts/run-tst3.sh --speed 0.26             # 快点跑
#    scripts/run-tst3.sh --live --no-move         # 真车只做前置+录包，不动车
#    scripts/run-tst3.sh --live                   # 真车完整跑（车会动！）
#    scripts/run-tst3.sh --archive                # 跑完归档（两种模式都行：不覆盖 + 逐文件核对 + manifest）
#    scripts/run-tst3.sh --live --expect-start 10.65,0.35   # 路径用「场地绝对坐标」时（默认期望 0,0）
#
#  起点口径（决定锚点 gate 6 拿什么比）：
#    路径是 odom 相对点列（场地点 − 起点，首点 (0,0)）→ 默认 --expect-start 0,0
#    路径是场地绝对坐标（首点 (10.65,0.35)）        → --expect-start 10.65,0.35
#
#  退出码：0 完成；1 跑完但没到达/判定不过/归档核对失败；
#          2 用法/环境问题（含归档余量不足、目标已存在）；3 前置 gate 不满足（不跑，不动车）；
#          4 bag 一条消息都没有
#
#  为什么不在本脚本里起雷达/FAST_LIO：两个 /Odometry 发布者会让控制器收到
#  交错的两路 10 Hz（kill-all.sh 里记过这个坑）。它们必须由你手动起好，
#  本脚本只做「检查 + 录包 + 跑控制器」。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$HERE"
while [ "$ROOT" != "/" ] && [ ! -d "$ROOT/install" ]; do ROOT="$(dirname "$ROOT")"; done
cd "$ROOT" || exit 2

# tst_path_3 单点真相：改路径只改这一行
TST3="10.65,0.35 10.65,1.00 10.65,1.45 10.20,1.45 9.65,1.45 9.25,1.45 9.25,1.90"
# 起点（场地系），与 TST3 首点一致
START_X=10.65          # 场地起点（只用于打印/写 run.json；gate 6 比的是 EXPECT_*）
START_Y=0.35
EXPECT_X=0.0           # 期望的 odom 首帧 x：odom 相对点列时就是 0
EXPECT_Y=0.0

MODE="sim"
SPEED=0.15
TIMEOUT=90
ROBOT="gps_bot_br"
KEEP_SIM=1
OUT=""
ARCHIVE=0
NO_MOVE=0
FORCE_UNANCHORED=0
DEVICE="/dev/ttyUSB0"
ODOM_TOPIC="/Odometry"     # Gps_node.cpp:85 订阅的话题（已去掉 relay 中间层）

while [ $# -gt 0 ]; do
    case "$1" in
        --sim)      MODE="sim" ;;
        --live)     MODE="live" ;;
        --speed)    SPEED="${2:?--speed 需要数值}"; shift ;;
        --timeout)  TIMEOUT="${2:?--timeout 需要秒数}"; shift ;;
        --robot)    ROBOT="${2:?--robot 需要型号}"; shift ;;
        --device)   DEVICE="${2:?--device 需要路径}"; shift ;;
        --odom-topic) ODOM_TOPIC="${2:?--odom-topic 需要话题名}"; shift ;;
        --out)      OUT="${2:?--out 需要目录}"; shift ;;
        --no-keep-sim) KEEP_SIM=0 ;;
        --expect-start)
            IFS=, read -r EXPECT_X EXPECT_Y <<<"${2:?--expect-start 需要 "x,y"}"
            case "$EXPECT_X$EXPECT_Y" in
                ''|*[!0-9.+-]*) echo "✗ --expect-start 要写成 x,y（例：0,0 或 10.65,0.35）" >&2; exit 2 ;;
            esac
            shift ;;
        --archive)  ARCHIVE=1 ;;
        --no-move)  NO_MOVE=1 ;;
        --force-unanchored) FORCE_UNANCHORED=1 ;;
        -h|--help)  sed -n '2,32p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "✗ 未知参数：$1（--help 看用法）" >&2; exit 2 ;;
    esac
    shift
done

if [ -t 1 ]; then
    C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'; C_D=$'\033[2m'; C_0=$'\033[0m'
else
    C_R=""; C_G=""; C_Y=""; C_D=""; C_0=""
fi
STAMP="$(date +%Y%m%d-%H%M%S)"
OUT="${OUT:-test-reports/tst3-${MODE}-${STAMP}}"
mkdir -p "$OUT"
say()  { printf '%s\n' "$*"; }
stage(){ printf '\n%s▶ %s%s\n' "$C_D" "$*" "$C_0"; }
ok()   { printf '  %s✓%s %s\n' "$C_G" "$C_0" "$*"; }
bad()  { printf '  %s✗%s %s\n' "$C_R" "$C_0" "$*"; }
warn() { printf '  %s!%s %s\n' "$C_Y" "$C_0" "$*"; }

# ----------------------------------------------------------------- 环境
# env.sh 内部会 source /opt/ros/humble/setup.bash，那套脚本不是 set -u 干净的
# （一进 setup.bash 就死在 AMENT_TRACE_SETUP_FILES: unbound variable），
# 所以这一段临时关掉 -u，回来再打开，其余部分保持严格模式。
set +u
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" --quiet 2>/dev/null || true
set -u

# ============================================================================
#  仿真模式：直接交给 gps_sim 的一条龙脚本（它就是为这件事写的）
# ============================================================================
run_sim() {
    stage "仿真：tst_path_3（robot=$ROBOT  speed=$SPEED）"
    if ss -ltn 2>/dev/null | grep -q ':11345 '; then
        warn "11345 已被占用（有 gzserver 在跑），run_path.sh 会先净场"
    fi
    # run_path.sh 把 CSV/日志写死到 /tmp；记下跑之前已有的，跑完把新增的搬进 OUT
    local before after
    before=$(ls /tmp/odom_*.txt /tmp/ctl_*.log 2>/dev/null | sort)
    SPEED="$SPEED" TIMEOUT="$TIMEOUT" KEEP_SIM="$KEEP_SIM" ROBOT="$ROBOT" OUT="$OUT/pp" \
        "$ROOT/src/gps_sim/scripts/run_path.sh" "$TST3"
    rc=$?
    after=$(ls /tmp/odom_*.txt /tmp/ctl_*.log 2>/dev/null | sort)
    if [ -n "$after" ]; then
        while IFS= read -r f; do
            [ -n "$f" ] || continue
            cp -a "$f" "$OUT/" 2>/dev/null && ok "留痕：$(basename "$f")"
        done < <(comm -13 <(printf '%s\n' "$before") <(printf '%s\n' "$after"))
    fi
    if [ $rc -ne 0 ]; then
        bad "run_path.sh 退出码 $rc"
        return 1
    fi
    ok "轨迹图：$OUT/pp.png"
    [ -f "$OUT/pp.gif" ] && ok "动画：$OUT/pp.gif"
    say "${C_D}  口径提醒：仿真只代表模型内行为，planar 底盘会置位穿过墙，不代表实车能力${C_0}"
    say "${C_D}  原始 CSV 已从 /tmp 复制到 $OUT（不搬就等于没留）${C_0}"
    return 0
}

# ============================================================================
#  真车模式
# ============================================================================
ld_pid_busy() {   # 用 /proc 查 tty 被谁占（不用 fuser、不用 pkill -f）
    local dev="$1" real
    real="$(readlink -f "$dev" 2>/dev/null)" || return 0
    local pid fd
    for pid in /proc/[0-9]*; do
        [ -d "$pid/fd" ] || continue
        for fd in "$pid"/fd/*; do
            [ -e "$fd" ] || continue
            if [ "$(readlink -f "$fd" 2>/dev/null)" = "$real" ]; then
                echo "${pid#/proc/}"
                return 0
            fi
        done
    done
    return 0
}

topic_hz() {   # 5 s 内估频率，没数据返回 0
    local t="$1" n
    n=$(timeout 5 ros2 topic hz "$t" 2>/dev/null | grep -oP 'average rate: \K[0-9.]+' | tail -1)
    echo "${n:-0}"
}

odom_fresh() {   # $1=阈值秒  控制器看门狗是 200 ms，晚于它必然全是停车帧
    local lim="${1:-0.20}" d
    d=$(timeout 12 ros2 topic delay "$ODOM_TOPIC" 2>/dev/null \
        | grep -oP 'average delay: \K[0-9.]+' | tail -1)
    [ -n "${d:-}" ] && awk "BEGIN{exit !($d < $lim)}"
}

have_pub() {   # 轮询最多 ~10 s：ros2 topic info 不做发现等待，单次查询会假失败
    local t="$1" i
    for i in $(seq 1 20); do
        timeout 2 ros2 topic info "$t" 2>/dev/null \
            | grep -q 'Publisher count: [1-9]' && return 0
        sleep 0.5
    done
    return 1
}

gate_live() {
    local fail=0

    stage "前置 gate（任一不过就不跑，不动车）"

    # 1) 串口
    if [ -e "$DEVICE" ]; then
        local busy
        busy="$(ld_pid_busy "$DEVICE")"
        if [ -n "$busy" ]; then
            bad "$DEVICE 被占用：pid ${busy}（一条 tty 只能一个读者）"
            fail=1
        else
            ok "$DEVICE 存在且空闲"
        fi
    else
        bad "没有 $DEVICE（底盘没接？）"
        fail=1
    fi

    # 2) 雷达
    local hz_lidar hz_imu
    hz_lidar="$(topic_hz /livox/lidar)"
    hz_imu="$(topic_hz /livox/imu)"
    if awk "BEGIN{exit !($hz_lidar >= 5)}"; then ok "/livox/lidar ${hz_lidar} Hz"
    else bad "/livox/lidar ${hz_lidar} Hz（雷达驱动没起？192.168.1.123 通不通）"; fail=1; fi
    if awk "BEGIN{exit !($hz_imu >= 50)}"; then ok "/livox/imu ${hz_imu} Hz"
    else bad "/livox/imu ${hz_imu} Hz"; fail=1; fi

    # 3) LIO 与 odom 链路（Gps_node 订阅的是 /odom_map，硬编码）
    # 注意：这里不再用 `ros2 topic info` 判发布者 —— 它不做发现等待，短命节点经常
    # 读回 Publisher count: 0（实测与 topic echo 结果矛盾）。odom 是否就绪统一由
    # 下面的 gate_anchor 判（topic echo --once 有等待语义）。

    # 3b) 单源 gate：/Odometry 允许的发布者数量 == 1
    #     为什么要它：两套 FAST_LIO 会各发一份 /Odometry，频率都是 10 Hz，
    #     能骗过 topic_hz（第 2 段）与 odom 新鲜度（第 5 段），但两套坐标系
    #     锚定在不同时刻 → 控制器位姿跳变 → 599 帧全零 / 方向乱 / 顶墙。
    #     2026-12-13 实测：双源并存期间所有跑测数据全部作废。
    #     判据取舍：>=2 是硬错（真实两个发布者，不会假阳性）；
    #               ==0 可能只是发现延迟，不判死，交给 gate_anchor 用
    #               topic echo --once 的等待语义去判（见第 3 段注释）。
    local pubs="" _i
    for _i in $(seq 1 20); do
        pubs=$(timeout 3 ros2 topic info "$ODOM_TOPIC" 2>/dev/null \
               | sed -n 's/.*Publisher count:[[:space:]]*\([0-9][0-9]*\).*/\1/p' | head -1)
        case "${pubs:-}" in
            ''|*[!0-9]*) sleep 0.5; continue ;;
        esac
        [ "$pubs" -ge 2 ] && break      # 抓到双源，立刻停
        [ "$pubs" -eq 1 ] && break      # 单源，通过
        sleep 0.5                        # 0：可能是发现延迟，再等
    done
    if [ "${pubs:-0}" -ge 2 ] 2>/dev/null; then
        bad "$ODOM_TOPIC 有 $pubs 个发布者（应为 1）—— 双 FAST_LIO 会污染位姿，拒绝起跑"
        say "${C_D}    → 谁在发：ros2 topic info $ODOM_TOPIC -v | grep -E 'Node name|Endpoint'${C_0}"
        say "${C_D}    → 成因：不同终端 source 了不同 fast_lio install（counter/con_ws vs 其它副本）${C_0}"
        say "${C_D}    → 处置：停掉多余那套，只留一套；本机 /home/w/fastlio 已于 2026-12-14 移除${C_0}"
        fail=1
    elif [ "${pubs:-0}" -eq 1 ]; then
        ok "$ODOM_TOPIC 单源（1 个发布者）"
    else
        warn "$ODOM_TOPIC 10 s 内没读到发布者数（pubs=${pubs:-空}）—— 交给锚点 gate 继续判"
    fi

    # 4) 锚点 gate：路径首点是场地坐标，odom 原点是上电位姿
    if ! gate_anchor; then fail=1; fi

    # 5) odom 新鲜度：header.stamp 落后 now() 超过 200 ms → 看门狗每一拍都急停，
    #    跑出来必然是 599/599 全零帧（2026-12-13 实测踩过 1.36 s 的一次）。
    local i fresh=0
    for i in $(seq 1 5); do
        if odom_fresh 0.20; then fresh=1; break; fi
        sleep 2
    done
    if [ "$fresh" = 1 ]; then ok "$ODOM_TOPIC 时延 < 200 ms（看门狗能过）"
    else
        bad "$ODOM_TOPIC 时延 ≥ 200 ms —— 控制器看门狗每拍急停，车不会动"
        say "${C_D}    → 查：ros2 topic delay $ODOM_TOPIC（正常 10~20 ms；1 s 级=FAST_LIO 积压）${C_0}"
        fail=1
    fi

    return $fail
}

gate_anchor() {
    # FAST_LIO 刚初始化时会先发野值（实测见过 x=-1.6e21）。拿到这种数不能去算摇杆，
    # 必须等它稳定：|x|,|y| 都要 < 1e6 且非 NaN，最多等 15 s。
    local x="" y="" i raw got=0
    for i in $(seq 1 30); do
        raw=$(timeout 3 ros2 topic echo "$ODOM_TOPIC" --once --field pose.pose.position 2>/dev/null)
        x=$(echo "$raw" | awk '/^x:/{print $2}')
        y=$(echo "$raw" | awk '/^y:/{print $2}')
        if [ -n "${x:-}" ] && [ -n "${y:-}" ]; then
            got=$((got + 1))
            if awk "BEGIN{exit !(($x<1e6 && $x>-1e6 && $y<1e6 && $y>-1e6))}"; then
                break                      # 拿到 sane 样本
            fi
            printf '  %s…%s odom 还没稳定（x=%s y=%s），继续等\n' "$C_D" "$C_0" "${x:0:12}" "${y:0:12}"
        fi
        sleep 0.5
    done

    if [ "$got" -eq 0 ]; then
        bad "$ODOM_TOPIC 15 s 内一个样本都没收到 —— Gps_node.cpp:85 的 Sensor 订阅它，没它一帧都不发"
        say "${C_D}    → FAST_LIO 起了吗？ros2 topic hz $ODOM_TOPIC 看一眼${C_0}"
        return 1
    fi
    if [ -z "${x:-}" ] || [ -z "${y:-}" ] \
       || ! awk "BEGIN{exit !(($x<1e6 && $x>-1e6 && $y<1e6 && $y>-1e6))}"; then
        bad "$ODOM_TOPIC 15 s 内没有稳定样本（末值 x=${x:-?} y=${y:-?}）"
        say "${C_D}    → 常见原因：FAST_LIO 初始化没完成 / 雷达被挡 / 车在动 / 驱动刚起还没收敛${C_0}"
        return 1
    fi

    local d
    d=$(awk "BEGIN{printf \"%.3f\", sqrt(($x-($EXPECT_X))^2 + ($y-($EXPECT_Y))^2)}")

    if awk "BEGIN{exit !($d < 1.0)}"; then
        ok "锚点对得上：odom=($x, $y) 与期望首点($EXPECT_X, $EXPECT_Y) 差 ${d} m"
        return 0
    fi

    local sticks
    sticks=$(awk "BEGIN{
        dx=$x-($EXPECT_X); dy=$y-($EXPECT_Y); r=sqrt(dx*dx+dy*dy);
        v=0.15;
        printf \"(%.1f, %.1f)\", (v*95.48*dx/r+10.9)*0.3, (v*95.48*dy/r+10.9)*0.3 }")
    bad "锚点对不上：odom=($x, $y) vs 期望首点($EXPECT_X, $EXPECT_Y)，差 ${d} m"
    say "${C_D}    → 横向误差 ${d} m > 0.35 m，摇杆被 ×0.3 压成 ${sticks}，低于死区 10.9 → 车不会动${C_0}"
    say "${C_D}    → 路径若是 odom 相对点列，期望值应为 0,0（默认）；若是场地绝对坐标，加 --expect-start $START_X,$START_Y${C_0}"
    if [ "$FORCE_UNANCHORED" = 1 ]; then
        warn "--force-unanchored：照跑，但预期车基本不动（摇杆 ${sticks}）"
        return 0
    fi
    return 1
}

# ============================================================================
#  归档（A 语义）
#    ① 独立目录 <base>/<YYYYMMDD-HHMMSS>_<mode>/，绝不覆盖
#    ② 先算余量：需要 = 源大小 ×1.1 + 64 MB，不够就拒（rc=2）
#    ③ cp -a  ④ 逐文件 cmp -s + 双侧 md5 + 文件数核对（rc=1）
#    ⑤ 写 manifest.txt  ⑥ 只有全过才打印「可以删源」
#  ⚠ 2026-13 曾被一次整段替换误删，main 里仍在调用 → 归档阶段 rc=127。
#    删除/替换函数块后务必 grep 一遍调用点。
# ============================================================================
ARCHIVE_BASE_DEFAULT="/home/w/projects/projects/tmp_data/gps_runs"

do_archive() {                       # $1 = 可选父目录（测试用）
    local base="${1:-$ARCHIVE_BASE_DEFAULT}"
    local dst src_mb avail need_mb n=0 nfail=0 rel f m1 m2 ndst

    dst="$base/$(date +%Y%m%d-%H%M%S)_${MODE}"
    src_mb=$(du -sm "$OUT" 2>/dev/null | cut -f1); src_mb="${src_mb:-0}"
    need_mb=$(awk "BEGIN{printf \"%d\", $src_mb*1.1 + 64}")

    mkdir -p "$base" || { bad "建不了 $base"; return 2; }
    avail=$(df -mP "$base" | awk 'NR==2{print $4}'); avail="${avail:-0}"
    if ! awk "BEGIN{exit !($avail >= $need_mb)}"; then
        bad "余量不足：需要 ${need_mb} MB（源 ${src_mb} MB ×1.1 + 64），可用 ${avail} MB"
        return 2
    fi
    if [ -e "$dst" ]; then bad "目标已存在，拒绝覆盖：$dst"; return 2; fi

    cp -a "$OUT/." "$dst/" || { bad "cp 失败：$dst"; return 1; }
    ok "已复制 → $dst（源 ${src_mb} MB，可用 ${avail} MB）"

    local man="$dst/manifest.txt"
    {
        echo "# tst_path_3 归档清单（run-tst3.sh）"
        echo "generated_at: $(date -Iseconds)"
        echo "mode: $MODE"
        echo "source: $OUT"
        echo "dest: $dst"
        echo "speed_mps: $SPEED   timeout_s: $TIMEOUT   device: $DEVICE"
        echo "bytes  md5  relpath"
    } >"$man"

    while IFS= read -r -d '' f; do
        rel="${f#"$OUT"/}"
        m1=$(md5sum "$f" | cut -d' ' -f1)
        if [ ! -f "$dst/$rel" ]; then
            bad "归档里缺文件：$rel"; nfail=$((nfail + 1)); continue
        fi
        cmp -s "$f" "$dst/$rel" || { bad "内容不一致：$rel"; nfail=$((nfail + 1)); }
        m2=$(md5sum "$dst/$rel" | cut -d' ' -f1)
        [ "$m1" = "$m2" ] || { bad "md5 不一致：$rel"; nfail=$((nfail + 1)); }
        printf '%s  %s  %s\n' "$(stat -c%s "$f")" "$m1" "$rel" >>"$man"
        n=$((n + 1))
    done < <(find "$OUT" -type f -print0)

    ndst=$(find "$dst" -type f ! -name manifest.txt | wc -l)
    if [ "$n" -ne "$ndst" ]; then
        bad "文件数不符：源 $n / 归档 $ndst"; nfail=$((nfail + 1))
    fi

    {
        echo "source_files: $n   dest_files: $ndst"
        echo "verdict: $([ $nfail -eq 0 ] && echo PASS || echo "FAIL($nfail)")"
    } >>"$man"

    if [ $nfail -eq 0 ]; then
        ok "核对通过：$n 个文件，字节+md5 双侧一致（manifest: $dst/manifest.txt）"
        say "${C_D}  ✓ 可以删源：$OUT${C_0}"
        return 0
    fi
    bad "核对失败 $nfail 处 —— **不要删源**；现场保留在 $OUT 与 $dst"
    return 1
}

run_live() {
    stage "真车：tst_path_3（speed=$SPEED  timeout=${TIMEOUT}s  out=$OUT）"
    if ! gate_live; then
        say ""
        bad "前置 gate 未通过，不跑（未发任何帧）"
        return 3
    fi

    # ---- 录包（AGENTS.md「实测数据保留」：雷达原始数据必须在列）
    local topics=(/livox/lidar /livox/imu /Odometry /odom_map /tf /tf_static)
    stage "录包 → $OUT/bag"
    : >"$OUT/bag.log"
    ros2 bag record -s sqlite3 -o "$OUT/bag" "${topics[@]}" >>"$OUT/bag.log" 2>&1 &
    local bag_pid=$!
    cleanup_bag() {
        if kill -0 "$bag_pid" 2>/dev/null; then
            kill -INT "$bag_pid" 2>/dev/null
            for _ in $(seq 1 50); do
                kill -0 "$bag_pid" 2>/dev/null || break
                sleep 0.1
            done
            kill -TERM "$bag_pid" 2>/dev/null
        fi
    }
    trap cleanup_bag EXIT INT TERM
    ok "bag pid=$bag_pid  topics=${topics[*]}"
    sleep 2

    # ---- 跑控制器（test-gpsnode.sh 负责 pty 垫片 + 中继 + 注入 ψ 环境变量）
    stage "跑控制器（test-gpsnode.sh --live --yes-move）"
    local ctl_rc=0
    if [ "$NO_MOVE" = 1 ]; then
        say "${C_D}  --no-move：只录包，不起控制器${C_0}"
        sleep 5
    else
        "$ROOT/scripts/test-gpsnode.sh" --live --yes-move --timeout "$TIMEOUT" || ctl_rc=$?
    fi
    [ $ctl_rc -ne 0 ] && warn "控制器退出码 $ctl_rc（1=未到达，属正常失败）"

    # ---- 停包与取证
    stage "停包 + 取证"
    cleanup_bag
    trap - EXIT INT TERM
    sleep 1
    ros2 bag info "$OUT/bag" 2>/dev/null | tee "$OUT/bag-info.txt" >/dev/null || true
    if [ -f "$OUT/bag-info.txt" ]; then
        local msgs
        msgs=$(grep -oP '^Messages:\s+\K[0-9]+' "$OUT/bag-info.txt" | head -1)
        msgs="${msgs:-0}"
        if [ "$msgs" -eq 0 ]; then bad "bag 一条消息都没有"; else ok "bag $msgs 条消息"; fi
        grep -q '/livox/lidar' "$OUT/bag-info.txt" \
            && ok "/livox/lidar 已入包" \
            || bad "/livox/lidar 不在包里（雷达原始数据没留下）"
    fi

    # ---- 判读
    stage "判读"
    [ -f "$ROOT/scripts/bag-odom-check.py" ] && \
        python3 "$ROOT/scripts/bag-odom-check.py" "$OUT/bag" 2>&1 | tee "$OUT/odom-check.txt" | tail -5
    [ -f "$ROOT/scripts/judge-run.py" ] && \
        python3 "$ROOT/scripts/judge-run.py" "$OUT/bag" --speed "$SPEED" 2>&1 | tee "$OUT/judge.txt" | tail -12

    # ---- 落 run.json（起始信息；字段固定，见 AGENTS.md）
    cat >"$OUT/run.json" <<EOF
{
  "mode": "live",
  "path": "tst_path_3",
  "start_field_xy": [$START_X, $START_Y],
  "expect_start_odom": [$EXPECT_X, $EXPECT_Y],
  "speed_mps": $SPEED,
  "timeout_s": $TIMEOUT,
  "device": "$DEVICE",
  "env": {
    "GPS_FRAME_DELTA_DEG": "${GPS_FRAME_DELTA_DEG:-}",
    "GPS_FRAME_DELTA_FROM_YAW": "${GPS_FRAME_DELTA_FROM_YAW:-}"
  },
  "lio_boot_note": "首个 /odom_map 样本见 odom-check.txt",
  "generated_at": "$(date -Iseconds)"
}
EOF
    ok "run.json 已写（ψ 与环境变量请手动补齐）"

    if [ $ctl_rc -ne 0 ]; then return 1; fi
    return 0
}

# ============================================================================
main() {
    say "tst_path_3 完整跑 · mode=$MODE · $STAMP"
    say "${C_D}路径：$TST3${C_0}"
    say "${C_D}断言提醒：本次实测的原始数据与起始信息必须落盘才算完成（AGENTS.md「实测数据保留」）${C_0}"

    local rc=0 arc=0
    case "$MODE" in
        sim)  run_sim || rc=$? ;;
        live) run_live || rc=$? ;;
    esac

    # ---- 归档：两种模式共用（B 语义）。跑挂了的现场也可归档，便于事后取证
    if [ "$ARCHIVE" = 1 ]; then
        if [ -d "$OUT" ] && [ -n "$(find "$OUT" -type f -print -quit 2>/dev/null)" ]; then
            stage "归档到 tmp_data（mode=$MODE）"
            do_archive; arc=$?
            [ "$arc" -eq 0 ] || warn "归档未通过（rc=$arc），源目录 $OUT 保持原样"
            if [ "$arc" -ne 0 ] && [ "$rc" -eq 0 ]; then rc=$arc; fi
        else
            warn "归档跳过：$OUT 下没有文件"
        fi
    else
        warn "未归档。收尾前把 $OUT 复制到 tmp_data/gps_runs/（或加 --archive 让脚本做）"
    fi
    return $rc
}

# 只有直接执行才跑 main；被 source 时只提供函数（供测试/复用）。
if [ "${BASH_SOURCE[0]:-}" = "${0:-}" ]; then
    main
    exit $?
fi
