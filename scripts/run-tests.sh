#!/usr/bin/env bash
# ============================================================================
# run-tests.sh —— 一键回归测试 + 结果归档
#
# 一条命令跑完所有离线检查，把「过程日志 / 机器可读摘要 / 人读报告 / 环境快照」
# 落到 test-reports/<时间戳>/ 下，并往 test-reports/HISTORY.tsv 追加一行。
# 目的是让「这次改了东西，行为到底变没变」有据可查，而不是靠记忆。
#
# 跑的套件（顺序固定，前面的失败不影响后面的继续跑）：
#   1. build      colcon 构建（零警告要求；增量构建时只重编改动的文件，
#                 想知道全量是否零警告要用 --fresh-build）
#   2. protocol   L0 协议层 47 项（字节/帧/校验/坐标旋转）
#   3. selftest   TestChassis 自测 20 项（编码 + 量纲换算 + 往返一致性）
#   4. pp-sim     PurePursuit 离线仿真（基线 / 参数网格 / 噪声 / 顶开 / 坐标系）
#   5. static     Python 语法检查 + shell 语法检查
#   6. audit      一致性审计（死代码复活、双真值源、测试文件是否接入构建）
#   7. live       （可选，--live）实机前置预检：设备存在 / 权限 / 包可执行
#
# 用法：
#   scripts/run-tests.sh                      # 跑全部离线套件并归档
#   scripts/run-tests.sh --quick              # 跳过 colcon 构建（快，改脚本时常用）
#   scripts/run-tests.sh --fresh-build        # 删掉 build/gps 全量重编（唯一的真·零警告检查）
#   scripts/run-tests.sh --live               # 追加实机预检（只检查，不启动）
#   scripts/run-tests.sh --compare            # 跑完与上一份报告对比关键数字
#   scripts/run-tests.sh --list               # 列历史报告（不跑测试）
#   scripts/run-tests.sh --dir /tmp/rep       # 换报告根目录
#   scripts/run-tests.sh --keep 5             # 只保留最近 5 份（默认 20）
#   scripts/run-tests.sh --strict             # WARN 也算失败（默认不算）
#   scripts/run-tests.sh --filter proto,pp    # 只跑名字匹配的套件
#
# 退出码：
#   0  全部 PASS（或仅 WARN 且未加 --strict）
#   1  有套件 FAIL
#   2  参数错误
#   3  仅 WARN 且加了 --strict
#
# 说明：本脚本不碰串口、不启 ROS 节点（--live 也只做只读预检），可安全地在
#       任何时刻跑。实机跑动请用 scripts/test-pp.sh --live --bag。
# ============================================================================
set -u -o pipefail

HERE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
WS="$(dirname "$HERE")"
PKG="gps"
SRC="$WS/src/gps/src"

REPORT_ROOT="$WS/test-reports"
DO_BUILD=1
DO_FRESH=0
DO_LIVE=0
DO_COMPARE=0
DO_LIST=0
DO_STRICT=0
KEEP=20
FILTER=""

C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'
C_B=$'\033[1m'; C_0=$'\033[0m'

die() { echo "${C_R}✗ $*${C_0}" >&2; exit 2; }

while [ "$#" -gt 0 ]; do
    case "$1" in
        --quick|--no-build) DO_BUILD=0 ;;
        --fresh-build) DO_FRESH=1 ;;
        --live)     DO_LIVE=1 ;;
        --compare)  DO_COMPARE=1 ;;
        --list)     DO_LIST=1 ;;
        --strict)   DO_STRICT=1 ;;
        --dir)      REPORT_ROOT="${2:-}"; [ -n "$REPORT_ROOT" ] || die "--dir 需要参数"; shift ;;
        --keep)     KEEP="${2:-}"; [ -n "$KEEP" ] || die "--keep 需要参数"; shift ;;
        --filter)   FILTER="${2:-}"; [ -n "$FILTER" ] || die "--filter 需要参数"; shift ;;
        -h|--help)  awk 'NR==1{next} /^#/ { sub(/^# ?/, ""); print; next } { exit }' "$0"; exit 0 ;;
        *)          die "未知参数: $1（用 --help 看用法）" ;;
    esac
    shift
done

# ---------------------------------------------------------------- 历史列表
if [ "$DO_LIST" = 1 ]; then
    H="$REPORT_ROOT/HISTORY.tsv"
    if [ ! -f "$H" ]; then
        echo "还没有历史记录（$H 不存在）"
        exit 0
    fi
    printf "${C_B}%-18s %-6s %-6s %-14s %-14s %-18s %s${C_0}\n" \
           "时间" "结论" "失败" "协议" "自测" "PP基线(t/偏路径)" "HEAD"
    awk -F'\t' 'NR>1 {
        printf "%-18s %-6s %-6s %-14s %-14s %-18s %s\n",
               $1, $2, $3, $4, $5, $6, substr($7,1,8)
    }' "$H"
    exit 0
fi

# ---------------------------------------------------------------- 准备目录
STAMP="$(date +%Y%m%d-%H%M%S)"
OUTDIR="$REPORT_ROOT/$STAMP"
LOGDIR="$OUTDIR/logs"
mkdir -p "$LOGDIR" || die "建不了报告目录 $OUTDIR"
METRICS_TSV="$OUTDIR/metrics.tsv"
: > "$METRICS_TSV"

# 并行数组：每个套件的记录
S_NAME=(); S_STATUS=(); S_RC=(); S_DUR=(); S_NOTE=()

should_run() {
    local name="$1"
    [ -z "$FILTER" ] && return 0
    local IFS=',' pat
    for pat in $FILTER; do
        [ -z "$pat" ] && continue
        case "$name" in *"$pat"*) return 0 ;; esac
    done
    return 1
}

# metric <key> <value>
metric() { printf '%s\t%s\n' "$1" "$2" >> "$METRICS_TSV"; }

# 套件结论通过「退出码」跨子壳传递：
#   0 = PASS，10 = WARN，其他非零 = FAIL
# 套件是跑在 ( ... ) 子壳里的，所以函数体里设变量传不出来，只能靠退出码。
RC_WARN=10
RC_SKIP=12
suite_warn() { exit "$RC_WARN"; }
suite_fail() { exit 11; }
suite_skip() { exit "$RC_SKIP"; }

# run_suite <name> <note> <cmd...>
run_suite() {
    local name="$1" note="$2"; shift 2
    if ! should_run "$name"; then
        printf '%s⏭  %s（被 --filter 跳过）%s\n' "$C_Y" "$name" "$C_0"
        return 0
    fi

    local log
    log="$LOGDIR/$(printf '%02d' "${#S_NAME[@]}")-$name.log"
    printf '\n%s▶ %s%s — %s\n' "$C_B" "$name" "$C_0" "$note"

    local t0 t1 rc dur status
    t0="$(date +%s.%N)"
    ( "$@" ) >"$log" 2>&1
    rc=$?
    t1="$(date +%s.%N)"
    dur="$(awk -v a="$t0" -v b="$t1" 'BEGIN{printf "%.2f", b-a}')"

    if   [ "$rc" -eq 0 ];          then status="PASS"
    elif [ "$rc" -eq "$RC_WARN" ];  then status="WARN"
    elif [ "$rc" -eq "$RC_SKIP" ];  then status="SKIP"
    else status="FAIL"
    fi

    case "$status" in
        PASS) printf '  %s✓ PASS%s  %ss\n' "$C_G" "$C_0" "$dur" ;;
        SKIP) printf '  %s⏭ SKIP%s  %ss\n' "$C_D" "$C_0" "$dur" ;;
        WARN) printf '  %s△ WARN%s  %ss\n' "$C_Y" "$C_0" "$dur" ;;
        FAIL) printf '  %s✗ FAIL%s  %ss  （exit %s）\n' "$C_R" "$C_0" "$dur" "$rc" ;;
    esac
    if [ "$status" != "PASS" ] && [ "$status" != "SKIP" ]; then
        # 把失败/告警的关键行抬到终端，别让人去翻日志
        grep -nE '△|✗|FAIL|error:|does not name a type|Traceback' "$log" \
            | head -8 | sed 's/^/     /'
        printf '     日志：%s\n' "${log#"$WS"/}"
    fi

    S_NAME+=("$name"); S_STATUS+=("$status"); S_RC+=("$rc")
    S_DUR+=("$dur");   S_NOTE+=("$note")
    return 0
}

# ============================================================================
# 套件实现
# ============================================================================

suite_build() {
    if ! command -v colcon >/dev/null 2>&1; then
        echo "✗ 没有 colcon"; suite_fail
    fi
    # 没 source ROS 时兜底 source 一把，不依赖调用者的 shell 环境
    if [ -z "${ROS_DISTRO:-}" ] && [ -f /opt/ros/humble/setup.bash ]; then
        echo "（自动 source /opt/ros/humble/setup.bash）"
        # shellcheck disable=SC1091
        set +u; . /opt/ros/humble/setup.bash; set -u
    fi
    echo "ROS_DISTRO=${ROS_DISTRO:-<未设置>}"
    if [ "${FRESH_BUILD:-0}" = 1 ]; then
        echo "（--fresh-build：删掉 build/$PKG 全量重编）"
        rm -rf "$WS/build/$PKG"
    else
        echo "（增量构建：只重编改过的文件；全量零警告检查用 --fresh-build）"
    fi
    echo
    local tmplog rc nwarn nerr
    tmplog="$(mktemp)"
    colcon build --packages-select "$PKG" 2>&1 | tee "$tmplog"
    rc=${PIPESTATUS[0]}
    nwarn=$(grep -c 'warning:' "$tmplog" || true)
    nerr=$(grep -c 'error:' "$tmplog" || true)
    rm -f "$tmplog"
    echo
    metric build_warnings "$nwarn"
    metric build_errors "$nerr"
    if [ "$rc" -ne 0 ]; then
        echo "✗ colcon build 失败（exit $rc）"; suite_fail
    fi
    if [ "$nwarn" -ne 0 ]; then
        echo "△ 构建有 $nwarn 条警告（本仓库的标准是零警告）"; suite_warn
    fi
    echo "✓ 构建通过，0 条警告"
    exit 0
}

suite_protocol() {
    "$HERE/test-protocol.sh" 2>&1
    local rc=$?
    echo
    if [ "$rc" -eq 0 ]; then echo "✓ 协议层通过"; exit 0; fi
    echo "✗ 协议层失败（exit $rc）"; suite_fail
}

suite_closed_loop() {
    "$HERE/test-closed-loop.sh" 2>&1
    local rc=$?
    echo
    if [ "$rc" -eq 0 ]; then echo "✓ 闭环 L0+V1 通过"; exit 0; fi
    echo "✗ 闭环 L0+V1 失败（exit $rc）"; suite_fail
}

suite_xbox() {
    "$HERE/test-xbox.sh" 2>&1
    local rc=$?
    echo
    if [ "$rc" -eq 0 ]; then echo "✓ Xbox 手柄逻辑 L0 通过"; exit 0; fi
    echo "✗ Xbox 手柄逻辑 L0 失败（exit $rc）"; suite_fail
}

suite_selftest() {
    "$HERE/build-test.sh" --clean --run 2>&1
    local rc=$?
    echo
    if [ "$rc" -eq 0 ]; then echo "✓ 自测通过"; exit 0; fi
    echo "✗ 自测失败（exit $rc）"; suite_fail
}

suite_ppsim() {
    "$HERE/test-pp.sh" --sim 2>&1
    local rc=$?
    echo
    if [ "$rc" -eq 0 ]; then echo "✓ 仿真跑完"; exit 0; fi
    echo "✗ 仿真失败（exit $rc）"; suite_fail
}

# Gps_node 硬件在环：pty 垫片 + 假 odom，无硬件跑真二进制
suite_gpsnode() {
    # 归档进本次运行的 stamp 目录，别让子脚本自己另建一个
    "$HERE/test-gpsnode.sh" --quiet --dir "$OUTDIR/gpsnode" 2>&1
    local rc=$?
    echo
    case "$rc" in
        0) echo "✓ Gps_node 测试通过"; exit 0 ;;
        3) echo "△ Gps_node 测试有告警"; suite_warn ;;
        2) echo "⏭ 前置条件不满足（无 ROS / 未构建），跳过"; exit "$RC_SKIP" ;;
        *) echo "✗ Gps_node 测试失败（exit $rc）"; suite_fail ;;
    esac
}

suite_static() {
    local bad=0
    echo "== Python 语法 =="
    local f
    for f in "$HERE"/*.py; do
        [ -e "$f" ] || continue
        # 用 ast.parse 而不是 py_compile：不落 __pycache__
        if python3 -c 'import ast,sys; ast.parse(open(sys.argv[1],encoding="utf-8").read(), sys.argv[1])' \
                "$f" 2>&1; then
            echo "  ✓ ${f##*/}"
        else
            echo "  ✗ ${f##*/}"; bad=1
        fi
    done
    echo
    echo "== Shell 语法 =="
    for f in "$HERE"/*.sh; do
        [ -e "$f" ] || continue
        if bash -n "$f" 2>&1; then
            echo "  ✓ ${f##*/}"
        else
            echo "  ✗ ${f##*/}"; bad=1
        fi
    done
    echo
    echo "== C 语法（测试垫片，不进 colcon）=="
    local c
    for c in "$WS"/src/gps/test/*.c; do
        [ -e "$c" ] || continue
        if gcc -fsyntax-only -Wall -Wextra "$c" 2>&1; then
            echo "  ✓ ${c##*/}"
        else
            echo "  ✗ ${c##*/}"; bad=1
        fi
    done
    echo
    if [ "$bad" -ne 0 ]; then echo "✗ 静态检查有失败项"; suite_fail; fi
    echo "✓ 静态检查全过"
    exit 0
}

# 一致性审计：只抓「看起来能用其实是死的」这类结构性问题
suite_audit() {
    local hard=0 soft=0

    echo "== 1. bodyFrame 不得复活 =="
    # 只认真正的定义/声明行（行首是标识符），注释提及不算
    local hits
    hits=$(grep -nE '^[A-Za-z_].*bodyFrame *\(' \
                "$SRC/Nav/PurePursuit.cpp" "$SRC/Nav/PurePursuit.hpp" 2>/dev/null || true)
    if [ -n "$hits" ]; then
        echo "$hits"
        echo "  ✗ bodyFrame 又出现了——它会导致坐标系旋转扣两次"; hard=1
    else
        echo "  ✓ 已彻底移除（注释里的墓碑说明不算）"
    fi
    echo

    echo "== 2. 量纲常数唯一真值源 =="
    # grep -rn 输出是 path:line:content，排除 content 以 // 或 * 或 /* 开头的注释行
    local dup
    dup=$(grep -rnE 'kWorldVelFullScale *= *[0-9]' \
                "$SRC/Chassis" "$SRC/Test" "$SRC/Nav" 2>/dev/null \
          | grep -v 'Chassis/SerialChassis.hpp' \
          | grep -vE ':[0-9]+: *(\*|//|/\*)' || true)
    if [ -n "$dup" ]; then
        echo "$dup"
        echo "  ✗ SerialChassis.hpp 之外还有人自己声明满量程常数"; hard=1
    else
        echo "  ✓ 只有 Chassis/SerialChassis.hpp 声明满量程（FrameAlign.hpp 的注释引用不算声明）"
    fi

    # 生产代码（Chassis/）里不该出现标定前的 3.75f 满量程
    local bad375
    bad375=$(grep -rn '3\.75f' "$SRC/Chassis" 2>/dev/null \
             | grep -vE ':[0-9]+: *(\*|//|/\*)' \
             | grep -vE '历史|作废|已删|旧版|legacy' || true)
    if [ -n "$bad375" ]; then
        echo "$bad375"; echo "  ✗ 生产代码里有标定前的 3.75f"; hard=1
    else
        echo "  ✓ 生产代码无 3.75f 残留"
    fi

    # 作废口径 122.5 / 126.9 只允许出现在注释、文档、FrameAlign（另行审计）
    local stale
    stale=$(grep -rnE '\b(122\.5|126\.9)\b' "$SRC" 2>/dev/null \
            | grep -v 'Nav/FrameAlign.hpp' \
            | grep -vE ':[0-9]+: *(\*|//|/\*)' \
            | grep -vE '历史|作废|已删|旧版|legacy' || true)
    if [ -n "$stale" ]; then
        echo "$stale" | head -6
        echo "  △ 生产代码里还有作废标定数字（注释除外）"; soft=1
    else
        echo "  ✓ 生产路径无作废标定数字"
    fi
    echo

    echo "== 3. 测试/头文件是否接入某个构建入口 =="
    # 只在构建入口里找引用：shell/python 脚本 + CMakeLists，不要搜 HTML 之类的产物
    local t ref
    for t in "$WS/src/gps/test"/*.cpp; do
        [ -e "$t" ] || continue
        ref=$(grep -rl --include='*.sh' --include='*.py' --include='CMakeLists.txt' \
                  -- "$(basename "$t")" "$HERE" "$WS/src/gps" 2>/dev/null || true)
        if [ -n "$ref" ]; then
            echo "  ✓ $(basename "$t")  ← $(echo "$ref" | head -1 | sed "s|$WS/||")"
        else
            echo "  △ $(basename "$t") 没人引用（死文件，改了也不会有人知道）"; soft=1
        fi
    done
    # 头文件：没人 #include 就是死代码
    local h inc
    for h in "$SRC/Nav/FrameAlign.hpp"; do
        [ -e "$h" ] || continue
        inc=$(grep -rln "FrameAlign.hpp" "$SRC" "$WS/src/gps/test" 2>/dev/null \
              | grep -v "^$h$" || true)
        if [ -n "$inc" ]; then
            echo "  ✓ ${h#"$WS"/} ← $(echo "$inc" | head -1 | sed "s|$WS/||")"
        else
            echo "  △ ${h#"$WS"/} 没有任何生产代码 #include（死头文件）"; soft=1
        fi
    done
    echo

    echo "== 4. 头文件可编译性（编译链外的也要能单独过语法） =="
    local out
    for h in "$SRC/Nav/FrameAlign.hpp" "$SRC/Nav/PathLib.hpp" \
             "$SRC/Nav/ActuatorMap.hpp" "$SRC/Nav/Tracker.hpp" \
             "$SRC/Nav/Supervisor.hpp" \
             "$SRC/XboxController/XboxLogic.hpp"; do
        [ -e "$h" ] || continue
        if out=$(g++ -std=c++17 -fsyntax-only -Wall -Wextra -Wpedantic -I "$SRC" -I "$SRC/Chassis" -I "$SRC/SerialPort" "$h" 2>&1); then
            echo "  ✓ ${h#"$WS"/} 语法通过"
        else
            echo "  ✗ ${h#"$WS"/} 单独编译不过："
            echo "$out" | grep -E 'error:' | head -3 | sed 's/^/      /'
            hard=1
        fi
    done
    echo

    if [ "$hard" -ne 0 ]; then echo "✗ 审计有硬性问题"; suite_fail; fi
    if [ "$soft" -ne 0 ]; then echo "△ 审计有软性问题（不影响运行，但都是坑）"; suite_warn; fi
    echo "✓ 审计全过"
    exit 0
}

suite_live() {
    local dev=/dev/ttyUSB0
    local ok=1
    echo "== 串口设备 =="
    if [ -e "$dev" ]; then
        echo "  ✓ $dev 存在：$(ls -l "$dev" | awk '{print $1, $3, $4}')"
        if [ -r "$dev" ] && [ -w "$dev" ]; then
            echo "  ✓ 当前用户可读写"
        else
            echo "  ✗ 当前用户不可读写（可能在 dialout 组但没重新登录）"; ok=0
        fi
        if command -v fuser >/dev/null 2>&1 && fuser "$dev" 2>/dev/null; then
            echo "  △ $dev 已被占用（谁在上面？）"
        else
            echo "  ✓ 没有进程占用"
        fi
    else
        echo "  ✗ $dev 不存在（USB 没插 / 串口没枚举）"; ok=0
    fi
    echo
    echo "== ROS 包可执行 =="
    local ros_setup=""
    if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
        ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
    elif [ -f /opt/ros/humble/setup.bash ]; then
        ros_setup=/opt/ros/humble/setup.bash
    fi
    if [ -n "$ros_setup" ]; then
        # shellcheck disable=SC1090
        set +u; . "$ros_setup"; set -u
        if [ -f "$WS/install/setup.bash" ]; then
            # shellcheck disable=SC1091
            set +u; . "$WS/install/setup.bash"; set -u
        fi
        if command -v ros2 >/dev/null 2>&1; then
            local ex
            ex="$(ros2 pkg executables "$PKG" 2>&1)"
            echo "$ex" | sed 's/^/  /'
            if [ -n "$ex" ] && ! grep -qi 'no executables\|not found' <<<"$ex"; then
                echo "  ✓ $PKG 有可执行文件"
            else
                echo "  ✗ 找不到 $PKG 的可执行文件（先构建/source）"; ok=0
            fi
        else
            echo "  ✗ 没有 ros2 命令"; ok=0
        fi
    else
        echo "  ✗ 找不到 ROS 2 环境"; ok=0
    fi
    echo
    if [ "$ok" -eq 1 ]; then echo "✓ 实机前置条件齐备"; else echo "✗ 实机前置条件不满足"; suite_fail; fi
    return 0
}

# ============================================================================
# 环境快照
# ============================================================================
snapshot_env() {
    local f="$OUTDIR/env.txt"
    {
        echo "# 环境快照  $(date '+%F %T %Z')"
        echo
        echo "== 主机 =="
        uname -srm
        echo "user=$(id -un)  cwd=$WS"
        echo
        echo "== 工具链 =="
        g++ --version 2>/dev/null | head -1
        cmake --version 2>/dev/null | head -1
        python3 --version 2>&1
        colcon version-check 2>/dev/null | head -1 || echo "colcon $(colcon --help >/dev/null 2>&1 && echo 可用)"
        echo "ROS_DISTRO=${ROS_DISTRO:-<未source>}"
        echo
        echo "== Git =="
        git -C "$WS" log -1 --format='HEAD %h  %s  (%an, %ad)' --date=format:'%F %T' 2>/dev/null
        git -C "$WS" rev-parse --abbrev-ref HEAD 2>/dev/null | sed 's/^/branch /'
        echo "--- status ---"
        git -C "$WS" status --short 2>/dev/null
        echo "--- 改动指纹（diff 的 sha1，用来判断两次报告是不是同一份代码）---"
        { git -C "$WS" diff 2>/dev/null; } | sha1sum | awk '{print "diff_sha1 " $1}'
        echo
        echo "== 标定常数（从源码里抓，防止文档和代码漂移）=="
        grep -nE 'kStickFullScale|kWorldVelFullScale|kStickDeadzone|kWzBias' \
             "$SRC/Chassis/SerialChassis.hpp" "$SRC/gps_node.cpp" 2>/dev/null \
             | sed "s|$WS/||"
        echo
        echo "== 关键脚本 mtime =="
        ls -l --time-style='+%F %T' "$HERE"/*.sh "$HERE"/*.py 2>/dev/null \
            | awk '{print $6, $7, $8}'
    } > "$f" 2>&1
}

# ============================================================================
# 执行
# ============================================================================
cd "$WS" || die "进不去 $WS"

printf '%s' "$C_B"
echo "======================================================================"
echo " gps_ws 一键回归   $STAMP"
echo " 报告目录：${OUTDIR#"$WS"/}"
echo "======================================================================"
printf '%s' "$C_0"

export FRESH_BUILD="$DO_FRESH"
snapshot_env

[ "$DO_BUILD" = 1 ] && run_suite build    "colcon 构建（要求零警告）" suite_build
run_suite protocol    "L0 协议层：帧格式 / 校验 / 坐标旋转" suite_protocol
run_suite closed_loop "L0+V1 闭环：控制律 / 执行器映射 / FSM / 真实执行器 SIL" suite_closed_loop
run_suite xbox        "L0 Xbox 手柄逻辑：死区 / RT 提速 / 急停 / 断流 / 编码" suite_xbox
run_suite selftest    "TestChassis 自测：编码 / 量纲 / 往返"   suite_selftest
run_suite ppsim    "PurePursuit 离线仿真"                  suite_ppsim
run_suite gpsnode  "Gps_node 硬件在环（pty + 假 odom）"     suite_gpsnode
run_suite static   "Python / Shell / C 语法检查"            suite_static
run_suite audit    "一致性审计（死代码 / 双真值源）"       suite_audit
[ "$DO_LIVE" = 1 ] && run_suite live "实机前置预检（只读）" suite_live

# ---------------------------------------------------------------- 抓指标
log_of() { find "$LOGDIR" -name "*-$1.log" | head -1; }

L="$(log_of protocol)"
if [ -n "$L" ] && [ -f "$L" ]; then
    p=$(grep -oE '[0-9]+/[0-9]+ passed' "$L" | head -1 | cut -d' ' -f1)
    [ -n "$p" ] && { metric protocol_pass "${p%%/*}"; metric protocol_total "${p##*/}"; }
fi

L="$(log_of selftest)"
if [ -n "$L" ] && [ -f "$L" ]; then
    n=$(grep -oE '结果：[0-9]+ 通过，[0-9]+ 失败' "$L" | head -1)
    [ -n "$n" ] && {
        metric selftest_pass "$(sed -E 's/结果：([0-9]+) 通过.*/\1/' <<<"$n")"
        metric selftest_fail "$(sed -E 's/.*通过，([0-9]+) 失败/\1/' <<<"$n")"
    }
fi

L="$(log_of ppsim)"
if [ -n "$L" ] && [ -f "$L" ]; then
    b=$(grep -E '稳态换算' "$L" | grep -E '到达=' | head -1)
    if [ -n "$b" ]; then
        metric pp_base_t_arrive "$(sed -E 's/.*t=([0-9.]+)s.*/\1/' <<<"$b")"
        metric pp_base_final_err "$(sed -E 's/.*末距=([0-9.]+) *m.*/\1/' <<<"$b")"
        metric pp_base_lateral   "$(sed -E 's/.*偏路径max=([0-9.]+).*/\1/' <<<"$b")"
        metric pp_base_arrived   "$(grep -oE '到达=[A-Z]+' <<<"$b" | head -1 | cut -d= -f2)"
    fi
fi

L="$(log_of gpsnode)"
if [ -n "$L" ] && [ -f "$L" ]; then
    # test-gpsnode.sh 会把归档路径打在日志最后一行，取它目录下的 summary.json
    gd=$(grep -oE '^REPORT .*' "$L" | head -1 | sed -E 's/^REPORT //')
    if [ -n "$gd" ] && [ -f "$gd/summary.json" ]; then
        while IFS=$'\t' read -r k v; do metric "$k" "$v"; done < <(
            python3 - "$gd/summary.json" <<'PY2'
import json, sys
s = json.load(open(sys.argv[1], encoding="utf-8"))
print("gpsnode_frames\t%s" % s["frames_total"])
print("gpsnode_hz\t%s" % s["frames_per_s"])
print("gpsnode_speed\t%s" % s["speed_median"])
print("gpsnode_dist\t%s" % s["dist_to_target"])
print("gpsnode_arrived\t%s" % ("YES" if s["arrived"] else "NO"))
PY2
        )
    fi
fi

# ---------------------------------------------------------------- 汇总
n_total=${#S_NAME[@]}
n_fail=0; n_warn=0
for s in "${S_STATUS[@]}"; do
    [ "$s" = "FAIL" ] && n_fail=$((n_fail+1))
    [ "$s" = "WARN" ] && n_warn=$((n_warn+1))
done

VERDICT=PASS
[ "$n_warn" -gt 0 ] && VERDICT=WARN
[ "$n_fail" -gt 0 ] && VERDICT=FAIL

GIT_HEAD="$(git -C "$WS" rev-parse --short HEAD 2>/dev/null || echo unknown)"
DIFF_SHA="$( { git -C "$WS" diff 2>/dev/null; } | sha1sum | cut -c1-12)"

# summary.json（python3 生成，避免手搓 JSON 转义）
python3 - "$METRICS_TSV" "$OUTDIR/summary.json" "$STAMP" "$VERDICT" \
         "$GIT_HEAD" "$DIFF_SHA" "$n_total" "$n_fail" "$n_warn" \
         "${S_NAME[*]}" "${S_STATUS[*]}" "${S_RC[*]}" "${S_DUR[*]}" <<'PY'
import json, sys
(tsv, outpath, stamp, verdict, head, diff_sha, n_total, n_fail, n_warn,
 names, statuses, rcs, durs) = sys.argv[1:14]

metrics = {}
with open(tsv) as f:
    for line in f:
        line = line.rstrip('\n')
        if not line or '\t' not in line:
            continue
        k, v = line.split('\t', 1)
        try:
            metrics[k] = int(v) if v.lstrip('-').isdigit() else float(v)
        except ValueError:
            metrics[k] = v

names = names.split() if names else []
statuses = statuses.split() if statuses else []
rcs = [int(x) for x in rcs.split()] if rcs else []
durs = [float(x) for x in durs.split()] if durs else []

suites = [
    {"name": n, "status": s, "exit": r, "dur_s": d}
    for n, s, r, d in zip(names, statuses, rcs, durs)
]

doc = {
    "schema": 1,
    "stamp": stamp,
    "verdict": verdict,
    "git": {"head": head, "diff_sha1_12": diff_sha},
    "totals": {"suites": int(n_total), "failed": int(n_fail), "warned": int(n_warn)},
    "suites": suites,
    "metrics": metrics,
}
with open(outpath, "w") as f:
    json.dump(doc, f, indent=2, ensure_ascii=False)
    f.write('\n')
PY

# 追加历史（一行一份报告，方便 --list 和长期看趋势）
HIST="$REPORT_ROOT/HISTORY.tsv"
[ -f "$HIST" ] || printf 'stamp\tverdict\tfailed\tprotocol\tselftest\tpp_base\thead\tdiff\tdir\n' > "$HIST"
mv_() { awk -F'\t' -v k="$1" '$1==k{print $2; f=1} END{if(!f) print "?"}' "$METRICS_TSV"; }
pp_t="$(mv_ pp_base_t_arrive)"
pp_l="$(mv_ pp_base_lateral)"
pr="$(mv_ protocol_pass)/$(mv_ protocol_total)"
st="$(mv_ selftest_pass)通过/$(mv_ selftest_fail)失败"
printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' \
    "$STAMP" "$VERDICT" "$n_fail" "$pr" "$st" \
    "${pp_t}s/${pp_l}m" "$GIT_HEAD" "$DIFF_SHA" "$STAMP" >> "$HIST"

# ---------------------------------------------------------------- 人读报告
gen_report() {
    local f="$OUTDIR/report.md"
    {
        echo "# gps_ws 回归报告 · $STAMP"
        echo
        echo "**结论：\`$VERDICT\`**　套件 $n_total 个，失败 $n_fail，告警 $n_warn"
        echo
        echo "| 项 | 值 |"
        echo "|---|---|"
        echo "| 代码 | \`$GIT_HEAD\`（diff 指纹 \`$DIFF_SHA\`）|"
        echo "| 协议层 | ${pr:-?} |"
        echo "| 自测 | ${st:-?} |"
        echo "| PP 基线 | t=${pp_t:-?}s 偏路径=${pp_l:-?}m |"
        echo
        echo "## 套件明细"
        echo
        echo "| # | 套件 | 结论 | 耗时 | 说明 | 日志 |"
        echo "|---|---|---|---|---|---|"
        local i=0
        while [ "$i" -lt "$n_total" ]; do
            local mark="✓"
            case "${S_STATUS[$i]}" in
                PASS) mark="✓" ;; WARN) mark="△" ;; FAIL) mark="✗" ;;
            esac
            local blog
            blog="$(printf '%02d' "$i")-${S_NAME[$i]}.log"
            echo "| $i | ${S_NAME[$i]} | $mark ${S_STATUS[$i]} | ${S_DUR[$i]}s | ${S_NOTE[$i]} | [\`$blog\`](logs/$blog) |"
            i=$((i+1))
        done
        echo

        echo "## 关键指标"
        echo
        echo '```'
        column -t -s $'\t' "$METRICS_TSV" 2>/dev/null || cat "$METRICS_TSV"
        echo '```'
        echo

        echo "## 失败/告警摘录"
        echo
        local any=0
        i=0
        while [ "$i" -lt "$n_total" ]; do
            if [ "${S_STATUS[$i]}" != "PASS" ]; then
                any=1
                local blog
                blog="$(find "$LOGDIR" -name "$(printf '%02d' "$i")-*.log" | head -1)"
                echo "### ${S_NAME[$i]}（${S_STATUS[$i]}）"
                echo
                echo '```'
                grep -nE '△|✗|FAIL|error:|warning:|does not name a type|Traceback' "$blog" 2>/dev/null \
                    | head -20 || echo "(日志里没有典型错误行，请直接看完整日志)"
                echo '```'
                echo
            fi
            i=$((i+1))
        done
        [ "$any" -eq 0 ] && echo "无。" && echo

        echo "## 环境"
        echo
        echo '```'
        sed -n '1,40p' "$OUTDIR/env.txt"
        echo '```'
    } > "$f"
}
gen_report

# ---------------------------------------------------------------- 对比
if [ "$DO_COMPARE" = 1 ]; then
    # 只从"跑过全量、有 summary.json"的归档里挑上一份（--filter 产生的碎片跳过）
    prev="$(ls -1d "$REPORT_ROOT"/*/summary.json 2>/dev/null \
            | sed 's:/summary.json$::' | grep -v "/$STAMP$" | sort | tail -1)"
    if [ -z "$prev" ] || [ ! -f "$prev/summary.json" ]; then
        echo
        echo "${C_Y}没有上一份报告可对比${C_0}"
    else
        echo
        printf '%s== 与上一份报告对比（%s）==%s\n' "$C_B" "$(basename "$prev")" "$C_0"
        python3 - "$prev/summary.json" "$OUTDIR/summary.json" <<'PY'
import json, sys
a = json.load(open(sys.argv[1])); b = json.load(open(sys.argv[2]))
ma, mb = a.get("metrics", {}), b.get("metrics", {})
keys = sorted(set(ma) | set(mb))
same = 0; diff = 0
for k in keys:
    va, vb = ma.get(k), mb.get(k)
    if va == vb:
        same += 1; continue
    diff += 1
    if isinstance(va, (int, float)) and isinstance(vb, (int, float)):
        d = vb - va
        sign = "+" if d > 0 else ""
        print(f"  ~ {k:<22} {va} → {vb}   ({sign}{d:g})")
    else:
        print(f"  ~ {k:<22} {va} → {vb}")
print(f"\n  未变 {same} 项，变化 {diff} 项")
if a.get("git", {}).get("diff_sha1_12") == b.get("git", {}).get("diff_sha1_12"):
    print("  代码指纹相同 → 预期指标不应变化；若有变化说明测试本身不稳定")
else:
    print("  代码指纹不同 → 指标变化需结合改动内容判断")
PY
    fi
fi

# ---------------------------------------------------------------- 清理旧报告
if [ "$KEEP" -gt 0 ]; then
    mapfile -t alldirs < <(ls -1d "$REPORT_ROOT"/*/ 2>/dev/null | sed 's:/$::' | sort)
    n="${#alldirs[@]}"
    if [ "$n" -gt "$KEEP" ]; then
        drop=$((n-KEEP))
        for ((i=0; i<drop; i++)); do rm -rf -- "${alldirs[$i]}"; done
        echo "（清理了 $drop 份旧报告，保留最近 $KEEP 份）"
    fi
fi

# ---------------------------------------------------------------- 收尾
printf '\n%s' "$C_B"
echo "======================================================================"
case "$VERDICT" in
    PASS) printf ' %s✓ 全部通过%s\n' "$C_G" "$C_B" ;;
    WARN) printf ' %s△ 通过但有告警（%s 个套件）%s\n' "$C_Y" "$n_warn" "$C_B" ;;
    FAIL) printf ' %s✗ 有失败（%s 个套件）%s\n' "$C_R" "$n_fail" "$C_B" ;;
esac
echo " 报告：${OUTDIR#"$WS"/}/report.md"
echo " 摘要：${OUTDIR#"$WS"/}/summary.json"
echo "======================================================================"
printf '%s' "$C_0"

if [ "$VERDICT" = "FAIL" ]; then exit 1; fi
if [ "$VERDICT" = "WARN" ] && [ "$DO_STRICT" = 1 ]; then exit 3; fi
exit 0
