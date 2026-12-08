#!/usr/bin/env bash
# =============================================================================
#  check-serial.sh —— 底盘串口体检（只读，绝不发帧）
#
#  查什么：设备在不在 → 谁占着 → 权限 → 实际波特率能不能设成 115200 8N1
#          → 读 1 s 看下位机有没有回传 → 有回传就按 30 字节帧试着解码
#
#  只读承诺：本脚本对串口**只做 termios 设置 + read()**，不写任何字节。
#            车不会动。（真会动的只有 gps_node / gps_pp_test / xbox_drive.py）
#
#  用法：
#    scripts/check-serial.sh                       # /dev/ttyUSB0，115200，读 1 s
#    scripts/check-serial.sh --device /dev/ttyUSB1
#    scripts/check-serial.sh --read 3 --strict     # 读 3 s；无回传也判失败
#    scripts/check-serial.sh --force               # 设备被占也读（会和节点抢字节，仅调试）
#    scripts/check-serial.sh --json                # 机器可读
#
#  退出码：0 设备可用（有无回传不影响）、1 FAIL、2 参数错、3 仅 WARN（--strict 时升 1）
#
#  背景：下位机串口回传尚未实现（见 AGENTS.md 待办），所以「0 字节」在现阶段
#        属于正常现象，脚本判 WARN 而不是 FAIL。等上行帧定下来再改判 FAIL。
# =============================================================================
set -uo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEV="/dev/ttyUSB0"
BAUD=115200
READ_S=1
STRICT=0
JSON=0
FORCE=0

if [ -t 1 ]; then
    C_R=$'\033[31m'; C_G=$'\033[32m'; C_Y=$'\033[33m'; C_D=$'\033[2m'; C_0=$'\033[0m'
else
    C_R=""; C_G=""; C_Y=""; C_D=""; C_0=""
fi

while [ $# -gt 0 ]; do
    case "$1" in
        --device) DEV="${2:?--device 需要路径}"; shift ;;
        --baud)   BAUD="${2:?--baud 需要数值}"; shift ;;
        --read)   READ_S="${2:?--read 需要秒数}"; shift ;;
        --strict) STRICT=1 ;;
        --json)   JSON=1 ;;
        --force)  FORCE=1 ;;
        -h|--help) awk 'NR>1 && /^#/ { sub(/^# ?/, ""); print; next } NR>1 { exit }' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) echo "未知参数：$1（--help 看用法）" >&2; exit 2 ;;
    esac
    shift
done

case "$BAUD" in ''|*[!0-9]*) echo "--baud 需要整数" >&2; exit 2 ;; esac

# ---------------------------------------------------------------- 设备层
rows=()   # LEVEL \t 名称 \t 说明
row() { rows+=("$1"$'\t'"$2"$'\t'"$3"); }
fail=0; warn=0

add() { # level name ok detail
    local level="$1" name="$2" ok="$3" detail="$4"
    if [ "$ok" = 1 ]; then
        row PASS "$name" "$detail"
    else
        row "$level" "$name" "$detail"
        [ "$level" = FAIL ] && fail=$((fail+1)) || warn=$((warn+1))
    fi
}

if [ ! -e "$DEV" ]; then
    add FAIL "设备存在" 0 "$DEV 不存在"
    row SKIP "USB 转串口" "看内核记录：journalctl -k | grep -iE 'ch341|ttyUSB' | tail -5"
    row SKIP "接线" "换 USB 口/换线重插，插上后应出现 'ch341-uart converter now attached to ttyUSB0'"
else
    add PASS "设备存在" 1 "$(ls -l "$DEV" | sed 's/.* \([^ ]*\)$/\1/') → $(readlink -f "$DEV")"

    byid=$(ls /dev/serial/by-id/ 2>/dev/null | head -1)
    if [ -n "$byid" ]; then
        row PASS "稳定命名" "/dev/serial/by-id/$byid（建议节点用这个，别用 ttyUSB0）"
    else
        row WARN "稳定命名" "没有 /dev/serial/by-id/ 链接；插了多个串口设备时 ttyUSBn 会漂"
    fi

    # 权限：当前用户能不能读写
    if [ -r "$DEV" ] && [ -w "$DEV" ]; then
        row PASS "权限" "当前用户可读写（dialout: $(id -nG | tr ' ' '\n' | grep -cx dialout) 次命中）"
    else
        add FAIL "权限" 0 "$DEV 当前用户不可读写；修法：sudo usermod -aG dialout \$USER 后重新登录"
    fi

    # 占用：一条 tty 只能有一个读者
    occ=""
    if command -v fuser >/dev/null 2>&1; then
        occ=$(fuser "$DEV" 2>/dev/null | tr -d ' \n' || true)
    fi
    if [ -z "$occ" ] && command -v lsof >/dev/null 2>&1; then
        occ=$(lsof -t "$DEV" 2>/dev/null | paste -sd, - || true)
    fi
    if [ -z "$occ" ]; then
        row PASS "占用" "没有进程持有"
    elif [ "$FORCE" = 1 ]; then
        row WARN "占用" "被占用（$(ps -o comm= -p "$(echo "$occ" | tr ',' ' ')") 持有），--force 跳过检查，会抢字节"
    else
        add FAIL "占用" 0 "被占用：$(ps -o pid=,comm= -p "$(echo "$occ" | tr ',' ' ')" 2>/dev/null | paste -sd';' -)（gps_node/xbox_drive 只能留一个读者）"
    fi
fi

# ---------------------------------------------------------------- 打开 + 读
if [ "$fail" -eq 0 ]; then
    RES=$(SER_DEV="$DEV" SER_BAUD="$BAUD" SER_READ="$READ_S" python3 - <<'PY'
import os, struct, sys, time, termios, tty

dev = os.environ["SER_DEV"]
baud = int(os.environ["SER_BAUD"])
read_s = float(os.environ["SER_READ"])

SPEED = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
         57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
         460800: termios.B460800, 921600: termios.B921600}
if baud not in SPEED:
    print(f"FAIL\t波特率可设\t不支持 {baud}")
    sys.exit(0)

fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
try:
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    a[2] |= termios.CLOCAL | termios.CREAD          # c_cflag
    a[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    a[2] = (a[2] & ~termios.CSIZE) | termios.CS8
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    want = SPEED[baud]
    a[4] = a[5] = want              # tcsetattr: [iflag, oflag, cflag, lflag, ispeed, ospeed, cc]
    termios.tcsetattr(fd, termios.TCSANOW, a)
    b = termios.tcgetattr(fd)
    isp, osp = b[4], b[5]
    ok = (isp == want and osp == want)
    print(f"{'PASS' if ok else 'WARN'}\t实际波特率\t设置 {baud} → ispeed={isp} ospeed={osp}"
          + ("" if ok else f"（期望 {want}，内核没接受；换根线/换口再试）"))

    termios.tcflush(fd, termios.TCIFLUSH)
    buf = bytearray()
    t0 = time.time()
    while time.time() - t0 < read_s:
        try:
            d = os.read(fd, 4096)
        except BlockingIOError:
            d = b""
        if d:
            buf.extend(d)
        time.sleep(0.01)
finally:
    os.close(fd)

data = bytes(buf)
n = len(data)
rate = n / read_s if read_s > 0 else 0
print(f"{'PASS' if n else 'WARN'}\t回传字节\t{n} 字节 / {read_s:g}s（{rate:.0f} B/s）"
      + ("" if n else "；现阶段上行帧未实现，0 字节属正常"))

# 30 字节帧
FRAME, HEAD, TAIL = 30, 0xFF, 0xFE
i, frames, bad = 0, 0, 0
first = None
while i + FRAME <= n:
    if data[i] != HEAD:
        i += 1; bad += 1; continue
    cand = data[i:i+FRAME]
    if cand[FRAME-1] != TAIL or (sum(cand[1:28]) & 0xFF) != cand[28]:
        i += 1; bad += 1; continue
    frames += 1
    if first is None:
        f = struct.unpack("<6f", cand[1:25])
        first = (f, cand[25], cand[26], cand[27])
    i += FRAME
if n:
    print(f"{'PASS' if frames else 'WARN'}\t30 字节帧\t{frames} 帧合法，脏字节 {bad}"
          + ("" if frames else "；可能波特率不匹配或对面没发"))
    if first:
        f, r, b_, e = first
        print(f"INFO\t首帧解码\tx={f[0]:.3f} y={f[1]:.3f} z={f[2]:.3f} "
              f"trans={f[3]:.1f} high={f[4]:.1f} front={f[5]:.1f} route={r} block={b_} err={e}")
    # 旧协议心跳 0x0E
    hb = data.count(b"\x0e")
    if hb:
        print(f"INFO\t旧心跳 0x0E\t出现 {hb} 次（旧下位机 LinkMonitor 用的字节，非新协议）")
    # 可打印占比，用来判断"是不是打开错了口（比如 modem/调试控制台）"
    printable = sum(1 for x in data if 32 <= x < 127 or x in (9, 10, 13))
    print(f"{'PASS' if printable / n < 0.5 else 'WARN'}\t数据形态\t可打印字符 {printable/n*100:.0f}%"
          + ("" if printable / n < 0.5 else "；像文本/控制台输出，不像二进制帧流"))
PY
)
    while IFS=$'\t' read -r lvl name detail; do
        [ -n "$lvl" ] || continue
        case "$lvl" in
            FAIL) add FAIL "$name" 0 "$detail" ;;
            WARN) add WARN "$name" 0 "$detail" ;;
            PASS) row PASS "$name" "$detail" ;;
            INFO) row INFO "$name" "$detail" ;;
        esac
    done <<<"$RES"
fi

# ---------------------------------------------------------------- 内核侧
klog=$(journalctl -k --no-pager 2>/dev/null | grep -iE 'ch341|ttyUSB|ttyACM' | tail -4 || true)
[ -n "$klog" ] && KLINES="$klog" || KLINES="(读不到内核日志)"

# ---------------------------------------------------------------- 输出
if [ "$JSON" = 1 ]; then
    ROWS_TSV="$(printf '%s\n' "${rows[@]}")" KERNEL="$KLINES" \
    python3 - "$DEV" "$BAUD" "$fail" "$warn" <<'PY'
import json, os, sys
raw = os.environ.get("ROWS_TSV", "").strip().split("\n")
print(json.dumps({
    "device": sys.argv[1], "baud": int(sys.argv[2]),
    "rows": [dict(zip(("level", "name", "detail"), r.split("\t"))) for r in raw if r],
    "fail": int(sys.argv[3]), "warn": int(sys.argv[4]),
    "kernel": os.environ.get("KERNEL", "").split("\n"),
}, ensure_ascii=False, indent=2))
PY
    [ "$fail" -gt 0 ] && exit 1
    [ "$warn" -gt 0 ] && [ "$STRICT" = 1 ] && exit 3
    exit 0
fi

echo
echo "串口体检 · $DEV @ ${BAUD} 8N1 · 读 ${READ_S}s"
echo "────────────────────────────────────────────────────────────"
for r in "${rows[@]}"; do
    IFS=$'\t' read -r lvl name detail <<<"$r"
    case "$lvl" in
        PASS) printf '  %s✓ PASS%s  %-12s %s\n' "$C_G" "$C_0" "$name" "$detail" ;;
        FAIL) printf '  %s✗ FAIL%s  %-12s %s\n' "$C_R" "$C_0" "$name" "$detail" ;;
        WARN) printf '  %s△ WARN%s  %-12s %s\n' "$C_Y" "$C_0" "$name" "$detail" ;;
        INFO) printf '  %s·     %s  %-12s %s\n' "$C_D" "$C_0" "$name" "$detail" ;;
        *)    printf '  %s– SKIP%s  %-12s %s\n' "$C_D" "$C_0" "$name" "$detail" ;;
    esac
done
echo "────────────────────────────────────────────────────────────"
printf '  内核记录：%s\n' "$(echo "$KLINES" | sed 's/^.*kernel: //' | tr '\n' '|')"
echo
if [ "$fail" -gt 0 ]; then
    echo "${C_R}✗ 串口不可用${C_0}（失败 $fail 项，告警 $warn 项）"
    echo "  插好后复检：scripts/check-serial.sh"
    exit 1
fi
if [ "$warn" -gt 0 ]; then
    echo "${C_Y}△ 串口可用但有 $warn 条告警${C_0}"
    [ "$STRICT" = 1 ] && exit 3
    exit 0
fi
echo "${C_G}✓ 串口可用${C_0}"
exit 0
