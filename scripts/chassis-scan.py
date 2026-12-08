#!/usr/bin/env python3
"""串口链路扫描：波特率 × DTR/RTS 电平，只发零帧、只读回传，不驱动电机。

用途：开环点动「车不动」时的第一阶段排查。零帧（x=y=z=0）不会让底盘动；
每种组合下一边按 50 Hz 发合法 30 字节停车帧，一边读——只要下位机有任何回传
（旧 0x0E 心跳、新上行帧、哪怕是乱码），就说明「电平和波特率这一档是通的」。

判据读法：
  收到字节且摸到 0xFF…0xFE 或 0x0E   → 链路通，该波特率就是下位机在用的
  收到字节但全是乱码                 → 波特率不对（能收到，但解不出）
  一个字节都没收到                   → 下位机不发上行（合 AGENTS.md 待办），
                                       或者 TX 根本没进下位机 RX（接线/电平/方向）

用法：
    scripts/chassis-scan.py                     # 默认 8 档波特率 × 4 种电平
    scripts/chassis-scan.py --device /dev/ttyUSB0 --combos 1
"""
from __future__ import annotations

import argparse
import fcntl
import os
import struct
import sys
import termios
import time

CANDIDATE_BAUDS = [115200, 921600, 460800, 230400, 57600, 38400, 19200, 9600]
LEVELS = [("DTR=1 RTS=1", True, True), ("DTR=0 RTS=0", False, False),
          ("DTR=1 RTS=0", True, False), ("DTR=0 RTS=1", False, True)]

HEAD, TAIL, FRAME_LEN = 0xFF, 0xFE, 30


def zero_frame() -> bytes:
    payload = struct.pack("<fff", 0.0, 0.0, 0.0) + struct.pack("<fff", 0.0, 0.0, 0.0) + bytes(3)
    return bytes([HEAD]) + payload + bytes([sum(payload) & 0xFF, TAIL])


def decode_hex(buf: bytes, limit: int = 24) -> str:
    out = []
    for b in buf[:limit]:
        out.append(f"{b:02x}")
    s = " ".join(out)
    if len(buf) > limit:
        s += f" …(+{len(buf) - limit})"
    return s


def try_combo(dev: str, baud: int, dtr: bool, rts: bool, frames: int = 12) -> dict:
    res = {"baud": baud, "dtr": dtr, "rts": rts, "open": False, "bytes": 0,
           "sample": b"", "err": ""}
    baud_const = getattr(termios, f"B{baud}", None)
    if baud_const is None:
        res["err"] = f"termios 无 B{baud}"
        return res
    try:
        fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as exc:
        res["err"] = str(exc)
        return res
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        got = termios.tcgetattr(fd)
        if got[4] != baud_const or got[5] != baud_const:
            res["err"] = f"baud 未生效 ispeed={got[4]} ospeed={got[5]}"
            return res
        res["open"] = True

        bits = (termios.TIOCM_DTR if dtr else 0) | (termios.TIOCM_RTS if rts else 0)
        try:
            fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))
            if bits:
                fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", bits))
        except OSError as exc:
            res["err"] = f"ioctl: {exc}"

        time.sleep(0.05)
        try:
            os.read(fd, 4096)                     # 丢掉残留
        except OSError:
            pass

        frame = zero_frame()
        collected = bytearray()
        for _ in range(frames):
            try:
                os.write(fd, frame)
            except OSError as exc:
                res["err"] = f"write: {exc}"
                break
            try:
                collected += os.read(fd, 4096)
            except OSError:
                pass
            time.sleep(0.02)
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            try:
                chunk = os.read(fd, 4096)
            except OSError:
                chunk = b""
            if chunk:
                collected += chunk
            else:
                time.sleep(0.02)
        res["bytes"] = len(collected)
        res["sample"] = bytes(collected)
    finally:
        os.close(fd)
    return res


def verdict_of(res: dict) -> str:
    if not res["open"]:
        return "打不开"
    buf = res["sample"]
    if res["bytes"] == 0:
        return "无回传"
    if b"\xff" in buf and b"\xfe" in buf:
        return "★ 30 字节帧！"
    if b"\x0e" in buf:
        return "有 0x0E 心跳"
    printable = sum(1 for b in buf if 32 <= b < 127)
    if printable > len(buf) * 0.8:
        return "可打印(疑似日志)"
    return "乱码"


def loopback(dev: str, baud: int, rounds: int = 3, wait: float = 1.0) -> int:
    """回环自检：把 TX 与 RX 短接（适配器端或线材远端都行），发出的字节应该原样读回。

    它能一刀切开两种故障：
      短接后读回一致  → 驱动、适配器、线材、我们的编码全都正常，问题在对端（板子/接线到板子）
      短接后读不回来  → 本机这一侧就有问题（适配器、线材断线、驱动/权限）
    """
    baud_const = getattr(termios, f"B{baud}", None)
    if baud_const is None:
        print(f"termios 无 B{baud}", file=sys.stderr)
        return 2
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0; attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = baud_const; attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0; attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        try:
            os.read(fd, 4096)
        except OSError:
            pass
        probe = bytes(range(0x11, 0x11 + 30))     # 30 字节好认的图案
        os.write(fd, probe)
        got = bytearray()
        end = time.monotonic() + wait
        while time.monotonic() < end:
            try:
                chunk = os.read(fd, 4096)
            except OSError:
                chunk = b""
            if chunk:
                got += chunk
            else:
                time.sleep(0.02)
    finally:
        os.close(fd)

    print(f"发出 30 字节: {probe.hex(' ')}")
    print(f"读回 {len(got)} 字节: {got.hex(' ') if got else '(无)'}")
    if not got:
        print("✗ 回环失败：短接了也读不回来 → 本机侧问题（适配器/线材断线/驱动）")
        return 1
    if bytes(got[:30]) == probe:
        print("✓ 回环通过：驱动、适配器、线材、编码都正常，剩下的变量在对端（板子/USART10/遥控器失联）")
        return 0
    print("△ 读回了字节但和发出不一致：可能是波特率不匹配或线材噪声")
    return 1


def main() -> int:
    ap = argparse.ArgumentParser(description="波特率 × DTR/RTS 扫描（只发零帧）")
    ap.add_argument("--loopback", action="store_true",
                    help="回环自检：短接 TX/RX 后应读到刚发出的 30 字节")
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--combos", type=int, default=4, choices=[1, 2, 4],
                    help="1=只试默认电平，2=再加 DTR/RTS 全低，4=四种全试")
    ap.add_argument("--frames", type=int, default=12, help="每档发多少帧零帧")
    ap.add_argument("--bauds", default=",".join(str(b) for b in CANDIDATE_BAUDS))
    args = ap.parse_args()

    if not os.path.exists(args.device):
        print(f"{args.device} 不存在", file=sys.stderr)
        return 2
    if args.loopback:
        return loopback(args.device, int(args.bauds.split(",")[0]))
    try:
        with open("/proc/self/fd", "w"):
            pass
    except OSError:
        pass

    bauds = [int(b) for b in args.bauds.split(",") if b.strip()]
    levels = LEVELS[:args.combos]

    print(f"设备 {args.device}  波特率 {bauds}  电平组合 {len(levels)}  每档 {args.frames} 帧零帧")
    print()
    hits = []
    for baud in bauds:
        for name, dtr, rts in levels:
            res = try_combo(args.device, baud, dtr, rts, args.frames)
            v = verdict_of(res)
            tag = ""
            if res["bytes"]:
                tag = f"  [{decode_hex(res['sample'])}]"
            print(f"B{baud:<7} {name:<12} {v:<14} bytes={res['bytes']:<5}{tag}"
                  + (f"  err={res['err']}" if res["err"] else ""))
            if res["bytes"]:
                hits.append((baud, name, res))
        print()
    if hits:
        print("有回传的组合（下一步就在这些档上发运动帧）：")
        for baud, name, res in hits:
            print(f"  --baud {baud}  {name}")
        return 0
    print("所有组合都没收到任何字节。含义：下位机不发上行（AGENTS.md 待办：新协议只有下行），"
          "或者本地 TX 没进下位机 RX。前者要按「车动不动」判断，后者查接线/电平/方向控制。")
    return 1


if __name__ == "__main__":
    sys.exit(main())
