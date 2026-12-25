#!/usr/bin/env bash
# L0 Xbox 手柄控制逻辑 + 30 字节帧编码单元测试：
# 绕过 colcon，直接 g++ 编译并运行。不碰串口、不碰 ROS、无需插手柄（CI 友好）。
#
#   scripts/test-xbox.sh          # 编译 + 跑
#   scripts/test-xbox.sh --keep   # 保留可执行文件到 /tmp
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/src/gps"
OUT="${TMPDIR:-/tmp}/gps_xbox_logic_test"

CXX="${CXX:-g++}"
CXXFLAGS=(-std=c++17 -O2 -Wall -Wextra -Wpedantic)
INCLUDES=(-I"$SRC/src" -I"$SRC/src/Chassis" -I"$SRC/src/SerialPort")

echo "== build =="
"$CXX" "${CXXFLAGS[@]}" "${INCLUDES[@]}" \
  "$SRC/test/test_xbox_logic.cpp" \
  "$SRC/src/Chassis/SerialChassis.cpp" \
  "$SRC/src/SerialPort/usart.cpp" \
  -o "$OUT"

echo "== run ($OUT) =="
set +e
"$OUT"
rc=$?
set -e

echo
if [[ $rc -eq 0 ]]; then
  echo "RESULT: xbox L0 PASS"
else
  echo "RESULT: xbox L0 FAIL (exit $rc)"
fi

[[ "${1:-}" == "--keep" ]] || rm -f "$OUT"
exit $rc
