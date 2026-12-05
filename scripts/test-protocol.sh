#!/usr/bin/env bash
# L0 协议层测试：绕过 colcon，直接 g++ 编译并运行。
# 不碰串口、不碰 ROS，可在任何装了 g++ 的机器上跑（CI 友好）。
#
#   scripts/test-protocol.sh          # 编译 + 跑
#   scripts/test-protocol.sh --keep   # 保留可执行文件到 /tmp
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/src/gps"
OUT="${TMPDIR:-/tmp}/gps_protocol_test"

CXX="${CXX:-g++}"
CXXFLAGS=(-std=c++17 -O1 -g -Wall -Wextra -Wpedantic)
INCLUDES=(-I"$SRC/src" -I"$SRC/src/Chassis" -I"$SRC/src/SerialPort")

echo "== build =="
"$CXX" "${CXXFLAGS[@]}" "${INCLUDES[@]}" \
  "$SRC/test/test_protocol_golden.cpp" \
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
  echo "RESULT: protocol layer PASS"
else
  echo "RESULT: protocol layer FAIL (exit $rc)"
fi

[[ "${1:-}" == "--keep" ]] || rm -f "$OUT"
exit $rc
