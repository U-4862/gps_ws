#!/usr/bin/env bash
# L0 闭环控制律/执行器映射/状态机 + V1 真实执行器 SIL 扫描：
# 绕过 colcon，直接 g++ 编译并运行。不碰串口、不碰 ROS（CI 友好）。
#
#   scripts/test-closed-loop.sh          # 编译 + 跑
#   scripts/test-closed-loop.sh --keep   # 保留可执行文件到 /tmp
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/src/gps"
OUT="${TMPDIR:-/tmp}/gps_closed_loop_test"

CXX="${CXX:-g++}"
CXXFLAGS=(-std=c++17 -O2 -Wall -Wextra -Wpedantic)
INCLUDES=(-I"$SRC/src" -I"$SRC/src/Chassis" -I"$SRC/src/SerialPort")

echo "== build =="
"$CXX" "${CXXFLAGS[@]}" "${INCLUDES[@]}" \
  "$SRC/test/test_closed_loop.cpp" \
  -o "$OUT"

echo "== run ($OUT) =="
set +e
"$OUT"
rc=$?
set -e

echo
if [[ $rc -eq 0 ]]; then
  echo "RESULT: closed_loop L0+V1 PASS"
else
  echo "RESULT: closed_loop L0+V1 FAIL (exit $rc)"
fi

[[ "${1:-}" == "--keep" ]] || rm -f "$OUT"
exit $rc
