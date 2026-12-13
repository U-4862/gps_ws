#!/usr/bin/env bash
# ============================================================================
# gen-compile-db.sh —— 为 CLion / clangd 生成工作空间根目录的 compile_commands.json
#
# 为什么需要这个脚本（问题定位）：
#   CLion 里 rclcpp / behaviortree 头飘红，根因不是 IDE 没配，而是**没有一份
#   可信的编译数据库**。ROS 2 的 include 路径由 ament 在 configure 阶段算出来，
#   手写 c_cpp_properties.json、或让 CLion 自己再 configure 一遍 src/gps，
#   都会和 colcon 实际执行的参数漂移 —— 路径少一条，头就解析不了。
#
#   唯一不会漂的真相源，是 colcon 这一次真正下发给编译器的命令行。
#   本脚本把它导出成 compile_commands.json，CLion 的 Compilation Database
#   项目直接读它，code model 就与真实构建完全一致。
#
# 设计要点：
#   1) 只 configure 不编译：`--cmake-target help` 让 CMake 走完 configure 就收工，
#      数据库在这一步已经落盘。好处是源码正在改、或某个 target 存在既有编译
#      失败时，依然能拿到完整数据库（不会因为 build 失败而"顺带"失败）。
#   2) 复用 scripts/env.sh：环境只有一份真相源（4 个 overlay 的加载顺序都在那里
#      定），这里不再重写一份 AMENT/CMAKE_PREFIX_PATH 列表。
#   3) 多包合并成一个文件：CLion 的一个 Compilation Database 项目只读一个路径，
#      gps 与 gps_sim 的条目合并后，两个包的源码才都能跳转。
#   4) 生成物不入库：根目录 compile_commands.json 已写进 .gitignore，
#      任何人 clone 后跑一次本脚本即可重建。
#
# 用法：
#   scripts/clion/gen-compile-db.sh                  # 生成 + 摘要
#   scripts/clion/gen-compile-db.sh --check          # 额外抽样做 -fsyntax-only
#   scripts/clion/gen-compile-db.sh --packages gps   # 只处理指定包（默认 gps gps_sim）
#
# 跑完之后在 CLion 里：Tools ▸ Compilation Database ▸ Reload
# （或直接 File ▸ Reload CMake Project 无效——那是 CMake 项目的动作）
# ============================================================================
set -euo pipefail

HERE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd -- "$HERE/../.." && pwd)"
OUT="$ROOT/compile_commands.json"

DO_CHECK=0
PKGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --check)      DO_CHECK=1 ;;
        --packages)   shift; while [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; do PKGS+=("$1"); shift; done; continue ;;
        -h|--help)    sed -n '2,40p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)            echo "未知参数：$1（-h 看用法）" >&2; exit 2 ;;
    esac
    shift
done
[ "${#PKGS[@]}" -gt 0 ] || PKGS=(gps gps_sim)

say()  { printf '%s\n' "$*"; }
warn() { printf '%s\n' "$*" >&2; }

cd "$ROOT"

# --- 1) 环境：唯一的真相源 ------------------------------------------------
# source 之前必须 set +u：env.sh / ROS 的 setup 脚本里有未定义变量展开，
# 在 set -u 下会直接中断（项目里踩过这个坑）。
set +u
# shellcheck disable=SC1091
. "$ROOT/scripts/env.sh" --quiet
set -u
if [ -z "${ROS_DISTRO:-}" ]; then
    warn "✗ 环境没激活起来（ROS_DISTRO 为空）。先在终端试：source scripts/env.sh"
    exit 1
fi

# --- 2) 逐包 configure，导出各自的数据库 ----------------------------------
built=()
for pkg in "${PKGS[@]}"; do
    if [ ! -d "$ROOT/src/$pkg" ]; then
        warn "· 跳过 $pkg（src/$pkg 不存在）"
        continue
    fi
    say "▸ configure $pkg（只到 configure，不编译）"
    if ! colcon build --packages-select "$pkg" \
            --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
            --cmake-target help >/tmp/ccdb-$pkg.log 2>&1; then
        warn "✗ $pkg configure 失败，日志：/tmp/ccdb-$pkg.log"
        warn "  最后 12 行："
        tail -12 /tmp/ccdb-$pkg.log >&2 || true
        continue
    fi
    if [ ! -s "$ROOT/build/$pkg/compile_commands.json" ]; then
        warn "✗ $pkg 没有产出 compile_commands.json（CMake 版本太老？）"
        continue
    fi
    built+=("$pkg")
done

if [ "${#built[@]}" -eq 0 ]; then
    warn "✗ 一个包都没导出成功，先修 build/ 里的问题"
    exit 1
fi

# --- 3) 合并成一个 JSON 数组 ----------------------------------------------
# 去重键是 (file, command)：PurePursuit.cpp / Sensor.cpp 同时属于 gps_node 与
# gps_pp_test 两个 target，命令行不同（gps_pp_test 多一条 -Isrc/Chassis），
# 两条都保留才能让两个 target 的索引都准确。
CCDB_PKGS="${built[*]}" CCDB_ROOT="$ROOT" CCDB_OUT="$OUT" python3 - <<'PY'
import json, os, sys

root = os.environ["CCDB_ROOT"]
out = os.environ["CCDB_OUT"]
pkgs = os.environ["CCDB_PKGS"].split()

merged = {}
per_pkg = {}
for pkg in pkgs:
    path = os.path.join(root, "build", pkg, "compile_commands.json")
    with open(path) as f:
        entries = json.load(f)
    per_pkg[pkg] = len(entries)
    for e in entries:
        e = dict(e)
        d = os.path.realpath(e.get("directory", root))
        f_ = e.get("file", "")
        e["directory"] = d
        e["file"] = os.path.realpath(f_ if os.path.isabs(f_) else os.path.join(d, f_))
        cmd = e.get("command") or " ".join(e.get("arguments", []))
        if not cmd:
            sys.exit("条目缺 command/arguments: %s" % e["file"])
        merged[(e["file"], cmd)] = e

with open(out, "w") as f:
    json.dump(list(merged.values()), f, indent=2, ensure_ascii=False)
    f.write("\n")

print("  per-package:", ", ".join("%s=%d" % (p, per_pkg[p]) for p in pkgs))
print("  merged entries:", len(merged))
print("  unique source files:", len({k[0] for k in merged}))
PY

# --- 4) 摘要与缺口检查 ----------------------------------------------------
CCDB_ROOT="$ROOT" CCDB_PKGS="${built[*]}" python3 - <<'PY'
import json, os, subprocess

root = os.environ["CCDB_ROOT"]
pkgs = os.environ["CCDB_PKGS"].split()
db = json.load(open(os.path.join(root, "compile_commands.json")))
files = {e["file"] for e in db}

def short(p):
    return p.replace(root + "/", "")

# include 根
incs = set()
for e in db:
    toks = (e.get("command") or " ".join(e.get("arguments", []))).split()
    for i, t in enumerate(toks):
        if t == "-isystem" and i + 1 < len(toks):
            incs.add(toks[i + 1])
        elif t.startswith("-isystem") and len(t) > len("-isystem"):
            incs.add(t[len("-isystem"):])
        elif t.startswith("-I") and len(t) > 2:
            incs.add(t[2:])
        elif t == "-I" and i + 1 < len(toks):
            incs.add(toks[i + 1])

ros = sum(1 for i in incs if i.startswith("/opt/ros"))
print("  include dirs: %d（其中 /opt/ros: %d）" % (len(incs), ros))

# 缺口：包内参与编译的源码目录里，未被数据库覆盖的 .cpp
missing = []
for pkg in pkgs:
    src = os.path.join(root, "src", pkg, "src")
    if not os.path.isdir(src):
        continue
    for dirpath, _dirs, names in os.walk(src):
        for n in names:
            if not n.endswith(".cpp"):
                continue
            p = os.path.realpath(os.path.join(dirpath, n))
            if p not in files:
                # src/Test/ 已移出编译链（见 src/gps/CMakeLists.txt 注释），不算缺口
                if "/src/Test/" in p or "/cmake-build-" in p:
                    continue
                missing.append(short(p))

if missing:
    print("  ⚠ 未覆盖的源文件 %d 个（不在任何 target 的编译单元里）:" % len(missing))
    for m in sorted(missing):
        print("     -", m)
else:
    print("  覆盖检查: 通过（包内所有 .cpp 都有编译条目）")

# 关键头文件是否可达（只查最常飘的那几个）
probe = [("rclcpp/rclcpp.hpp", "/opt/ros/humble/include"),
         ("behaviortree_cpp/bt_factory.h", "/usr/local/include")]
for hdr, base in probe:
    hit = any(os.path.exists(os.path.join(i, hdr)) for i in incs | {base})
    print("  头可达 %-34s %s" % (hdr, "OK" if hit else "✗ 缺 include 根"))
PY

# --- 5) 可选：抽样语法检查 ------------------------------------------------
# 把数据库里的命令行原样喂给编译器，但换成 -fsyntax-only：
# 这是"数据库是否真的够用"最直接的证据——不等同于会编译通过，
# 但能证明头文件搜索路径完整、不再飘红。
if [ "$DO_CHECK" -eq 1 ]; then
    say ""
    say "▸ 抽样语法检查（-fsyntax-only）"
    CCDB_ROOT="$ROOT" python3 - <<'PY'
import json, os, shlex, subprocess, collections

root = os.environ["CCDB_ROOT"]
db = json.load(open(os.path.join(root, "compile_commands.json")))

# 每个 target 抽一个代表文件，避免同一个文件用两套参数重复跑
seen = collections.OrderedDict()
for e in db:
    name = os.path.basename(e["file"])
    if name not in seen:
        seen[name] = e
sample = list(seen.values())[:6]

ok = fail = 0
for e in sample:
    toks = shlex.split(e.get("command") or " ".join(e.get("arguments", [])))
    argv, i = [], 0
    while i < len(toks):
        t = toks[i]
        if t == "-o":          # 去掉 -o <obj>
            i += 2
            continue
        if t == "-c":          # 换成只做语法检查
            argv.append("-fsyntax-only")
            i += 1
            continue
        argv.append(t)
        i += 1
    if "-fsyntax-only" not in argv:
        argv.append("-fsyntax-only")
    r = subprocess.run(argv, cwd=e["directory"], capture_output=True, text=True)
    tag = "OK  " if r.returncode == 0 else "FAIL"
    print("  %s %s" % (tag, e["file"].replace(root + "/", "")))
    if r.returncode == 0:
        ok += 1
    else:
        fail += 1
        for line in (r.stderr or "").splitlines()[:4]:
            print("        ", line)
print("  抽样结果: %d 通过 / %d 失败" % (ok, fail))
PY
fi

# --- 6) 收尾 ---------------------------------------------------------------
say ""
say "✓ 已生成 $OUT"
say "  下一步（CLion 里）："
say "    1. Tools ▸ Compilation Database ▸ Reload（或重启 IDE 后自动检测）"
say "    2. 头文件仍飘红时先确认 Settings ▸ Build, Execution, Deployment ▸"
say "       Compilation Database 的 auto-detection 指向本工作空间根目录"
say "    3. Debug 用 install/<pkg>/lib/<pkg>/<target>，环境由 scripts/clion/env-list.sh 生成"
say "  改了 CMakeLists / package.xml 之后要重跑本脚本（编译参数变了，数据库就会过期）。"
