#!/usr/bin/env bash
# ============================================================================
# env-list.sh —— 把 scripts/env.sh 激活后的 ROS 环境打印成 CLion 能吃的两种格式
#
# 为什么需要：
#   CLion 的 Debug 配置不会替你 source setup.bash。直接跑 install/gps/lib/gps/
#   gps_node 时，缺 AMENT_PREFIX_PATH / LD_LIBRARY_PATH 就会出现
#   “找不到 rmw 实现”“plugin 加载失败”这类与代码无关的报错。
#   环境只有一份真相源（scripts/env.sh），本脚本只负责把它导出成文本，
#   供 CLion 的 Run Configuration 粘贴（或 EnvFile 插件读取）。
#
# 输出格式：
#   默认        KEY=VALUE，一行一个（.env / EnvFile 插件直接吃）
#   --clion     KEY=VALUE;KEY=VALUE 单行（粘贴进 CLion 的 Environment variables 输入框）
#   --keys      只列变量名（排查“到底注入了什么”）
#
# 只导出与 ROS 运行相关的变量，不把整个 env 灌进 IDE
# （否则 HOME/PATH/PS1 之类全部覆盖，反而更难排查）。
#
# 用法：
#   scripts/clion/env-list.sh                 # 默认格式
#   scripts/clion/env-list.sh --clion         # 粘贴版
#   scripts/clion/env-list.sh --clion > /tmp/ros.env   # 存成文件
# ============================================================================
set -euo pipefail

HERE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
ROOT="$(cd -- "$HERE/../.." && pwd)"

FORMAT=plain
case "${1:-}" in
    --clion) FORMAT=clion ;;
    --keys)  FORMAT=keys ;;
    -h|--help)
        sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'
        exit 0
        ;;
    "") ;;
    *) echo "未知参数：$1（-h 看用法）" >&2; exit 2 ;;
esac

# 用 rosenv 拿环境：子进程里 source，零残留，不会污染调用者的终端
ENV_DUMP="$("$ROOT/scripts/rosenv" bash -c 'env')"

FORMAT="$FORMAT" ENV_DUMP="$ENV_DUMP" python3 - <<'PY'
import os, sys

# 白名单：只有这些变量会影响 ROS 节点的启动与插件加载
WHITELIST = [
    "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION", "ROS_DOMAIN_ID",
    "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION", "RCUTILS_LOGGING_BUFFERED_STREAM",
    "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH",
    "LD_LIBRARY_PATH", "PYTHONPATH", "PATH",
    "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE",
    "LIVOX_",  # 前缀匹配预留
]

env = {}
for line in os.environ["ENV_DUMP"].splitlines():
    if "=" not in line:
        continue
    k, v = line.split("=", 1)
    env[k] = v

keys = [k for k in WHITELIST if k in env and not k.endswith("_")]
# 前缀类（LIVOX_*）单独收
keys += [k for k in env if k.startswith("LIVOX_") and k not in keys]
keys = sorted(set(keys))

fmt = os.environ["FORMAT"]
if fmt == "keys":
    print("\n".join(keys))
elif fmt == "clion":
    print(";".join("%s=%s" % (k, env[k]) for k in keys))
else:
    for k in keys:
        print("%s=%s" % (k, env[k]))
PY
