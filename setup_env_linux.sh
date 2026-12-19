#!/usr/bin/env bash
# ==============================================================================
# setup_env_linux.sh — 环境自检 + 依赖安装（Linux / WSL 专用）
# ------------------------------------------------------------------------------
# 作用:
#   1) 确认当前运行在 Linux（含 WSL），否则提示改用 Windows 的 setup_env_win.ps1
#   2) 查找可用的 Python 3，并校验版本是否 >= 3.8
#   3) 没装 Python / 版本太旧时，按 Linux 给出安装指引后退出，不做半吊子安装
#   4) 创建项目虚拟环境 .venv（默认）或装到当前用户 Python（--system）
#   5) 安装本仓库依赖，并逐个 import 验证是否真的可用
# 前置条件:
#   - 能联网（pip 需要下载包）；-u 参数可选，脚本自己会刷新输出
#   - 不要用 sudo 运行本脚本（虚拟环境不需要 root）
#   - 机械臂 / 相机硬件不参与本脚本，这里只装软件依赖
# 运行:
#   bash setup_env_linux.sh                  # 默认：建 .venv 并装依赖（推荐）
#   bash setup_env_linux.sh --check-only     # 只体检环境，不建环境、不装包
#   bash setup_env_linux.sh --system         # 装到当前用户 Python（--user），不建 .venv
#   bash setup_env_linux.sh --minimal        # 不装可选依赖 matplotlib
#   bash setup_env_linux.sh --with-apriltag  # 额外装 07 的兜底检测后端 pupil-apriltags
#   bash setup_env_linux.sh --help           # 帮助
#   Windows 原生请改用同目录的 setup_env_win.ps1（PowerShell），不要用本 .sh
# 风险:
#   - 会创建 .venv/ 目录并下载 pip 包（占磁盘、需联网）
#   - --system 会修改用户级 Python 环境；PEP 668 系统上 pip 可能拒绝安装
#   - 不改动仓库里任何已有脚本，也不替换系统自带的 python3
# ==============================================================================

# 不用 -e：检测类命令允许失败，靠显式 if 判断流程；-u 防止拼错变量名
set -uo pipefail

# ---------- 输出样式（非交互终端自动降级为无颜色） ----------
if [ -t 1 ]; then
  RED=$'\033[31m'; GREEN=$'\033[32m'; YELLOW=$'\033[33m'; BLUE=$'\033[34m'; NC=$'\033[0m'
else
  RED=""; GREEN=""; YELLOW=""; BLUE=""; NC=""
fi
step() { echo; echo "==> $*"; }
log()  { echo "${BLUE}[信息]${NC} $*"; }
ok()   { echo "${GREEN}[ OK ]${NC} $*"; }
warn() { echo "${YELLOW}[注意]${NC} $*"; }
err()  { echo "${RED}[错误]${NC} $*" >&2; }
die()  { err "$*"; exit 1; }

# ---------- 可调项 ----------
MIN_PY_MAJOR=3
MIN_PY_MINOR=8
VENV_NAME=".venv"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ---------- 参数解析 ----------
MODE="venv"; MINIMAL=0; WITH_APRILTAG=0; CHECK_ONLY=0
for arg in "$@"; do
  case "$arg" in
    --system)        MODE="system" ;;
    --minimal)       MINIMAL=1 ;;
    --with-apriltag) WITH_APRILTAG=1 ;;
    --check-only)    CHECK_ONLY=1 ;;
    -h|--help)
      sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) warn "忽略未知参数：$arg" ;;
  esac
done

# ==============================================================================
# 第 1 步：确认 Linux / 识别 WSL
# ==============================================================================
step "第 1 步 / 共 6 步：确认 Linux 环境"
OS_RAW="$(uname -s 2>/dev/null || echo unknown)"
case "$OS_RAW" in
  Linux*) ok "Linux 内核（$OS_RAW）" ;;
  *)
    err "当前系统不是 Linux（$OS_RAW）。本脚本只支持 Linux / WSL。"
    err "Windows 原生请改用同目录的 setup_env_win.ps1（PowerShell，不是 .sh）。"
    exit 1
    ;;
esac

# 细分：Linux 上判断是不是 WSL
IS_WSL=0
if grep -qi microsoft /proc/version 2>/dev/null; then
  IS_WSL=1
  log "检测到 WSL 环境（串口/相机通常需要宿主机 usbipd 透传）"
fi

# ==============================================================================
# 第 2 步：查找 Python 3
# ==============================================================================
step "第 2 步 / 共 6 步：查找可用的 Python 3"

# 依次尝试常见命令名；必须是 Python 3 且能正常执行
find_python() {
  local cand
  # 允许用 PYTHON=python3.10 bash setup_env_linux.sh 指定解释器（4.0.8 在高版本 Python 上可能装不上）
  if [ -n "${PYTHON:-}" ]; then
    if command -v "$PYTHON" >/dev/null 2>&1 && \
       "$PYTHON" -c 'import sys; sys.exit(0 if sys.version_info[0] == 3 else 1)' >/dev/null 2>&1; then
      echo "$PYTHON"; return 0
    fi
    warn "环境变量 PYTHON=$PYTHON 不可用，忽略并继续自动查找。"
  fi
  for cand in python3 python python3.12 python3.11 python3.10 python3.9 python3.8; do
    if command -v "$cand" >/dev/null 2>&1; then
      if "$cand" -c 'import sys; sys.exit(0 if sys.version_info[0] == 3 else 1)' >/dev/null 2>&1; then
        echo "$cand"; return 0
      fi
    fi
  done
  return 1
}

PY="$(find_python || true)"
if [ -z "$PY" ]; then
  warn "没有找到任何可用的 Python 3。请先安装："
  echo "  sudo apt update"
  echo "  sudo apt install -y python3 python3-venv python3-pip"
  echo "  装完后重新运行：bash setup_env_linux.sh"
  exit 1
fi
PY_PATH="$(command -v "$PY")"
ok "找到 Python 解释器：$PY  ($PY_PATH)"

# ==============================================================================
# 第 3 步：校验版本
# ==============================================================================
step "第 3 步 / 共 6 步：校验 Python 版本（要求 >= ${MIN_PY_MAJOR}.${MIN_PY_MINOR}）"

if ! "$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 8) else 1)' >/dev/null 2>&1; then
  PY_VER="$("$PY" -c 'import sys; print(".".join(map(str, sys.version_info[:3])))' 2>/dev/null || echo 未知)"
  warn "当前 Python 版本过低（$PY_VER），需要 3.8 或更高。请先升级："
  echo "  sudo apt update && sudo apt install -y python3.10 python3.10-venv"
  echo "  再用新解释器重跑：python3.10 setup_env_linux.sh"
  exit 1
fi
PY_VER="$("$PY" -c 'import sys; print(".".join(map(str, sys.version_info[:3])))' 2>/dev/null)"
ok "版本合格：$PY_VER"

# 只体检模式到这里就结束
if [ "$CHECK_ONLY" -eq 1 ]; then
  echo
  ok "环境体检完成（--check-only：未创建虚拟环境、未安装任何包）"
  log "识别结果：Python=$PY ($PY_VER)   WSL=$IS_WSL"
  exit 0
fi

# ==============================================================================
# 第 4 步：确认 pip 可用
# ==============================================================================
step "第 4 步 / 共 6 步：确认 pip 可用"

ensure_pip() {
  local py="$1"
  "$py" -m pip --version >/dev/null 2>&1 && return 0
  log "当前 Python 没有 pip，尝试用 ensurepip 补装..."
  if "$py" -m ensurepip --user >/dev/null 2>&1; then
    ok "ensurepip 补装成功"
    return 0
  fi
  warn "ensurepip 也失败了，请先安装 pip："
  echo "  sudo apt install -y python3-pip（Ubuntu / WSL）"
  return 1
}
ensure_pip "$PY" || exit 1

# ==============================================================================
# 第 5 步：准备安装目标（虚拟环境 or 系统用户环境）
# ==============================================================================
step "第 5 步 / 共 6 步：准备安装目标"

# 决定 pip 调用命令，以及最终用来跑实验的 Python
if [ "$MODE" = "venv" ]; then
  VENV_DIR="$SCRIPT_DIR/$VENV_NAME"
  VENV_PY="$VENV_DIR/bin/python"
  PY_FINAL="$VENV_PY"

  # 如果已经在某个虚拟环境里，提示但不强制
  if [ -n "${VIRTUAL_ENV:-}" ]; then
    log "检测到已激活的虚拟环境：$VIRTUAL_ENV（脚本仍会在仓库内建独立 .venv）"
  fi

  if [ -x "$PY_FINAL" ]; then
    ok "复用已有虚拟环境：$VENV_DIR"
  else
    log "创建新虚拟环境：$VENV_DIR"
    if ! "$PY" -m venv "$VENV_DIR" >/dev/null 2>&1; then
      warn "创建虚拟环境失败，通常是缺少 venv / ensurepip 组件。请安装："
      echo "  sudo apt install -y python3-venv"
      echo "  装好后重跑；或直接用 bash setup_env_linux.sh --system 跳过虚拟环境。"
      exit 1
    fi
    ok "虚拟环境已创建"
  fi

  PIP_CMD=("$PY_FINAL" -m pip)
  log "后续所有包都装进这个独立环境，不会污染系统 Python。"
else
  PY_FINAL="$PY"
  PIP_CMD=("$PY" -m pip install --user)
  warn "--system 模式：依赖装到用户级 Python（--user）；若系统启用了 PEP 668 被拒，请改用默认的 .venv 模式。"
fi

# ==============================================================================
# 第 6 步：安装依赖 + 验证
# ==============================================================================
step "第 6 步 / 共 6 步：安装依赖并验证"

# 先升级 pip（虚拟环境里尤其需要）
if [ "$MODE" = "venv" ]; then
  "${PIP_CMD[@]}" install --upgrade pip >/dev/null 2>&1 \
    && ok "pip 已升级到最新版" \
    || warn "pip 升级失败（不影响后续安装，继续）"
fi

# 必需依赖：pymycobot(串口)、opencv-python(cv2)、numpy、pyserial(serial)
# pymycobot 锁 4.0.8：全部实验代码按此版本写就（无 is_controller_connected、
# 不能靠 sync_send_coords 返回值判断到位）；装最新版可能与代码假设不符。
PYMYCOBOT_VER="4.0.8"
PKGS="numpy opencv-python pymycobot==$PYMYCOBOT_VER pyserial"
# 可选：matplotlib 供 10 的 analyze 画收敛曲线
if [ "$MINIMAL" -eq 0 ]; then
  PKGS="$PKGS matplotlib"
fi

log "准备安装：$PKGS"
if ! "${PIP_CMD[@]}" install $PKGS; then
  warn "依赖安装失败。最常见的原因是 pymycobot==$PYMYCOBOT_VER 在较新的 Python（如 3.12/3.13）上没有预编译包或构建失败。"
  echo "  处理顺序："
  echo "  1) 换用 Python 3.8–3.11 重跑（与实验验证环境一致，最推荐）："
  echo "     PYTHON=python3.10 bash setup_env_linux.sh"
  echo "  2) 确实需要最新版 Python 时，把本脚本的 PYMYCOBOT_VER 改成空字符串以装最新版，"
  echo "     但代码按 4.0.8 的行为写就，改后需自行回归验证（见各脚本顶部说明）。"
  echo "  3) 网络问题：可设置国内镜像后重试，例如"
  echo "     export PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple"
  echo "  4) 权限/PEP 668：改用默认的 bash setup_env_linux.sh（虚拟环境模式）"
  exit 1
fi
ok "必需依赖安装完成"

# 07 的兜底检测后端（可选）
if [ "$WITH_APRILTAG" -eq 1 ]; then
  log "安装 07 的兜底检测后端 pupil-apriltags..."
  if "${PIP_CMD[@]}" install pupil-apriltags; then
    ok "pupil-apriltags 安装完成"
  else
    warn "pupil-apriltags 安装失败；07 仍可用编译好的 C++ pose，不影响其他实验。"
  fi
fi

# 逐个 import 验证（真正能 import 才算成功）
step "验证：逐个 import 关键模块"
"$PY_FINAL" - <<'PYEOF' || exit 1
import sys
mods = ["numpy", "cv2", "pymycobot", "serial"]
try:
    import matplotlib  # noqa: F401
    mods.append("matplotlib")
except ImportError:
    print("[跳过] matplotlib 未安装（--minimal 模式，不影响 08/09/11）")
for name in mods:
    try:
        __import__(name)
        print("[ OK ] import %s" % name)
    except Exception as e:
        print("[失败] import %s -> %s" % (name, e))
        sys.exit(1)
print("[ OK ] Python %s" % sys.version.split()[0])
PYEOF

# ==============================================================================
# 完成：打印后续使用说明
# ==============================================================================
echo
ok "全部完成！环境已经就绪。"
if [ "$MODE" = "venv" ]; then
  echo
  echo "以后每次开新终端，先激活虚拟环境再跑实验脚本："
  echo "  cd $(basename "$SCRIPT_DIR")"
  echo "  source $VENV_NAME/bin/activate"
  echo "  python -u 08_抓得准_比例尺/scale_k.py --help"
  echo "  （退出虚拟环境：deactivate）"
else
  echo
  echo "依赖已装到用户 Python，可直接运行（无需激活）："
  echo "  python3 -u 08_抓得准_比例尺/scale_k.py --help"
fi

echo
echo "=================================================================="
echo "平台硬件准备（pip 装不了的部分：驱动 / 权限 / USB 透传）"
echo "=================================================================="
if [ "$IS_WSL" -eq 1 ]; then
  echo "【WSL — 串口和相机都要从 Windows 宿主机透传进来】"
  echo "  1) Windows 侧（管理员 PowerShell）装 usbipd-win：winget install --interactive --exact dorssel.usbipd-win"
  echo "  2) 列出设备：usbipd list，记下机械臂和相机各自的 BUSID"
  echo "  3) 绑定+附加（每台设备各一次，重开 WSL 后需重新 attach）："
  echo "     usbipd bind --busid <BUSID>"
  echo "     usbipd attach --wsl --busid <BUSID>"
  echo "  4) WSL 侧确认：ls /dev/ttyACM*（串口）、ls /dev/video*（相机）能列出设备"
  echo "  5) 把当前用户加入设备组（一次即可，之后重开终端生效）："
  echo "     sudo usermod -aG dialout,video \$USER"
else
  echo "【原生 Linux】"
  echo "  - 串口/相机一般是内核免驱；把当前用户加入设备组（一次即可，重开终端生效）："
  echo "    sudo usermod -aG dialout,video \$USER"
  echo "  - 确认：ls /dev/ttyACM*（串口）、ls /dev/video*（相机）能列出设备"
  echo "  - 串口被占用时查：sudo fuser -v /dev/ttyACM0"
fi
echo
echo "通用确认：机械臂上电、底座屏幕停在 Atom:ok、串口没被其他程序占用。"
echo "自检可跑：python -u 01_基础与诊断/check_status.py"
log "本脚本只装 Python 依赖；驱动/权限/透传需按上面手动完成，各实验细节见其 README。"
