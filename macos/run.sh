#!/bin/bash
# Finder launches .command files with an arbitrary working directory.
set -eu
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin:/usr/sbin:/sbin
unset PYTHONHOME PYTHONPATH PYTHONSTARTUP VIRTUAL_ENV CONDA_PREFIX __PYVENV_LAUNCHER__
unset QT_PLUGIN_PATH QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM QML2_IMPORT_PATH
unset MYCOBOT_CAMERA_PATH MYCOBOT_HANDEYE_DIR MYCOBOT_PORT MYCOBOT_CAM MYCOBOT_GUI
export PYTHONNOUSERSITE=1 PYTHONUTF8=1 PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg
export PIP_CONFIG_FILE=/dev/null
finish() {
    status=$?
    if [ "$status" != 0 ]; then
        echo "启动或检查未完成，请查看上方错误和《快速开始.txt》。"
        if [ -t 0 ]; then read -r -p "按回车退出…" _ || :; fi
    fi
}
trap finish EXIT
if [ "$(uname -s)" != Darwin ] || [ ! -f macos/target ]; then
    echo "请使用完整的 macOS 离线包。"
    exit 1
fi
target=$(cat macos/target)
host=x86_64
if [ "$(sysctl -n hw.optional.arm64 2>/dev/null || :)" = 1 ] || [ "$(uname -m)" = arm64 ]; then
    host=arm64
fi
if [ "$host" != "$target" ]; then
    echo "此包适用于 $target，当前 Mac 请使用 $host 包（arm64 对应 Apple 芯片，x86_64 对应 Intel）。"
    exit 1
fi
version=$(sw_vers -productVersion)
if [ "${version%%.*}" -lt 13 ]; then
    echo "本版 OpenCV 需要 macOS 13 或更高版本。"
    exit 1
fi
if [ ! -f macos/python.tar.gz ] || [ ! -d macos/wheels ]; then
    echo "缺少离线运行库，请完整解压对应芯片的 ZIP。"
    exit 1
fi
if [ ! -w . ]; then
    echo "请把完整文件夹复制到本机可写目录。"
    exit 1
fi
key=$(shasum -a 256 macos/requirements.lock | cut -c1-16)
runtime="$PWD/.runtime-$target-$key"
if [ ! -f "$runtime/.ready" ]; then
    echo "首次启动，正在本机展开 $target 运行库并校验离线依赖…"
    shasum -a 256 -c macos/python.sha256
    stage=$(mktemp -d "$PWD/.mac-setup.XXXXXXXX")
    tar -xzf macos/python.tar.gz -C "$stage"
    py="$stage/python/bin/python3"
    "$py" -I -B -m pip --isolated --disable-pip-version-check install --no-cache-dir \
        --no-index --find-links=macos/wheels --only-binary=:all: --require-hashes \
        --no-compile -r macos/requirements.lock
    "$py" -I -B -m pip --isolated --disable-pip-version-check check
    "$py" -I -B -c 'import sys, platform, AVFoundation, cv2, serial, pymycobot, PySide6.QtWidgets
assert platform.machine() == sys.argv[1] and cv2.videoio_registry.hasBackend(cv2.CAP_AVFOUNDATION)' "$target"
    "$py" -B -X utf8 -u console/launcher.py --check
    touch "$stage/python/.ready"
    if [ -e "$runtime" ]; then
        echo "发现已有运行目录，请关闭重复启动的窗口并重新打开。"
        exit 1
    fi
    mv "$stage/python" "$runtime"
    rmdir "$stage"
fi
py="$runtime/bin/python3"
if [ "$1" = --verify ]; then
    "$py" -B -X utf8 -u console/launcher.py --check
    "$py" -B -X utf8 -u console/simulate.py
    "$py" -B -X utf8 -u console/test_gui.py
    echo "用虚拟设备测试 08–11。临时 CSV 将在验证后自动清理…"
    "$py" -B -X utf8 -u tests/test_labs.py --defaults
    "$py" -B -X utf8 -u tests/test_batches.py
    echo "自检、模拟、界面和 CSV 测试通过。未发送实机指令。"
    if [ -t 0 ]; then read -r -p "按回车退出…" _ || :; fi
else
    "$py" -B -X utf8 -u console/launcher.py "$@"
fi
