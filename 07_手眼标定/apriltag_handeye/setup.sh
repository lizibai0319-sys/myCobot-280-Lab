#!/usr/bin/env bash
# 一键准备 + 编译（在本目录执行：bash setup.sh；或在仓库根目录：bash 07_手眼标定/apriltag_handeye/setup.sh）
#
# 做两件事：
#   1. 如果 thirdparty/ethz_apriltag2 不存在，从 kalibr 源码里拷一份进来
#      （检测行为因此与 kalibr 完全一致，且不需要任何 pip 包；已拷贝则跳过）
#   2. cmake 配置 + make
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="${KALIB_APRILTAG_SRC:-$HOME/kalibr_ws/src/kalibr/aslam_offline_calibration/ethz_apriltag2}"
DST="$HERE/thirdparty/ethz_apriltag2"

if [ ! -f "$DST/include/apriltags/TagDetector.h" ]; then
    if [ ! -f "$SRC/include/apriltags/TagDetector.h" ]; then
        echo "[错误] 找不到 kalibr 的 apriltag 源码：" >&2
        echo "       $SRC" >&2
        echo "       如果你把 kalibr 放在别处，改本脚本的 SRC 变量。" >&2
        exit 1
    fi
    echo "[1/3] 拷贝 ethz_apriltag2 -> thirdparty/"
    mkdir -p "$HERE/thirdparty"
    cp -r "$SRC" "$HERE/thirdparty/"
else
    echo "[1/3] thirdparty/ethz_apriltag2 已存在，跳过拷贝"
fi

echo "[2/3] cmake 配置"
mkdir -p "$HERE/build"
cd "$HERE/build"
cmake .. -DCMAKE_BUILD_TYPE=Release

echo "[3/3] 编译"
cmake --build . --parallel

echo
echo "=============================================="
echo "完成："
echo "  阶段1 检测  $HERE/build/detect"
echo "  阶段2 位姿  $HERE/build/pose"
echo "  阶段3/4 求解 $HERE/build/solve"
echo
echo "完成，可试一张已有图（任选其一）："
echo "  ./build/pose ../capture_handeye/images/000.jpg        # 在 07_手眼标定/apriltag_handeye 下"
echo "  07_手眼标定/apriltag_handeye/build/pose 07_手眼标定/capture_handeye/images/000.jpg   # 在仓库根目录下"
echo "然后求 T_ee_cam（在仓库根目录下）："
echo "  cd 07_手眼标定/capture_handeye && python3 -u handeye_solve.py"
echo "  # C++ 求解：cd 07_手眼标定/capture_handeye && ../apriltag_handeye/build/solve --images images"
echo "=============================================="
