#!/usr/bin/env python3
"""
机械臂动作测试（归零 -> 末端 Z 轴下降 150mm -> 回起点）
========================================================================
作用    : 验证坐标控制链路，是"坐标抓取"的地基
          1) 连接并验证通信
          2) 归零
          3) 读取起点坐标，Z 轴下降 150mm（mode=0 关节运动）
          4) 回到起点
          5) 连续检查控制器状态与实际位姿
前置条件: 串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、桌面清场、末端下方无遮挡
运行    : python3 -u test_flat.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u test_flat.py
风险    : 会让机械臂实际动作；下降 150mm 幅度较大，速度 40
          注意 Z 轴合法范围是 -128 ~ 434，归零后 Z≈420，往上空间极小
========================================================================
"""

import os
import sys
from pathlib import Path

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import prepare_demo, send_checked, wait_arrival, validate_pose

from pymycobot import MyCobot280
import time

# ---------------- 配置 ----------------
DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200
SPEED = 40


def connect(device=DEVICE, baud=BAUD):
    """
    建立与机械臂的连接。

    参数:
        device —— 串口设备节点，默认 /dev/ttyACM0
        baud   —— 波特率，M5 固定 115200
    返回:
        MyCobot280 实例（构造时不校验机械臂是否在线，要靠后面 get_angles 验证）
    """
    return MyCobot280(device, baud)


def verify_communication(mc):
    """
    读取关节角度，验证与机械臂通信是否正常。

    参数:
        mc —— MyCobot280 实例
    返回:
        当前六个关节角度列表
    异常:
        返回不是 6 个数的列表时抛 RuntimeError（通常是 Atom 没应答返回 -1）
    """
    angles = mc.get_angles()
    print("角度:", angles, flush=True)
    if not isinstance(angles, list) or len(angles) != 6:
        raise RuntimeError("通信失败，请检查串口和机械臂电源")
    return angles


def print_position(mc, label):
    """
    读取并打印当前末端坐标，失败时重试。

    参数:
        mc    —— MyCobot280 实例
        label —— 打印标签，如"起点坐标"
    返回:
        [x, y, z, rx, ry, rz] 坐标列表（mm / 度）
    异常:
        连续 3 次读不到合法坐标时抛 RuntimeError
    """
    for attempt in range(3):
        coords = mc.get_coords()
        if isinstance(coords, list) and len(coords) == 6:
            print(f"{label}: {coords}", flush=True)
            return validate_pose(coords)
        print(f"{label} 读取失败 (第 {attempt + 1} 次): {coords}", flush=True)
        time.sleep(0.5)
    raise RuntimeError(f"{label} 读取坐标失败，最后一次返回值: {coords}")


# ---------------- 具体动作 ----------------

def go_home(mc, speed=SPEED):
    """
    将所有关节角归零。

    参数:
        mc    —— MyCobot280 实例
        speed —— 速度 1~100
    返回:
        无（停稳并核实角度后返回）
    """
    print("归零中...", flush=True)

    target = [0] * 6
    initial = send_checked(mc, "归零", target, mc.send_angles, target, speed)
    wait_arrival(mc, target, initial=initial)


def move_to_coords(mc, target, speed=SPEED, mode=0):
    """
    按给定末端坐标移动。

    参数:
        mc     —— MyCobot280 实例
        target —— 目标坐标 [x, y, z, rx, ry, rz]，mm / 度
        speed  —— 速度 1~100
        mode   —— 0 关节运动（不保证直线路径，更容易到位）
                  1 直线运动（末端走直线，但不可达时整条指令不执行）
    返回:
        无
    """
    target = validate_pose(target)
    initial = send_checked(mc, f"坐标移动(mode={mode})", target, mc.send_coords, target, speed, mode, coords=True)
    actual = wait_arrival(mc, target, coords=True, initial=initial)
    print("到达:", actual, " mode:", mode, flush=True)


# ---------------- 主流程 ----------------

def main():
    """
    主流程：连接 -> 自检 -> 归零 -> 记起点 -> Z 下降 150mm -> 回起点。

    返回:
        无
    """
    print("脚本开始", flush=True)

    # 1) 连接并验证通信
    mc = connect()
    try:
        verify_communication(mc)
        prepare_demo(mc)

        # 2) 归零
        go_home(mc)

        # 3) 记录归零后的起点坐标
        start_coords = print_position(mc, "起点坐标")

        # 4) Z 轴下降（归零后 Z≈420，离上限 434 只剩 14mm，只能往下走）
        down_coords = list(start_coords)
        down_coords[2] = round(down_coords[2] - 150, 2)
        if down_coords[2] < 60:
            raise RuntimeError(f"目标高度 Z={down_coords[2]} mm 过低（安全下限 60 mm），取消下降")
        print("下降到:", down_coords, flush=True)
        move_to_coords(mc, down_coords, SPEED, 0)

        # 5) 回到起点
        print("返回起点", flush=True)
        move_to_coords(mc, start_coords, SPEED, 0)

        print("完成", flush=True)
    finally:
        mc.close()


if __name__ == "__main__":
    main()
