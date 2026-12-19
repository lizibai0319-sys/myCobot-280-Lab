#!/usr/bin/env python3
"""
机械臂软归零（复位到当前零点定义下的零位）
========================================================================
作用    : 让机械臂运动到当前零点定义下的 [0,0,0,0,0,0] 姿态，
          并打印角度 / 坐标 / 错误码，用来核对标定是否成功。
          注意：软归零不改标定参数，只是"走回零位"；
                要改零点定义请用标定脚本（set_servo_calibration）。
前置条件: 零点已标定完成、串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、桌面清场
运行    : python3 -u reset_home.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u reset_home.py
风险    : 会让机械臂实际动作；速度 20 属慢速，手放电源旁可随时断电
核对标准: 物理姿态竖直向上、坐标 Z≈420、角度接近 0
========================================================================
"""
import os
import sys
from pathlib import Path

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import prepare_demo, send_checked, wait_arrival

from pymycobot import MyCobot280

DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200
SPEED = 20        # 低速归零，异常时可直接断电


def log(msg):
    """
    统一输出并强制刷新，避免缓冲导致看不到进度。

    参数:
        msg —— 要打印的内容
    返回:
        无
    """
    print(msg, flush=True)


def verify_communication(mc):
    """
    通信自检：4.0.8 没有 is_controller_connected，用 get_angles 判断。

    参数:
        mc —— MyCobot280 实例
    返回:
        当前六个关节角度列表
    异常:
        返回不是 6 个数的列表（常见为 -1）时抛 RuntimeError
    """
    angles = mc.get_angles()
    log(f"[通信] 复位前角度: {angles}")
    if not isinstance(angles, list) or len(angles) != 6:
        raise RuntimeError(f"通信失败，get_angles 返回 {angles}；检查 Atom:ok / 电源 / 串口")
    return angles


def go_home(mc, speed=SPEED):
    """
    软归零：运动到当前零点定义下的 [0,0,0,0,0,0]。

    参数:
        mc    —— MyCobot280 实例
        speed —— 速度 1~100，默认 20
    返回:
        无
    注意:
        send_angles 是异步的，连续检查实际角度并等待三次停稳。
    """
    log("→ 归零中（低速，手放电源旁）")
    target = [0, 0, 0, 0, 0, 0]
    initial = send_checked(mc, "软归零", target, mc.send_angles, target, speed)
    wait_arrival(mc, target, initial=initial)


def report_state(mc):
    """
    读取并输出角度、坐标、错误码，供核对标定结果。

    参数:
        mc —— MyCobot280 实例
    返回:
        本次读取到的错误码（正常为 0）
    """
    log(f"[复位后] 角度: {mc.get_angles()}")
    log(f"[复位后] 坐标: {mc.get_coords()}")
    err = mc.get_error_information()
    log(f"[复位后] 错误码: {err}")
    return err


def main():
    """
    完整复位流程：检查控制器状态 -> 通信检查 -> 归零 -> 输出状态。

    返回:
        无
    """
    log("脚本开始：机械臂复位（软归零）")

    mc = MyCobot280(DEVICE, BAUD)
    try:
        verify_communication(mc)
        prepare_demo(mc)
        go_home(mc)
        report_state(mc)
    finally:
        mc.close()

    log("复位完成。核对：物理姿态应竖直向上，坐标 Z≈420，角度接近 0。")


if __name__ == "__main__":
    main()
