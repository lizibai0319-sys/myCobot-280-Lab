#!/usr/bin/env python3
"""
单关节转动 + 关节限位查询
========================================================================
作用    : 1) 让关节 5 转到 -110°（速度 20，慢速）
          2) 逐个打印 6 个关节的软件限位（最小角 / 最大角）
前置条件: 串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、关节周围清场
运行    : python3 -u send_angle.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u send_angle.py
风险    : 会让关节 5 实际转动；速度 20 属慢速，手放在电源旁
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

DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200
SPEED = 20           # 慢速，安全第一


def connect(device=DEVICE, baud=BAUD):
    """
    建立与机械臂的串口连接并确认静止和刷新模式。

    参数:
        device —— 串口设备节点，默认 /dev/ttyACM0
        baud   —— 波特率，M5 固定 115200
    返回:
        MyCobot280 实例
    """
    mc = MyCobot280(device, baud)
    prepare_demo(mc)
    return mc


def move_joint(mc, joint_id, angle, speed=SPEED):
    """
    让指定的单个关节转到目标角度并等待停稳。

    参数:
        mc      —— MyCobot280 实例
        joint_id—— 关节编号 1~6（不是列表下标）
        angle   —— 目标角度，单位度
        speed   —— 速度 1~100，越小越慢
    返回:
        无
    注意:
        send_angle 是异步的 —— 发完立刻返回，必须核对实际角度并等待停稳。
    """
    target = validate_pose(mc.get_angles())
    lo = mc.get_joint_min_angle(joint_id)
    hi = mc.get_joint_max_angle(joint_id)
    if type(lo) in (int, float) and type(hi) in (int, float) and -180 <= lo < hi <= 180:
        if not (lo <= angle <= hi):
            raise RuntimeError(f"J{joint_id} 目标 {angle}° 超出限位 [{lo}, {hi}]")
    target[joint_id - 1] = angle
    print(f"→ 关节 {joint_id} 转到 {angle}°（速度 {speed}）", flush=True)
    initial = send_checked(mc, f"J{joint_id}->{angle}°", target, mc.send_angle, joint_id, angle, speed)
    wait_arrival(mc, target, initial=initial)


def print_joint_limits(mc):
    """
    逐个读取并打印 6 个关节的软件限位。

    参数:
        mc —— MyCobot280 实例
    返回:
        无（结果直接打印）
    用途:
        规划动作前先看限位，避免发出超范围角度被固件拒绝或撞限位。
    """
    for joint in range(1, 7):
        min_angle = mc.get_joint_min_angle(joint)
        max_angle = mc.get_joint_max_angle(joint)
        print(f"J{joint}: min={min_angle}, max={max_angle}", flush=True)


def main():
    """主流程：连接 -> 转关节 5 -> 打印全部关节限位。"""
    mc = connect()
    try:
        # 关节 5 是腕部俯仰关节，-110° 让末端朝下
        move_joint(mc, 5, -110)

        print("\n各关节软件限位：", flush=True)
        print_joint_limits(mc)

        print(f"\n错误码: {mc.get_error_information()}", flush=True)
    finally:
        mc.close()


if __name__ == "__main__":
    main()
