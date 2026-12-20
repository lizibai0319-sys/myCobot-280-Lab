#!/usr/bin/env python3
"""
夹爪开合测试（状态开合 + 数值逐级变化）
========================================================================
作用    : 单独验证夹爪能不能用，不涉及机械臂关节运动
          1) 张开 -> 闭合（state 接口）
          2) 从 0 到 100 逐级设值，观察夹爪行程
前置条件: 末端装着夹爪（不是吸泵）、串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok
运行    : python3 -u test_claw.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u test_claw.py
风险    : 只有夹爪动作，机械臂本体不动；注意夹爪行程内不要放手指
========================================================================
"""
import os
from pathlib import Path
import sys

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import check_state, enable_serial_timeouts

from pymycobot import MyCobot280
import time

DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200
GRIPPER_SPEED = 30   # 夹爪速度，慢一点安全
STATE_WAIT_SEC = 2   # 开合动作到位等待
STEP_WAIT_SEC = 1    # 数值逐级变化时的每级等待


def connect(device=DEVICE, baud=BAUD):
    """
    建立连接并清空残留状态。

    参数:
        device —— 串口设备节点，默认 /dev/ttyACM0
        baud   —— 波特率，M5 固定 115200
    返回:
        MyCobot280 实例
    """
    mc = MyCobot280(device, baud)
    enable_serial_timeouts(mc)
    # 未装夹爪时实机返回 255，机械臂本身的错误码仍可能是 0。
    for _ in range(3):
        value = mc.get_gripper_value()
        # 张开极限实机会偶发过冲到 101–105；255 才是未接夹爪。
        if type(value) is int and 0 <= value <= 105:
            print(f"[夹爪] 初始读数 {value}", flush=True)
            break
        time.sleep(0.15)
    else:
        mc.close()
        raise SystemExit(f"夹爪无有效应答（{value}），已取消开合。请确认已接好自适应夹爪。")
    try:
        check_state(mc)
    except BaseException:
        mc.close()
        raise
    return mc


def toggle_state(mc, speed=GRIPPER_SPEED):
    """
    用状态接口做一次张开 -> 闭合。

    参数:
        mc    —— MyCobot280 实例
        speed —— 夹爪速度 1~100
    返回:
        无
    接口说明:
        set_gripper_state(state, speed)
          state = 0 张开
          state = 1 闭合
    """
    print("→ 张开夹爪", flush=True)
    if mc.set_gripper_state(0, speed) != 1:
        raise RuntimeError("张开夹爪指令未获确认")
    time.sleep(STATE_WAIT_SEC)

    print("→ 闭合夹爪", flush=True)
    if mc.set_gripper_state(1, speed) != 1:
        raise RuntimeError("闭合夹爪指令未获确认")
    time.sleep(STATE_WAIT_SEC)


def sweep_value(mc, start=0, end=100, step=10, speed=20):
    """
    用数值接口让夹爪从 start 逐级变到 end，观察行程是否连续。

    参数:
        mc    —— MyCobot280 实例
        start —— 起始开合值，实际方向以装配和读数为准
        end   —— 结束开合值
        step  —— 每级增量
        speed —— 夹爪速度
    返回:
        无（每级结果直接打印）
    说明:
        set_gripper_value(value, speed) 是连续量，比 state 的开关控制更细，
        调抓取力度时用它。
    """
    for value in range(start, end + 1, step):
        print(f"   夹爪值 -> {value}", flush=True)
        if mc.set_gripper_value(value, speed) != 1:
            raise RuntimeError(f"设置夹爪值 {value} 未获确认")
        time.sleep(STEP_WAIT_SEC)


def main():
    """
    主流程：连接 -> 状态开合 -> 数值扫一遍 -> 输出错误码。
    """
    print("脚本启动", flush=True)
    mc = connect()

    try:
        toggle_state(mc)
        print("\n→ 逐级设值 0 → 100，每级应能观察到开度变化", flush=True)
        sweep_value(mc, 0, 100, 10, 20)
        err = mc.get_error_information()
        if err != 0:
            raise SystemExit(f"夹爪测试结束，控制器错误码 {err}")
        print("指令发送完毕，请核对实际开合行程。", flush=True)
    finally:
        mc.close()


if __name__ == "__main__":
    main()
