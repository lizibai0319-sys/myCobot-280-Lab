#!/usr/bin/env python3
"""
机械臂最小动作测试（归零 -> 姿态变化 -> 回零）
========================================================================
作用    : 验证机械臂"能不能动"，是通电后的第一个动作脚本
          1) 通信自检
          2) 归零到 [0,0,0,0,0,0]
          3) 六关节同时转到 30°（关节 6 转 20°），整体姿态变化
          4) 回到零位
前置条件: 串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、上电姿态不蜷缩、桌面清场
运行    : python3 -u test_move.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u test_move.py
风险    : 会让机械臂实际动作；速度 20 属慢速，手放在电源旁随时断电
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
SPEED = 20           # 慢速，测试阶段不要超过 30


def log(msg):
    """
    统一输出并强制刷新。

    参数:
        msg —— 要打印的内容
    返回:
        无
    用途:
        不加 flush 时 Python 会缓冲输出，脚本卡住时会看不到任何提示，
        看起来像"没反应"，所以统一走这个函数。
    """
    print(msg, flush=True)


def connect(device=DEVICE, baud=BAUD):
    """
    建立连接并确认静止和刷新模式。

    参数:
        device —— 串口设备节点，默认 /dev/ttyACM0
        baud   —— 波特率，M5 固定 115200
    返回:
        MyCobot280 实例
    """
    mc = MyCobot280(device, baud)
    prepare_demo(mc)
    return mc


def check_link(mc):
    """
    通信自检：用 get_angles 判断（4.0.8 没有 is_controller_connected）。

    参数:
        mc —— MyCobot280 实例
    返回:
        当前六个关节角度列表
    异常:
        返回不是 6 个数的列表时抛 RuntimeError，直接终止，避免带错误状态动作
    """
    angles = mc.get_angles()
    log(f"当前角度: {angles}")
    if not isinstance(angles, list) or len(angles) != 6:
        raise RuntimeError("通信失败：检查 Atom:ok / 串口 / dialout 权限")
    return angles


def send_angles_wait(mc, angles, speed=SPEED):
    """
    发送六关节角度并等待走完。

    参数:
        mc     —— MyCobot280 实例
        angles —— 长度为 6 的角度列表，单位度
        speed  —— 速度 1~100
    返回:
        无
    注意:
        send_angles 是异步的，不会阻塞，必须核对实际角度并等待停稳，
        否则下一条指令会在运动中打断上一条（历史上这是零点漂移的诱因之一）。
    """
    initial = send_checked(mc, "关节运动", angles, mc.send_angles, angles, speed)
    wait_arrival(mc, angles, initial=initial)


def main():
    """
    主流程：连接 -> 自检 -> 归零 -> 姿态变化 -> 回零。
    """
    log("脚本启动")
    mc = connect()
    try:
        check_link(mc)

        log("→ 第 1 步：归零")
        send_angles_wait(mc, [0, 0, 0, 0, 0, 0])

        log("→ 第 2 步：六关节同时转到 30°（关节 6 转 20°）")
        send_angles_wait(mc, [30, 30, 30, 30, 30, 20])

        log("→ 第 3 步：回零")
        send_angles_wait(mc, [0, 0, 0, 0, 0, 0])

        log(f"错误码: {mc.get_error_information()}")
        log("测试完成")
    finally:
        mc.close()


if __name__ == "__main__":
    main()
