#!/usr/bin/env python3
"""
步进式运动测试（用 pause / resume 把一次运动拆成小段）
========================================================================
作用    : 让机械臂朝目标角度一点一点挪过去，每走一小段就暂停
          1) 归零
          2) 低速发一条整目标指令
          3) 循环：放行 0.2s -> 暂停 -> 等 2s -> 判断是否到位
          4) 到位或超时即退出，并输出错误码
前置条件: 串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、桌面清场
运行    : python3 -u test_step.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u test_step.py
风险    : 目标姿态是大姿态（关节 3 接近 -143°），会实际动作；
          速度 10 很慢，但仍要手放在电源旁
用途    : 观察分段运动过程，也可以用来做"可控小步进"的实验
========================================================================
"""
import os

from pymycobot import MyCobot280
from motion_checks import prepare_segments, require_position, run_segments, stop_robot
import time

DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200

# 目标姿态（六关节角度，单位度）
TARGET_POS = [-1.49, 115, -143.45, 30, -33.42, 137.9]

STEP_RUN_SEC = 0.2      # 每次放行时长（走一小段）
STEP_PAUSE_SEC = 2.0    # 每次暂停后等待时长
TIMEOUT_SEC = 90        # 总超时


def verify_communication(mc):
    """
    读取关节角度，验证与机械臂通信是否正常。

    参数:
        mc —— MyCobot280 实例
    返回:
        当前六个关节角度列表
    异常:
        返回不是 6 个数的列表时抛 RuntimeError
    """
    angles = mc.get_angles()
    print("角度:", angles, flush=True)
    if not isinstance(angles, list) or len(angles) != 6:
        raise RuntimeError("通信失败，请检查串口和机械臂电源")
    return angles


def clear_and_read_error(mc, label):
    """
    清空错误码寄存器，并打印清空后读到的错误码。

    参数:
        mc    —— MyCobot280 实例
        label —— 日志标签，如"归零前"
    返回:
        清空后读取到的错误码（正常为 0）
    """
    mc.clear_error_information()
    err = mc.get_error_information()
    print(f"[{label}] 清空后错误码: {err}", flush=True)
    return err


def reset_to_zero(mc):
    """
    归零并输出错误码。

    参数:
        mc —— MyCobot280 实例
    返回:
        归零后的错误码
    """
    clear_and_read_error(mc, "归零前")
    print("→ 六轴归零，机械臂应恢复竖直。", flush=True)
    mc.sync_send_angles([0] * 6, 20)
    require_position(mc, [0] * 6)
    err = mc.get_error_information()
    print("[归零后] 错误码:", err, flush=True)
    return err


def step_towards(mc, target, run_sec=STEP_RUN_SEC, pause_sec=STEP_PAUSE_SEC, timeout=TIMEOUT_SEC):
    """间歇转动，超时或回读失败时停止并抛出异常。"""
    clear_and_read_error(mc, "目标动作前")
    return run_segments(mc, target, run_sec, pause_sec, timeout)


def main():
    """
    主流程：连接 -> 自检 -> 清队列 -> 归零 -> 步进到目标 -> 输出错误码。

    参数:
        无
    返回:
        无
    """
    mc = MyCobot280(DEVICE, BAUD)
    try:
        verify_communication(mc)

        prepare_segments(mc)

        reset_to_zero(mc)
        step_towards(mc, TARGET_POS)

        err = mc.get_error_information()
        print("[目标动作后] 错误码:", err, flush=True)
    except BaseException:
        stop_robot(mc)
        raise
    finally:
        mc.close()


if __name__ == "__main__":
    main()
