#!/usr/bin/env python3
"""
演示动作：先走到目标姿态，再往复摆动 30 秒并切换底座灯颜色
========================================================================
作用    : 综合演示"运动 + 灯光"，用来直观确认机械臂响应正常
          1) 归零
          2) 分段走到目标姿态（最多 30 秒）
          3) 两个姿态来回摆动 30 秒，每次切换同步改灯色
前置条件: 串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、桌面清场、周围无人
运行    : python3 -u test_dance.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u test_dance.py
风险    : 动作幅度大且持续 30 秒（速度 80），是本目录里动作最激烈的脚本；
          跑之前务必清场，手放在电源旁
========================================================================
"""
import os

from pymycobot import MyCobot280
from motion_checks import prepare_segments, require_position, run_segments, stop_robot
import time

DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200

# 两个往复姿态（六关节角度，单位度）
POSE_A = [-1.49, 115, -143.45, 30, -33.42, 137.9]
POSE_B = [-1.49, 55, -143.45, 80, 33.42, 137.9]

REACH_TIMEOUT_SEC = 30    # 走到第一个姿态的总超时
STEP_RUN_SEC = 0.5       # 每次放行的时长
DANCE_SEC = 30           # 往复摆动持续时长
SWING_WAIT_SEC = 0.7     # 每个姿态停留时长
FAST_SPEED = 80          # 摆动速度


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
        label —— 日志标签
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


def step_to_pose(mc, target, timeout=REACH_TIMEOUT_SEC):
    """先分段到达起始姿态，未到位时禁止进入摆动。"""
    clear_and_read_error(mc, "目标动作前")
    return run_segments(mc, target, STEP_RUN_SEC, 0.1, timeout)


def dance_loop(mc, seconds=DANCE_SEC, speed=FAST_SPEED):
    """
    在两个姿态之间往复摆动，同时切换底座灯颜色。

    参数:
        mc      —— MyCobot280 实例
        seconds —— 持续时长，单位秒
        speed   —— 摆动速度 1~100
    返回:
        无
    灯色说明:
        set_color(r, g, b)，每通道 0~255；这里用深蓝和深绿区分两个姿态。
    """
    start = time.time()
    while time.time() - start < seconds:
        print("→ 姿态 A，蓝灯，肩部向大角度侧摆动。", flush=True)
        if mc.send_angles(POSE_A, speed) != 1:
            raise RuntimeError("发送姿态 A 未获确认")
        mc.set_color(0, 0, 50)          # 深蓝
        time.sleep(SWING_WAIT_SEC)

        require_position(mc, POSE_A)
        print("→ 姿态 B，绿灯，肩部反向摆回，腕部转动。", flush=True)
        if mc.send_angles(POSE_B, speed) != 1:
            raise RuntimeError("发送姿态 B 未获确认")
        mc.set_color(0, 50, 0)          # 深绿
        time.sleep(SWING_WAIT_SEC)
        require_position(mc, POSE_B)


def main():
    """
    主流程：连接 -> 自检 -> 清队列 -> 归零 -> 分段到位 -> 摆动 30 秒 -> 输出错误码。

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
        step_to_pose(mc, POSE_A)
        print(f"→ 开始往复摆动 {DANCE_SEC} 秒", flush=True)
        dance_loop(mc)

        err = mc.get_error_information()
        print("[目标动作后] 错误码:", err, flush=True)
    except BaseException:
        stop_robot(mc)
        raise
    finally:
        mc.close()


if __name__ == "__main__":
    main()
