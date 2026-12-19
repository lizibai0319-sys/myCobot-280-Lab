#!/usr/bin/env python3
"""
串口通信分层诊断
========================================================================
作用    : 分两层定位"连不上机械臂"的原因
          第 1 层 —— 串口本身能不能打开（权限 / 设备节点 / 被别的进程占用）
          第 2 层 —— pymycobot 能不能收到机械臂应答（Atom 是否在工作）
前置条件: 机械臂上电，底座屏幕停在 Atom:ok；串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）
运行    : python3 -u check_status.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u check_status.py
风险    : 无 —— 全程只读，不发运动指令，可随时运行
========================================================================
"""
import os
import sys

import serial
from pymycobot import MyCobot280

DEVICE = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200


def check_serial_layer(device=DEVICE, baud=BAUD):
    """
    第 1 层：只验证串口能不能打开，不发任何机械臂指令。

    参数:
        device —— 串口设备节点，默认 /dev/ttyACM0
        baud   —— 波特率，M5 固定 115200

    返回:
        True —— 串口可正常打开
        打不开时直接打印原因并终止程序（后面的检查没有意义）

    打不开的常见原因:
        1) 用户不在 dialout 组  ->  groups 里看不到 dialout
        2) 设备节点不存在        ->  ls /dev/ttyACM*  为空，说明 USB 透传掉了
        3) 被上个脚本残留占用    ->  sudo fuser -v /dev/ttyACM0
    """
    try:
        ser = serial.Serial(device, baud, timeout=1)
        print(f"[串口层] 打开成功，波特率: {ser.baudrate}", flush=True)
        ser.close()
        return True
    except Exception as e:
        print(f"[串口层] 失败: {e}", flush=True)
        if sys.platform == "darwin":
            print("  → 在系统信息的 USB 列表确认设备，检查 /dev/cu.* 串口及数据线。", flush=True)
            print(f"  → 关闭其他串口程序，可在终端执行 lsof {device} 查看占用。", flush=True)
        elif os.name == "nt":
            print("  → 查设备: 设备管理器→端口(COM 和 LPT)，确认对应的 USB 串口驱动已装", flush=True)
            print("  → 查占用: 若 06 点动拍照仍在运行，先在其终端按 Ctrl+C 退出，再关闭串口监视器", flush=True)
        else:
            print("  → 查权限: groups 里要有 dialout", flush=True)
            print(f"  → 查占用: sudo fuser -v {device}", flush=True)
            print("  → 查设备: ls /dev/ttyACM*", flush=True)
        raise SystemExit(1)


def check_protocol_layer(device=DEVICE, baud=BAUD):
    """
    第 2 层：验证 pymycobot 能不能收到机械臂的应答。

    判断依据:
        get_angles() 返回 6 个数的列表 -> 通信正常
        get_angles() 返回 -1           -> Atom 没有应答

    参数:
        device / baud —— 同 check_serial_layer

    返回:
        读到的关节角度列表，或 None（通信失败）
    """
    mc = MyCobot280(device, baud)
    print(f"[协议层] 串口对象已打开: {mc._serial_port.is_open}", flush=True)

    try:
        angles = mc.get_angles()
        print(f"[协议层] get_angles 返回: {angles}", flush=True)
        if not (isinstance(angles, list) and len(angles) == 6
                and all(isinstance(v, (int, float)) for v in angles)):
            print("  → Atom 无应答，逐条排查：", flush=True)
            print("     1) 底座屏幕是否停在 Atom:ok", flush=True)
            print("     2) 原配电源适配器是否接上（只插 USB 不够）", flush=True)
            print("     3) USB 线是否为数据线、是否插在底座 Type-C 口", flush=True)
            return None
        try:
            print(
                f"[状态] 上电 {mc.is_power_on()}  暂停 {mc.is_paused()}  "
                f"运动 {mc.is_moving()}  错误码 {mc.get_error_information()}  "
                f"刷新模式 {mc.get_fresh_mode()}  六轴使能 {mc.is_all_servo_enable()}  "
                f"拖动 {mc.is_free_mode()}",
                flush=True,
            )
            print(f"[规划] 关节角 {mc.get_angles_plan()}  末端坐标 {mc.get_coords()}", flush=True)
        except Exception as exc:
            print(f"[提示] 读取扩展状态失败: {exc}", flush=True)
        return angles
    finally:
        mc.close()


def main():
    """
    诊断主流程：先过串口层，再过协议层。

    输出解读:
        卡在第 1 层 -> 权限 / 设备节点 / 占用问题
        第 1 层过、第 2 层返回 -1 -> 机械臂端（Atom）问题
        第 2 层返回六个数字 -> 通信链路完全正常
    """
    check_serial_layer()
    if check_protocol_layer() is None:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
