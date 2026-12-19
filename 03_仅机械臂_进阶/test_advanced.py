#!/usr/bin/env python3
"""
机械臂进阶：坐标平移 / 同步等待 / 运动模式
========================================================================
作用    : 四个演示，覆盖做实验最常用的三类接口
          Demo 1 —— 读末端坐标 [x,y,z,rx,ry,rz]
          Demo 2 —— 坐标平移：末端沿 Z 下降 30mm 后再回原位
          Demo 3 —— 同步接口：发完指令阻塞等到位（采集数据要用它保证时序）
          Demo 4 —— 运动模式：插补(0) 与 刷新(1) 的切换与差异
前置条件: 串口（Linux /dev/ttyACM0；Windows 设 MYCOBOT_PORT）、Atom:ok、桌面清场
运行    : python3 -u test_advanced.py
          Windows: $env:MYCOBOT_PORT="COM5"; python -u test_advanced.py
风险    : 会让机械臂实际动作；全程速度 20、位移 ≤30mm
          注意 Z 轴合法范围 -128 ~ 434，归零后 Z≈420，所以平移一律往下
========================================================================
"""
import os
import sys
from pathlib import Path

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import prepare_demo, send_checked, stop_robot, wait_arrival, validate_pose

from pymycobot import MyCobot280
import time

PORT = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200
SPEED = 20          # 实验阶段慢速，别超过 30


def log(msg):
    """
    统一输出并强制刷新。

    参数:
        msg —— 要打印的内容
    返回:
        无
    """
    print(msg, flush=True)


def check_link():
    """
    通信自检：4.0.8 没有 is_controller_connected，用 get_angles 判断。

    参数:
        无（使用全局 mc）
    返回:
        无
    异常:
        结果不是 6 个数的列表时触发 assert 失败并终止
    """
    angles = mc.get_angles()
    log(f"角度: {angles}")
    if not isinstance(angles, list) or len(angles) != 6:
        raise RuntimeError("通信失败，检查 Atom:ok / 电源 / 串口")


def go_home():
    """
    回零到 [0,0,0,0,0,0]。

    参数:
        无（使用全局 mc）
    返回:
        无
    注意:
        send_angles 是异步的，连续检查运动状态和关节角。
    """
    log("→ 归零")
    target = [0, 0, 0, 0, 0, 0]
    initial = send_checked(mc, "归零", target, mc.send_angles, target, SPEED)
    wait_arrival(mc, target, initial=initial)


def get_pose():
    """
    读取末端当前位姿。

    参数:
        无（使用全局 mc）
    返回:
        [x, y, z, rx, ry, rz]，单位 mm / 度
    """
    coords = mc.get_coords()
    log(f"坐标 [x,y,z,rx,ry,rz]: {coords}")
    return coords


def move_z(start_coords, delta):
    """
    沿 Z 轴平移，保持其余五维不变。

    参数:
        start_coords —— 起始坐标列表 [x, y, z, rx, ry, rz]
        delta        —— Z 轴增量，单位 mm；正数上升，负数下降
    返回:
        无
    说明:
        Z 合法范围 -128 ~ 434；归零后 Z≈420，离上限只剩 14mm，
        所以这里演示往下走（delta 取负）。
    """
    target = list(start_coords)
    target[2] = round(target[2] + delta, 2)
    log(f"移动 Z {delta:+.1f}mm → {target}")
    initial = send_checked(mc, f"Z {delta:+.1f}mm", target, mc.send_coords, target, SPEED, 1, coords=True)   # mode=1 走直线
    wait_arrival(mc, target, coords=True, initial=initial)
    log(f"到达: {mc.get_coords()}")


def demo1_read():
    """
    Demo 1：读取当前角度和末端坐标，认一下零位基准。

    参数:
        无
    返回:
        无
    """
    log("\n=== Demo 1: 读坐标 ===")
    log(f"角度: {mc.get_angles()}")
    get_pose()


def demo2_cartesian():
    """
    Demo 2：坐标平移 —— 末端 Z 下降 30mm 再回到原位。

    参数:
        无
    返回:
        无
    """
    log("\n=== Demo 2: 坐标平移 ===")
    start = validate_pose(mc.get_coords())
    move_z(start, -30)                 # 下降 30mm
    log("→ 末端将向上返回原来的观察高度。")
    initial = send_checked(mc, "返回观察高度", start, mc.send_coords, start, SPEED, 1, coords=True)
    wait_arrival(mc, start, coords=True, initial=initial)
    log(f"返回: {mc.get_coords()}")


def demo3_sync():
    """
    Demo 3：同步接口 —— 发完指令阻塞等到位再返回。

    参数:
        无
    返回:
        无
    用途:
        SDK 4.0.8 超时同样返回 1，需要再次核实到位。
    """
    log("\n=== Demo 3: 同步等待 ===")
    log("→ 第 2 关节转到 +20°，大臂应出现倾斜。")
    target = [0, 20, 0, 0, 0, 0]
    mc.sync_send_angles(target, SPEED, timeout=10)
    wait_arrival(mc, target)
    go_home()

    cur = validate_pose(mc.get_coords())
    target = list(cur)
    target[2] = round(target[2] - 20, 2)
    log("→ 末端直线下降 20 mm，肘部会弯曲。")
    mc.sync_send_coords(target, SPEED, 1, timeout=10)
    wait_arrival(mc, target, coords=True)
    go_home()


def demo4_modes():
    """
    Demo 4：运动模式切换。

    参数:
        无
    返回:
        无
    两种模式的区别:
        set_fresh_mode(0) 插补 —— 两点之间加密点位，能控制中间轨迹，
                                  画直线、测轨迹用这个
        set_fresh_mode(1) 刷新 —— 只执行最新指令，响应快、动作平滑，
                                  中间轨迹不可控，视觉跟踪常用
    """
    log("\n=== Demo 4: 运动模式 ===")
    log(f"当前模式: {mc.get_fresh_mode()} (0=插补, 1=刷新)")

    mc.set_fresh_mode(0)
    time.sleep(0.5)
    log(f"设为插补模式: {mc.get_fresh_mode()}")

    cur = validate_pose(mc.get_coords())
    target = list(cur)
    target[0] = round(target[0] + 20, 2)   # X +20mm
    log("→ 末端沿基座 X 正向平移 20 mm。")
    initial = send_checked(mc, "X +20mm", target, mc.send_coords, target, SPEED, 1, coords=True)
    wait_arrival(mc, target, coords=True, initial=initial)
    log(f"到达: {mc.get_coords()}")

    mc.set_fresh_mode(1)
    time.sleep(0.5)
    log(f"恢复刷新模式: {mc.get_fresh_mode()}")
    go_home()


def main():
    """
    主流程：自检 -> 归零 -> 依次跑四个 demo -> 收尾归零。

    参数:
        无
    返回:
        无
    说明:
        中断或出错时停止，不在异常状态下自动回零。
    """
    global mc
    mc = MyCobot280(PORT, BAUD)
    log("脚本启动")
    try:
        check_link()
        prepare_demo(mc)
        go_home()
        demo1_read()
        demo2_cartesian()
        demo3_sync()
        demo4_modes()
    except BaseException:
        stop_robot(mc)
        raise
    finally:
        mc.close()
    log("全部完成")


if __name__ == "__main__":
    main()
