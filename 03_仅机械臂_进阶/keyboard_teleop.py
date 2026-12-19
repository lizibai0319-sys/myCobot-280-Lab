#!/usr/bin/env python3
"""
键盘遥操作关节角（纯 Python，不走 ROS）
========================================================================
作用    : 用键盘单键微调 myCobot 280 M5 的 6 个关节角，直接下发到真机。
          不依赖 ROS，适合快速摆位、验证每个关节正负方向、试限位。
按键    : q / a   关节 1  增大 / 减小
          w / s   关节 2  增大 / 减小
          e / d   关节 3  增大 / 减小
          r / f   关节 4  增大 / 减小
          t / g   关节 5  增大 / 减小
          y / h   关节 6  增大 / 减小
          p       回读实际角度 + 错误码
          x       六轴慢速回 0 度
          ?       打印按键表
          Ctrl+C  退出（退出前自动 stop()）
前置条件: 串口未被其他程序占用（Linux 默认 /dev/ttyACM0，需 dialout 组；
          Windows 用环境变量 MYCOBOT_PORT=COM5）；底座屏幕 Atom:ok；机械臂周围清场
运行    : python3 -u keyboard_teleop.py
          python3 -u keyboard_teleop.py --step 1 --speed 20
          Windows PowerShell: $env:MYCOBOT_PORT="COM5"; python -u keyboard_teleop.py
风险    : 会让机械臂实际动作。第一次跑把 --step 调小、手放电源旁。
          角度会被夹在 JOINT_LIMITS 内，但姿态仍可能自碰，注意观察。
========================================================================
"""
import argparse
import os
from pathlib import Path
import sys
import time

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import check_servos, check_state, enable_serial_timeouts, stop_robot

WINDOWS = sys.platform.startswith("win")
if not WINDOWS:
    import select
    import termios
    import tty

from pymycobot import MyCobot280

PORT = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200

STEP_DEG = 2.0             # 每按一次键的角度增量（度）
SPEED = 30                 # 正常微调的下发速度 1~100
ZERO_SPEED = 20            # 回零速度，慢一点更安全
MIN_SEND_INTERVAL = 0.06   # 最小下发间隔（秒），按住键连发时保护串口
READ_INTERVAL = 1.0        # 回读实际角度的间隔（秒）
ERROR_INTERVAL = 3.0       # 读错误码的间隔（秒）

# 各轴行程不同。按 280 M5 实测限位内缩 3°，J6 保留原有上限。
JOINT_LIMITS = [(-165, 165), (-137, 137), (-147, 147),
                (-147, 147), (-152, 157), (-165, 165)]

# 按键 -> (关节下标, 方向)。下标 0~5 对应 J1~J6
KEY_TABLE = {
    "q": (0, +1), "a": (0, -1),
    "w": (1, +1), "s": (1, -1),
    "e": (2, +1), "d": (2, -1),
    "r": (3, +1), "f": (3, -1),
    "t": (4, +1), "g": (4, -1),
    "y": (5, +1), "h": (5, -1),
}

HELP_TEXT = """------------------------------------------------------------
 q/a=J1  w/s=J2  e/d=J3  r/f=J4  t/g=J5  y/h=J6   (+ / -)
 p=回读实际角度与错误码   x=慢速回零   ?=本帮助   Ctrl+C=退出
------------------------------------------------------------"""


def log(msg):
    """
    先清掉正在刷新的状态行，再输出一条完整日志。

    参数:
        msg —— 要打印的内容（可多行）
    返回:
        无
    """
    print("\r\x1b[K" + msg, flush=True)


def show_status(text):
    """
    原地覆盖刷新状态行（不换行），避免日志刷屏。

    参数:
        text —— 状态行文本
    返回:
        无
    """
    print("\r" + text + "\x1b[K", end="", flush=True)


def fmt_angles(angles):
    """
    把 6 个角度格式化成定宽文本，便于状态行覆盖刷新。

    参数:
        angles —— 长度为 6 的角度列表（度）
    返回:
        形如 '    0.0      0.0 ...' 的字符串
    """
    return "  ".join(f"{v:7.1f}" for v in angles)


class RawKeyboard:
    """
    实现"按一下立即响应、不用回车、不回显"的单键读取。

    用法:
        with RawKeyboard() as kb:
            key = kb.read(0.02)      # 没按键时返回 None

    说明:
        Linux/WSL 把终端切到 cbreak 模式（保留 ISIG，Ctrl+C 仍可中断），
        退出 with 时还原终端属性；Windows 用 msvcrt 直接读控制台按键，
        不需要终端属性切换。
    """

    def __init__(self, stream=sys.stdin):
        self.stream = stream
        self.fd = stream.fileno()
        self.saved = None

    def __enter__(self):
        if WINDOWS or hasattr(self.stream, "read_gui_key"):
            return self
        self.saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc, tb):
        if self.saved is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
        print(flush=True)
        return False

    def read(self, timeout=0.02):
        """
        非阻塞读一个字符。

        参数:
            timeout —— 最长等待秒数
        返回:
            单个字符；超时无输入返回 None
        说明:
            Windows 用 msvcrt.kbhit/getwch；Linux 用 os.read 直接读
            文件描述符，绕开 Python 文本缓冲（否则 select 看不到按键）。
        """
        if hasattr(self.stream, "read_gui_key"):
            return self.stream.read_gui_key(timeout) or None
        if WINDOWS:
            import msvcrt
            if not msvcrt.kbhit():
                time.sleep(min(timeout, 0.01))   # 让出 CPU，避免空转占满一个核
                return None
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):            # 方向键等功能键的两字节前缀
                msvcrt.getwch()
                return None
            return ch

        ready, _, _ = select.select([self.fd], [], [], timeout)
        if not ready:
            return None
        try:
            return os.read(self.fd, 1).decode("utf-8", errors="ignore")
        except OSError:
            return None


def read_angles(mc):
    """
    回读实际关节角。遥操作途中读失败不该中断控制，所以这里不抛异常。

    参数:
        mc —— MyCobot280 实例
    返回:
        6 个浮点数的列表；读失败返回 None
    """
    try:
        angles = mc.get_angles()
    except Exception:
        return None
    if isinstance(angles, list) and len(angles) == 6:
        return [float(v) for v in angles]
    return None


def connect_robot(port, baud):
    """
    打开串口并做一次通信自检（4.0.8 没有 is_controller_connected）。

    参数:
        port —— 串口设备节点，如 /dev/ttyACM0
        baud —— 波特率，M5 固定 115200
    返回:
        (mc, 当前角度列表)
    异常:
        RuntimeError —— get_angles 拿不到 6 个数，说明通信不通
    """
    mc = MyCobot280(port, baud)
    enable_serial_timeouts(mc)
    angles = read_angles(mc)
    if angles is None:
        mc.close()
        raise RuntimeError(
            f"通信失败：{port} 无有效应答。依次检查 "
            f"Atom:ok / 串口线是否插好 / 端口是否被其他程序占用 / Linux 用户是否在 dialout 组"
        )
    return mc, angles


def prepare_robot(mc):
    """
    先核实控制器未暂停且无错误码，再按需切到刷新模式（不盲目 stop/清错）。
    """
    if check_state(mc):
        raise RuntimeError("机械臂仍在运动，未启动点动")
    check_servos(mc)
    mode = mc.get_fresh_mode()
    if mode != 1:
        ack = mc.set_fresh_mode(1)
        if ack not in (1, None):
            raise RuntimeError(f"切换刷新模式失败，应答 {ack}")
        time.sleep(0.35)
        mode = mc.get_fresh_mode()
    if mode != 1 or check_state(mc):
        raise RuntimeError(f"无法确认刷新模式（当前 {mode}）或静止状态")


def send_target(mc, target, speed):
    """
    下发目标角。send_angles 是异步的，不等到位（遥控场景要的就是不等）。

    参数:
        mc     —— MyCobot280 实例
        target —— 长度为 6 的目标角度列表（度）
        speed  —— 速度 1~100
    返回:
        无
    """
    ack = mc.send_angles([round(v, 2) for v in target], speed)
    if ack != 1:
        log(f"[警告] 下发目标未获确认（应答 {ack}）：{target}")


def apply_key(key, target, step):
    """
    按键 -> 目标角增量 + 软限位夹紧（原地修改 target）。

    参数:
        key    —— 单个字符，须在 KEY_TABLE 中
        target —— 目标角列表，原地修改
        step   —— 增量（度）
    返回:
        (是否真的变了, 提示文字)
    """
    joint, sign = KEY_TABLE[key]
    before = target[joint]
    proposed = before + sign * step
    low, high = JOINT_LIMITS[joint]
    # 只修改被点动的轴；起点超出软限位时只允许逐步向内退。
    target[joint] = min(max(proposed, min(low, before)), max(high, before))
    hit = target[joint] != proposed

    after = target[joint]
    note = f"J{joint + 1} {before:+.1f} -> {after:+.1f}"
    if hit:
        note += f"（J{joint + 1} 已到软限位，按反方向键）"
    return abs(after - before) > 1e-6, note


def handle_key(mc, key, target, step, info):
    """
    处理一个按键。

    参数:
        mc     —— MyCobot280 实例（p 回读、x 回零要用）
        key    —— 单个字符
        target —— 目标角列表，原地修改
        step   —— 增量（度）
        info   —— 上一条提示，未命中按键时原样沿用
    返回:
        (是否需要下发, 新的提示文字)
    """
    if key == "?":
        log(HELP_TEXT)
        return False, info

    if key == "p":
        actual = read_angles(mc)
        error = mc.get_error_information()
        text = fmt_angles(actual) if actual else fmt_angles(target) + "（回读失败）"
        log(f"[回读] 实际角 {text}   错误码 {error}")
        return False, info

    if key == "x":
        log("[归零] 六轴将转回 0°，机械臂应恢复竖直。")
        target[:] = [0.0] * 6
        send_target(mc, target, ZERO_SPEED)
        return False, f"慢速回零中（速度 {ZERO_SPEED}），期间按其它键会以新目标为准"

    if key not in KEY_TABLE:
        return False, info

    changed, note = apply_key(key, target, step)
    return changed, note if changed else info


def run(mc, start_angles, step, speed):
    """
    主循环：读一个按键 -> 改目标角 -> 限速下发 -> 定期回读刷新状态行。

    参数:
        mc           —— MyCobot280 实例
        start_angles —— 启动时的实际角度，作为目标初值（避免一上来猛摆向零位）
        step         —— 每次按键增量（度）
        speed        —— 下发速度 1~100
    返回:
        无（Ctrl+C 抛出 KeyboardInterrupt，由 main 收尾）
    """
    target = list(start_angles)
    actual = list(start_angles)
    info = "就绪"
    dirty = False
    last_send = 0.0
    last_read = 0.0
    last_error = 0.0

    with RawKeyboard() as kb:
        while True:
            key = kb.read(timeout=0.02)
            now = time.time()

            if key:
                changed, info = handle_key(mc, key, target, step, info)
                dirty = False if key == "x" else dirty or changed

            # 限速下发：按住键连发时也不会把串口刷爆
            if dirty and now - last_send >= MIN_SEND_INTERVAL:
                send_target(mc, target, speed)
                last_send = now
                dirty = False
                show_status(f"[目标] {fmt_angles(target)}   {info}")

            # 定期回读真实角度，让状态行能看出跟随情况
            elif now - last_read >= READ_INTERVAL:
                got = read_angles(mc)
                if got:
                    actual = got
                last_read = now
                show_status(f"[目标] {fmt_angles(target)} | 实 {fmt_angles(actual)}")

            # 定期读错误码，非 0 才提示
            if now - last_error >= ERROR_INTERVAL:
                last_error = now
                error = mc.get_error_information()
                if error:
                    log(f"[错误码] {error}（非 0 表示有异常，按 p 详查，必要时断电）")


def parse_args():
    """
    解析命令行参数。

    返回:
        argparse.Namespace，含 port / baud / step / speed
    """
    parser = argparse.ArgumentParser(description="键盘遥操作 myCobot 280 关节角（纯 Python）")
    parser.add_argument("--port", default=PORT,
                        help=f"串口，默认 {PORT}；Windows 用 COM5 之类（或环境变量 MYCOBOT_PORT）")
    parser.add_argument("--baud", type=int, default=BAUD, help=f"波特率，默认 {BAUD}")
    parser.add_argument("--step", type=float, default=STEP_DEG, help=f"每次按键增量，默认 {STEP_DEG} 度")
    parser.add_argument("--speed", type=int, default=SPEED, help=f"下发速度 1~100，默认 {SPEED}")
    return parser.parse_args()


def main():
    """
    完整流程：校验终端 -> 连接 -> 清残留 -> 按键控制 -> 退出时停下并报状态。

    返回:
        无
    """
    if not sys.stdin.isatty():
        raise SystemExit("必须在真实终端里运行（要读单个按键，不能重定向输入）")

    args = parse_args()
    log("脚本开始：键盘遥操作关节角（Ctrl+C 退出，? 看按键表）")

    mc, angles = connect_robot(args.port, args.baud)
    try:
        prepare_robot(mc)

        log(f"[连接] {args.port} @ {args.baud}   初始角度 {fmt_angles(angles)}")
        log(f"[参数] 步长 {args.step}°   速度 {args.speed}   软限位 ±{JOINT_LIMITS[0][1]:.0f}°   刷新模式已开")
        log("关节:      J1       J2       J3       J4       J5       J6")
        log(HELP_TEXT)

        run(mc, angles, args.step, args.speed)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            stop_robot(mc)
        except Exception:
            pass
        final = read_angles(mc)
        log(f"[退出] 已停止   最终角度 {fmt_angles(final) if final else '回读失败'}")
        try:
            log(f"[退出] 错误码 {mc.get_error_information()}")
        except Exception:
            pass
        mc.close()


if __name__ == "__main__":
    main()
