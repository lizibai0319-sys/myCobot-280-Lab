#!/usr/bin/env python3
"""
课题 11（抓取金桔）：视觉对中后夹爪抓取金桔，统计抓取成功率
========================================================================
作用:
    相机把金桔对准画面中心后，按手眼标定把夹爪中心移到金桔正上方，
    竖直下降到抓取高度 -> 闭合夹爪 -> 抬高一段并保持几秒（看是否滑落）
    -> 成功则放回原处并张开，失败则记录失败类型。
    本脚本从 09_传得稳_偏移/offset_place.py 复用对中/夹爪/采集流程，
    目标物体换成金桔（RGB 阈值识别），并把夹爪判据改成自动识别开合方向。

前置条件:
    1) 机械臂上电、Atom:ok、串口没被别的程序占用；清场，手放电源旁
    2) 金桔放在观察位视野内任意位置即可（不必居中，光照稳定）；按 x 后程序自动移到画面正中央
    3) --grasp-z 是夹爪手指刚好夹住金桔时的末端 z（默认 111.7，沿用方块值）；
       金桔比如块矮，先手动降到手指夹住金桔中腰，读 get_coords 的 z 覆盖它
    4) 相机内参 + 手眼 T_ee_cam 来自本目录 calibration.json（与 08/09 相同）

运行:
    python3 -u grasp_kumquat.py probe                       # 只检测：对中、空夹值、像素方向
    python3 -u grasp_kumquat.py measure                     # 正式采集，写 data/grasp_kumquat.csv
    python3 -u grasp_kumquat.py measure --trials 8          # 只做 8 次抓取
    python3 -u grasp_kumquat.py measure --offsets 0,3,5 --trials 10   # 可选：偏移对比
    python3 -u grasp_kumquat.py manual                      # 手动点动定位，按 x 自动抓取（保持 5 秒）
    python3 -u grasp_kumquat.py analyze                     # 统计成功率 + 失败类型
    Windows 加 --port COM5；相机默认 --cam 0

交互:
    probe / measure 期间常驻 OpenCV 预览窗口（金桔框=蓝色、红点=中心、黄十字=画面中心）。
    启动后机械臂先到观察位，把金桔放到画面里任意位置（不必居中）：
    按 x（画面窗口直接按 x；终端输入 x 回车）→ 程序自动把金桔移到画面正中央，
    随后直接开始抓取，不用再按其他确认；按 回车 则沿用原流程（每档确认）；q 取消。
    按键只认当前有焦点的窗口；Ctrl+C 随时停止。
    manual 子命令不指定起始观察位置：启动后不移动机械臂，先像 06 jog_capture 一样用键盘
    点动关节（窗口按键 q/a J1、w/s J2、e/d J3、r/f J4、t/g J5、y/h J6，p 打印状态），
    把金桔调进视野后按 x 解除手动控制：程序直线回正姿态、抬到观察高度，以当时 XY 为基准
    自动对中并抓取，夹住抬高保持 --hold-time（默认 5 秒）后放回，记录 1 行 CSV 结束。

风险:
    机械臂会运动（观察位、水平对中、下降、抬起、放回）。首次运行先跑 probe；
    正式跑时把手放在电源旁，不要把手放在机械臂下方。
    若 --grasp-z 设得过低会顶桌/压坏金桔，先手动确认高度再改。

输出:
    data/grasp_kumquat.csv           原始数据（公共 8 列 + 扩展列）
    result/grasp_kumquat_summary.csv 成功率统计
    result/grasp_kumquat_report.txt  分析报告文本
========================================================================
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np
import cv2

import common

DEFAULT_OBJECT = "金桔"

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")
RESULT_DIR = os.path.join(HERE, "result")
DEFAULT_CSV = os.path.join(DATA_DIR, "grasp_kumquat.csv")

# ---------------- 默认位姿与参数 ----------------
DEFAULT_BASE_X = 220.0
DEFAULT_BASE_Y = 0.0
DEFAULT_RX = 180.0
DEFAULT_RY = 0.0
DEFAULT_RZ = 45.0
DEFAULT_OBS_Z = 190.0       # 观察位高度（末端 z）
DEFAULT_GRASP_Z = 111.7     # 夹爪夹住金桔时的末端 z（先沿用方块值，现场确认）
DEFAULT_LIFT_MM = 60.0      # 抬高多少毫米算“提起”
DEFAULT_HOLD_TIME = 2.0     # 提起后保持多少秒看滑落
DEFAULT_OFFSETS = "0"       # 默认只做 0 偏移（纯抓取）；可传 0,1,3,5
DEFAULT_TRIALS = 8          # 每个偏移做几次（主线 ≥8）
DEFAULT_BIAS_AXIS = "x"     # 偏移加在机械臂哪个水平方向：x 或 y
DEFAULT_PROBE_MM = 8.0      # 粗测“像素↔毫米”和方向时先走的小步长
DEFAULT_ALIGN_TOL = 3.0     # 对中容差（像素），3px≈1.1mm，兼顾机械臂重复精度
DEFAULT_MAX_STEP = 15.0     # 对中时单次最大修正毫米数
DEFAULT_ALIGN_ITERS = 15    # 对中最多迭代次数
DEFAULT_GRIP_SPEED = 35     # 夹爪开合速度 1~100
DEFAULT_CONTACT_MARGIN = 5  # 夹住时夹爪读数离“空夹全闭值”至少差这么多
DEFAULT_SLIP_DELTA = 10     # 保持期间夹爪读数往“全闭”方向变这么多算滑落
ALIGN_POS_TOL = 1.5         # 对中阶段单次移动的到位容差（mm），比普通的 5mm 严
CAP_FLUSH_SEC = 0.5

# ---------------- 手动点动（manual 子命令，键位同 06 jog_capture） ----------------
DEFAULT_JOG_STEP = 2.0      # 每按一次键的关节增量（度）
JOG_MIN_INTERVAL = 0.08     # 两次下发的最小间隔（秒）
JOINT_LIMITS = [(-165, 165), (-137, 137), (-147, 147),
                (-147, 147), (-152, 157), (-165, 165)]
JOG_KEY_TABLE = {
    "q": (0, +1), "a": (0, -1),   # J1
    "w": (1, +1), "s": (1, -1),   # J2
    "e": (2, +1), "d": (2, -1),   # J3
    "r": (3, +1), "f": (3, -1),   # J4
    "t": (4, +1), "g": (4, -1),   # J5
    "y": (5, +1), "h": (5, -1),   # J6
}
DEFAULT_MANUAL_HOLD = 5.0   # manual 模式默认夹住后保持多少秒

EXTRA_COLS = [
    "date", "bias_set_mm", "bias_axis",
    "center_x", "center_y", "cmd_x", "cmd_y",
    "grasp_x", "grasp_y", "grasp_z_cmd", "grasp_z_actual",
    "actual_bias_x", "actual_bias_y",
    "align_u", "align_v", "align_u_err", "align_v_err", "align_iter",
    "lift_mm", "lift_z_actual",
    "grip_open_value", "grip_empty_value", "grip_close_value",
    "grip_end_value", "grip_drift", "hold_time_s", "failure_mode",
]
FIELDS = common.COMMON_COLS + EXTRA_COLS

FAIL_MISS = "没碰到"
FAIL_SLIP = "滑落"
FAIL_OTHER = "其他"


# --------------------------------------------------------------------------
# 参数与工具
# --------------------------------------------------------------------------

def parse_float_list(text):
    """
    把 "0,1,3,5" 解析成浮点数列表（接受中文逗号）。

    参数:
        text —— 逗号分隔数字
    返回:
        浮点数列表
    异常:
        ValueError —— 没有数字
    """
    values = []
    for part in str(text).replace("，", ",").split(","):
        part = part.strip()
        if part:
            values.append(float(part))
    if not values:
        raise ValueError("列表不能为空")
    return values


def parse_str_list(text):
    """
    把 "金桔,海绵块" 解析成字符串列表。

    参数:
        text —— 逗号分隔名称
    返回:
        字符串列表
    异常:
        ValueError —— 为空
    """
    values = [p.strip() for p in str(text).replace("，", ",").split(",") if p.strip()]
    if not values:
        raise ValueError("列表不能为空")
    return values


def pose_at(x, y, z, args):
    """
    拼出 [x, y, z, rx, ry, rz] 目标坐标。

    参数:
        x, y, z —— 末端位置 (mm)
        args    —— 命令行参数（rx/ry/rz）
    返回:
        6 元素列表
    """
    return [float(x), float(y), float(z), float(args.rx), float(args.ry), float(args.rz)]


def observation_pose(args):
    """
    观察位坐标：[base_x, base_y, obs_z, rx, ry, rz]。

    参数:
        args —— 命令行参数
    返回:
        6 元素列表
    """
    return pose_at(args.base_x, args.base_y, args.obs_z, args)


def confirm(prompt):
    """
    等回车确认；输入 q 回车返回 False。非交互环境直接返回 True。

    参数:
        prompt —— 提示文字
    返回:
        True 继续 / False 跳过
    """
    if not sys.stdin.isatty():
        return True
    try:
        answer = input(prompt).strip().lower()
    except (EOFError, KeyboardInterrupt):
        return False
    return answer != "q"


# --------------------------------------------------------------------------
# 预览窗口（probe / measure 共用）
# --------------------------------------------------------------------------

class MeasureView:
    """
    probe / measure 的实时预览窗口：画面 + 金桔边框/中心点 + 状态文字。

    参数:
        title —— 窗口标题（只用 ASCII，cv2 不能显示中文）
    说明:
        无图形界面时创建失败，自动降级为无窗口（各方法变空操作）；
        窗口被 × 关掉后，下次 show 会自动重建。
    """

    def __init__(self, title="grasp_kumquat - kumquat"):
        self.title = title
        self.enabled = False
        self.last_key = ""       # 最近一次 wait_confirm 的按键："x" / "enter" / "q"
        try:
            cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self.title, common.CAM_W, common.CAM_H)
            self.enabled = True
        except cv2.error as exc:
            common.log("[提示] 无法打开预览窗口（%s），继续无窗口运行" % exc)

    def show(self, frame, det, status=""):
        """
        显示一帧（不改动传入的原图），叠加检测标记和状态文字，并泵一下窗口事件。

        参数:
            frame  —— BGR 原图，可为 None
            det    —— detect_kumquat 的返回值，可为 None
            status —— 状态文字（只用 ASCII）
        返回:
            窗口按键码（无按键为 255）；窗口不可用时为 255
        """
        if not self.enabled or frame is None:
            return 255
        img = frame.copy()
        common.draw_detection(img, det)
        if status:
            cv2.putText(img, status, (10, 78), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 255, 255), 2)
        try:
            cv2.imshow(self.title, img)
        except cv2.error:
            try:
                cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(self.title, common.CAM_W, common.CAM_H)
                cv2.imshow(self.title, img)
            except cv2.error:
                self.enabled = False
                common.log("[提示] 预览窗口已不可用，继续无窗口运行")
                return 255
        return cv2.waitKey(10) & 0xFF

    def pump(self, cap, status=""):
        """
        抓一帧、检测金桔并刷新窗口。

        参数:
            cap    —— 已打开相机
            status —— 状态文字（ASCII）
        返回:
            (det, key)：det 为检测结果或 None；key 为窗口按键码（无按键 255）
        """
        if not self.enabled:
            return None, 255
        try:
            # 丢弃缓冲里积压的旧帧，画面才跟得上实时（否则越看越延迟、像卡死）
            frame = common.grab_frame(cap, discard=1)
        except Exception:
            return None, (cv2.waitKey(10) & 0xFF)
        det = common.detect_kumquat(frame)
        return det, self.show(frame, det, status)

    def wait_confirm(self, cap, prompt, status="", accept_x=False):
        """
        边刷新实时画面边等确认（每个偏移档开始前用）。

        参数:
            cap      —— 已打开相机
            prompt   —— 终端提示文字（无窗口时回退给 confirm）
            status   —— 画面上的提示文字（ASCII）
            accept_x —— 是否把 x/X 也当作“继续”（结果记在 self.last_key，供调用方区分）
        返回:
            True 继续 / False 跳过
        说明:
            先打印一次 prompt，再边刷新画面边等确认。按键只对当前有焦点的窗口生效：
            画面窗口里按 回车/空格 开始、q 跳过；终端里按 回车 开始、输入 q 回车 跳过。
            非交互终端直接通过；Ctrl+C 照常抛给外层停止机械臂。
        """
        self.last_key = ""
        if not self.enabled:
            self.last_key = "enter"
            return confirm(prompt)
        if not sys.stdin.isatty():
            self.last_key = "enter"
            return True
        common.log(prompt)
        while True:
            if not self.enabled:
                self.last_key = "enter"
                return confirm(prompt)
            _, key = self.pump(cap, status)
            if key in (13, 10, 32):          # 回车 / 空格
                self.last_key = "enter"
                return True
            if accept_x and key in (ord("x"), ord("X")):
                self.last_key = "x"
                return True
            if key in (ord("q"), ord("Q")):
                self.last_key = "q"
                return False
            ch = _poll_stdin()
            if ch is not None:
                c = ch.strip().lower()
                if accept_x and c == "x":
                    self.last_key = "x"
                    return True
                self.last_key = "q" if c == "q" else "enter"
                return c != "q"

    def preview(self, cap, status=""):
        """
        持续显示实时画面，直到按 回车/空格/q/ESC（窗口）或终端回车 退出（probe 用）。

        参数:
            cap    —— 已打开相机
            status —— 状态文字（ASCII）
        返回:
            无
        """
        if not self.enabled:
            return
        while True:
            _, key = self.pump(cap, status)
            if key in (13, 10, 27, 32, ord("q"), ord("Q")):
                return
            if _poll_stdin() is not None:
                return

    def close(self):
        """
        关闭预览窗口并释放；无窗口或失败时静默忽略。

        返回:
            无
        """
        if not self.enabled:
            return
        try:
            cv2.destroyWindow(self.title)
            cv2.waitKey(1)
        except Exception:
            pass
        self.enabled = False


# Linux 终端按行输入时的字符缓冲：逐字节读，遇到换行才返回整行。
# 不能用 sys.stdin.readline()——select 说可读但一行还没输完时，readline 会阻塞等回车，
# 整个预览循环会停住，窗口看起来就是“卡死”。
_STDIN_BUF = ""


def _poll_stdin():
    """
    非阻塞查看终端是否有输入（配合窗口刷新，避免 input() 卡住画面）。

    返回:
        Linux: 输入完整一行（含换行）时返回该行，否则返回 None；
        Windows: 有按键时返回单字符（回车统一成 "\\n"），否则返回 None
    说明:
        只做非阻塞轮询，绝不能阻塞窗口刷新循环。
    """
    global _STDIN_BUF
    if hasattr(sys.stdin, "read_gui_key"):
        return None  # GUI 按键由预览窗口读取，避免抢读停止请求
    if os.name == "nt":
        try:
            import msvcrt
            if msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):    # 方向键/功能键的前导字符，吞掉扩展码
                    msvcrt.getwch()
                    return None
                return "\n" if ch in ("\r", "\n") else ch
        except Exception:
            return None
        return None
    try:
        import select
        ready, _, _ = select.select([sys.stdin], [], [], 0)
        if not ready:
            return None
        data = os.read(sys.stdin.fileno(), 1)
    except Exception:
        return None
    if not data:
        return None
    ch = data.decode("utf-8", "ignore")
    if ch in ("\r", "\n"):
        line = _STDIN_BUF + "\n"
        _STDIN_BUF = ""
        return line
    _STDIN_BUF += ch
    return None


# --------------------------------------------------------------------------
# 手动点动（manual 子命令）：键盘调关节，按 x 交回自动抓取
# --------------------------------------------------------------------------

def read_angles(mc):
    """
    回读 6 个关节角（度）；读不到返回 None。

    参数:
        mc —— MyCobot280
    返回:
        6 个 float 的列表 或 None
    """
    try:
        angles = mc.get_angles()
    except Exception:
        return None
    if isinstance(angles, list) and len(angles) == 6:
        try:
            return [float(v) for v in angles]
        except (TypeError, ValueError):
            return None
    return None


class ManualJogger:
    """
    手动点动控制器：按一次键给目标关节角加/减 jog_step，并限速下发。

    用法:
        jogger = ManualJogger(mc, angles, step, speed)
        jogger.jog("q")      # 改写目标角（标记待发）
        jogger.flush()       # 到最小间隔才真正 send_angles
    """

    def __init__(self, mc, start_angles, step, speed,
                 limits=JOINT_LIMITS, min_interval=JOG_MIN_INTERVAL):
        """
        参数:
            mc           —— MyCobot280 实例
            start_angles —— 启动时的实际关节角（度），作为目标初值
            step         —— 每按键一次的关节增量（度）
            speed        —— 下发速度 1~100
            limits       —— 6 个关节的 (下限, 上限)（度）
            min_interval —— 两次下发的最小间隔（秒）
        """
        self.mc = mc
        self.target = list(start_angles)
        self.step = float(step)
        self.speed = int(speed)
        self.limits = limits
        self.min_interval = float(min_interval)
        self._pending = False
        self._last_send = 0.0

    def jog(self, key):
        """
        按键 -> 目标关节角增量（带 分轴软限位）。

        参数:
            key —— 单个小写字符（JOG_KEY_TABLE 中之一）
        返回:
            True 表示识别了该键
        """
        if key not in JOG_KEY_TABLE:
            return False
        joint, sign = JOG_KEY_TABLE[key]
        low, high = self.limits[joint]
        before = self.target[joint]
        after = min(max(before + sign * self.step, min(low, before)), max(high, before))
        self.target[joint] = after
        if abs(after - before) > 1e-6:
            self._pending = True
        return True

    def flush(self, force=False):
        """
        限速下发目标关节角；发送前后清错误码/读错误码（非 0 才打印，避免刷屏）。

        参数:
            force —— True 忽略最小间隔立刻发（按 x 交回控制前用）
        返回:
            True 表示本次真的发了
        """
        if not self._pending:
            return False
        now = time.time()
        if not force and now - self._last_send < self.min_interval:
            return False
        try:
            self.mc.clear_error_information()
            self.mc.send_angles([round(v, 2) for v in self.target], self.speed)
        except Exception as exc:
            self._pending = False
            common.log("[警告] 点动下发失败：%s" % exc)
            return False
        self._last_send = now
        self._pending = False
        try:
            err = self.mc.get_error_information()
            if err:
                common.log("[点动] 机械臂错误码：%s" % err)
        except Exception:
            pass
        return True


def wait_still_ui(mc, cap, win, timeout=8.0, status="settling..."):
    """
    等待机械臂停稳，期间持续刷新预览窗口（避免窗口几秒不刷新）。

    参数:
        mc      —— MyCobot280
        cap     —— 相机
        win     —— MeasureView 或 None
        timeout —— 最长等待（秒）
        status  —— 画面状态文字
    返回:
        True 已停稳 / False 超时
    """
    end = time.time() + float(timeout)
    while time.time() < end:
        try:
            moving = mc.is_moving()
        except Exception:
            moving = 0
        if moving in (0, -1):
            return True
        if win is not None:
            win.pump(cap, status)
        time.sleep(0.03)
    return False


def manual_jog_until_x(mc, cap, win, args, jogger):
    """
    手动点动等待：实时画面 + 关节按键控制；按 x 返回交给自动抓取。

    参数:
        mc     —— MyCobot280
        cap    —— 相机
        win    —— MeasureView（必须可用）
        args   —— 命令行参数
        jogger —— ManualJogger（已用当前关节角初始化）
    返回:
        True 按了 x（解除手动控制）；Ctrl+C 直接向上抛
    说明:
        窗口按键：q/a J1、w/s J2、e/d J3、r/f J4、t/g J5、y/h J6（同 06 jog_capture）；
        x = 解除手动控制；p = 打印位姿/关节角/错误码；? = 打印按键表。
        窗口要有焦点才收到按键；终端里输入 x 回车同样有效。
        金桔在不在画面里只作状态提示，不强制在中央，不必居中。
    """
    common.log("[手动] 按键：q/a J1  w/s J2  e/d J3  r/f J4  t/g J5  y/h J6"
               "    x = 解除手动并自动抓取（保持 %.1f s）  p = 打印状态" % args.hold_time)
    common.log("[手动] 先点一下图像窗口让它有焦点；金桔在视野内即可（不必居中），按 x 交回自动控制")
    while True:
        try:
            frame = common.grab_frame(cap, discard=1)
        except RuntimeError as exc:
            common.log("[警告] %s" % exc)
            time.sleep(0.05)
            continue
        det = common.detect_kumquat(frame)
        status = ("MANUAL q/a J1 w/s J2 e/d J3 r/f J4 t/g J5 y/h J6  [x] auto  "
                  + ("kumquat OK" if det is not None else "no kumquat"))
        key = win.show(frame, det, status)
        if key != 255:
            char = chr(key).lower() if 32 <= key < 127 else ""
            if char == "x":
                return True
            if char == "p":
                try:
                    cur = common.read_coords(mc)
                except Exception as exc:
                    cur = "读不到(%s)" % exc
                try:
                    err = mc.get_error_information()
                except Exception:
                    err = "?"
                common.log("[手动] 坐标 %s  目标角度 %s  错误码 %s"
                           % (cur, [round(v, 1) for v in jogger.target], err))
            elif char == "?":
                common.log("[手动] q/a J1  w/s J2  e/d J3  r/f J4  t/g J5  y/h J6；"
                           "x = 解除手动并自动抓取")
            else:
                jogger.jog(char)
        line = _poll_stdin()
        if line is not None and line.strip().lower() == "x":
            return True
        jogger.flush()


def capture_kumquat(cap, settle=0.12, tries=5, stable_px=3.0):
    """
    抓一帧新鲜稳定的画面并检测金桔。

    参数:
        cap       —— 已打开的相机
        settle    —— 两次取图间隔（秒）
        tries     —— 最多尝试次数
        stable_px —— 连续两帧中心差 ≤ 该值（像素）才认为稳定
    返回:
        (frame, det)；det 为 None 表示没检测到
    """
    common.flush_camera(cap, CAP_FLUSH_SEC)
    frame = None
    det = None
    prev = None
    have_prev = False
    for _ in range(max(1, int(tries))):
        time.sleep(settle)
        frame = common.grab_frame(cap, discard=0)
        det = common.detect_kumquat(frame)
        if have_prev:
            if prev is None and det is None:
                break
            if prev is not None and det is not None:
                if (abs(det["u"] - prev["u"]) <= stable_px
                        and abs(det["v"] - prev["v"]) <= stable_px):
                    break
        prev = det
        have_prev = True
    return frame, det


def move_to(mc, target, args, label, mode=1, tries=2, fallback=True,
            pos_tol=5.0, ang_tol=3.0):
    """
    移动到目标，失败重试；仍失败时可用关节运动兜底一次。

    参数:
        mc       —— MyCobot280
        target   —— [x, y, z, rx, ry, rz]
        args     —— 命令行参数（speed/settle/move_timeout）
        label    —— 日志前缀
        mode     —— 1 直线 / 0 关节
        tries    —— 尝试次数
        fallback —— 直线失败后是否允许关节运动兜底（竖直下降/抬起时关掉，防走弧线）
        pos_tol  —— 到位位置容差（mm），默认 5mm；对中移动传 1.5mm
        ang_tol  —— 到位姿态容差（度）
    返回:
        (是否到位 bool, 实际坐标 或 None)
    """
    actual = None
    for attempt in range(1, max(1, int(tries)) + 1):
        try:
            ok = common.move_coords(mc, target, args.speed, mode, args.move_timeout,
                                    pos_tol=pos_tol, ang_tol=ang_tol)
        except Exception as exc:
            common.log("[%s] 移动异常：%s" % (label, exc))
            ok = 0
        time.sleep(args.settle)
        try:
            actual = common.read_coords(mc)
        except Exception:
            actual = None
        if ok and actual is not None:
            pos_err, ang_err = common.pose_error(actual, target)
            if pos_err <= pos_tol and ang_err <= ang_tol:
                return True, actual
        if attempt < tries:
            common.log("[%s] 第 %d 次未到位，重试…" % (label, attempt))
    if not fallback:
        return False, actual
    # 兜底：关节运动
    try:
        common.move_coords(mc, target, args.speed, 0, max(args.move_timeout, 10.0),
                           pos_tol=pos_tol, ang_tol=ang_tol)
        time.sleep(args.settle)
        actual = common.read_coords(mc)
        pos_err, ang_err = common.pose_error(actual, target)
        if pos_err <= pos_tol and ang_err <= ang_tol:
            return True, actual
        return False, actual
    except Exception:
        return False, None


# --------------------------------------------------------------------------
# 夹爪与几何
# --------------------------------------------------------------------------

def rpy_matrix(rx, ry, rz):
    """
    欧拉角（度，Rz·Ry·Rx 顺序）转 3x3 旋转矩阵，与 myCobot 坐标姿态约定一致。

    参数:
        rx, ry, rz —— 姿态角（度）
    返回:
        3x3 numpy 矩阵
    """
    a, b, c = math.radians(rx), math.radians(ry), math.radians(rz)
    ca, sa = math.cos(a), math.sin(a)
    cb, sb = math.cos(b), math.sin(b)
    cc, sc = math.cos(c), math.sin(c)
    rx_m = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]], dtype=float)
    ry_m = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]], dtype=float)
    rz_m = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]], dtype=float)
    return rz_m @ ry_m @ rx_m


def tcp_offset_xy(cfg, args):
    """
    相机在末端坐标系里的平移，换算到基座 XY：相机对着物体时，夹爪中心要补多少。

    参数:
        cfg  —— load_calibration() 结果
        args —— 命令行参数（rx/ry/rz）
    返回:
        (dx_mm, dy_mm)
    说明:
        T_ee_cam 的平移 t 是相机原点在末端坐标系里的位置（mm）；
        p_ee = T_ee_cam @ p_cam。相机在物体正上方时，物体 XY = 末端 XY + R @ t，
        所以要让夹爪（末端原点）对到物体，末端要走到 +R@t 的位置。
    """
    he = cfg.get("handeye") or {}
    T = he.get("T_ee_cam")
    if T is None:
        return 0.0, 0.0
    t = [float(T[0][3]), float(T[1][3]), float(T[2][3])]
    R = rpy_matrix(args.rx, args.ry, args.rz)
    v = R @ np.array(t, dtype=float)
    return float(v[0]), float(v[1])


def read_gripper(mc):
    """
    读夹爪开口值；读不到返回 None。

    参数:
        mc —— MyCobot280
    返回:
        float 或 None
    说明:
        本机夹爪读数范围约 0~100；这台夹爪是“越闭合读数越小”
        （空夹全闭≈2，张开≈100），具体方向由 calibrate_gripper() 实测判定。
    """
    try:
        v = mc.get_gripper_value()
    except Exception:
        return None
    try:
        v = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v) or v < -0.5 or v > 105:
        return None
    return v


def gripper_set(mc, flag, speed, wait=1.1):
    """
    张开（flag=0）或闭合（flag=1）夹爪，并等待动作完成。

    参数:
        mc    —— MyCobot280
        flag  —— 0 张开 / 1 闭合
        speed —— 夹爪速度 1~100
        wait  —— 动作后等待秒数
    返回:
        无
    """
    try:
        mc.set_gripper_state(int(flag), int(speed))
    except Exception as exc:
        common.log("[警告] 夹爪指令失败：%s" % exc)
    time.sleep(max(0.8, float(wait)))


def calibrate_gripper(mc, args):
    """
    实测夹爪张开值、空夹全闭值，并自动判定“越闭合读数变大还是变小”。

    参数:
        mc   —— MyCobot280
        args —— 命令行参数（grip_speed）
    返回:
        dict {"open": 张开读数, "close": 空夹全闭读数, "decreasing": bool}
        或 None（读不到夹爪数值）
    说明:
        本机实测空夹全闭≈2、张开≈100，所以 decreasing=True：
        夹住物体时夹爪停在半路，读数比空夹全闭值明显大；
        滑落时夹爪继续闭合，读数会向空夹全闭值回落。
    """
    gripper_set(mc, 0, args.grip_speed)
    v_open = read_gripper(mc)
    gripper_set(mc, 1, args.grip_speed)
    v_close = read_gripper(mc)
    gripper_set(mc, 0, args.grip_speed)
    if v_open is None or v_close is None:
        common.log("[夹爪] 读不到夹爪数值（get_gripper_value 无返回），"
                   "将无法自动判断夹到/没碰到，只能靠最终重物判断")
        return None
    decreasing = v_close < v_open
    common.log("[夹爪] 张开=%.0f，空夹全闭=%.0f → 闭合时读数%s（夹住物体时读数应%s空夹全闭值）"
               % (v_open, v_close, "变小" if decreasing else "变大",
                  "大于" if decreasing else "小于"))
    return {"open": v_open, "close": v_close, "decreasing": decreasing}


def calibrate_view(mc, cap, args, cfg, win=None):
    """
    在观察位粗测：像素↔毫米比例，以及 X/Y 移动对应图像方向的正负号。

    参数:
        mc   —— MyCobot280
        cap  —— 相机
        args —— 命令行参数
        cfg  —— 标定数据（取主点）
        win  —— MeasureView 或 None（有则同步刷新预览窗口）
    说明:
        图像坐标：u 横向/列索引（向右为正），v 纵向/行索引（向下为正）；
        相机光学系：Xc 沿 u 向右、Yc 沿 v 向下、Zc 沿光轴向前。
        本机默认姿态 rx/ry/rz=180/0/45 下光轴朝下，基座 +X ↔ 图像 v、+Y ↔ 图像 u；
        因此 kx 是“基座 X 方向 mm/px”（由图像 v 的变化 dv 测得），
        ky 是“基座 Y 方向 mm/px”（由图像 u 的变化 du 测得）；
        sx/sy 是这两个基座方向的正负号（±1），不是图像 x/y 的符号。
    返回:
        dict: kx, ky (mm/px), sx, sy (±1，基座正方向移动时对应像素往正方向走), u0, v0
    异常:
        RuntimeError —— 观察位看不到金桔 / 像素变化太小
    """
    base = observation_pose(args)
    ok, c0 = move_to(mc, base, args, "观察位", mode=0)
    if not ok or c0 is None:
        raise RuntimeError("机械臂无法到达观察位，检查 --obs-z/--base-x/--base-y/--rx/--ry/--rz")
    frame0, det0 = capture_kumquat(cap)
    if win is not None:
        win.show(frame0, det0, "calib: base")
    if det0 is None:
        raise RuntimeError("观察位看不到金桔：把金桔放到基准位附近画面中央，检查光照/--base-x/--base-y")
    u0, v0 = det0["u"], det0["v"]
    common.log("[粗测] 观察位看到金桔 u=%.1f v=%.1f area=%.0f" % (u0, v0, det0["area"]))

    probe = float(args.probe_mm)
    # +X
    tgt = pose_at(c0[0] + probe, c0[1], c0[2], args)
    ok, _ = move_to(mc, tgt, args, "粗测+X", mode=1)
    frame_x, detx = capture_kumquat(cap) if ok else (None, None)
    move_to(mc, pose_at(c0[0], c0[1], c0[2], args), args, "回位", mode=1)
    if win is not None and ok:
        win.show(frame_x, detx, "calib: +X %.1fmm" % probe)
    if detx is None:
        raise RuntimeError("+X 走 %.1f mm 后看不到金桔（太靠边或移动方向异常）；先把金桔放画面中央" % probe)
    dv = detx["v"] - v0
    if abs(dv) < 3.0:
        raise RuntimeError("+X 走 %.1f mm 后图像 v 只变了 %.1f px，检查相机/金桔" % (probe, dv))
    kx = probe / abs(dv)
    sx = 1.0 if dv > 0 else -1.0

    # +Y
    tgt = pose_at(c0[0], c0[1] + probe, c0[2], args)
    ok, _ = move_to(mc, tgt, args, "粗测+Y", mode=1)
    frame_y, dety = capture_kumquat(cap) if ok else (None, None)
    move_to(mc, pose_at(c0[0], c0[1], c0[2], args), args, "回位", mode=1)
    if win is not None and ok:
        win.show(frame_y, dety, "calib: +Y %.1fmm" % probe)
    if dety is None:
        raise RuntimeError("+Y 走 %.1f mm 后看不到金桔；先把金桔放画面中央" % probe)
    du = dety["u"] - u0
    if abs(du) < 3.0:
        raise RuntimeError("+Y 走 %.1f mm 后图像 u 只变了 %.1f px，检查相机/金桔" % (probe, du))
    ky = probe / abs(du)
    sy = 1.0 if du > 0 else -1.0

    common.log("[粗测] kx=%.3f mm/px (基座X方向，由图像v测得；X+ -> v%s)  "
               "ky=%.3f mm/px (基座Y方向，由图像u测得；Y+ -> u%s)"
               % (kx, "+" if sx > 0 else "-", ky, "+" if sy > 0 else "-"))
    ratio = max(kx, ky) / max(min(kx, ky), 1e-6)
    if ratio > 1.5:
        common.log("[警告] kx 与 ky 相差 %.2f 倍（正常应接近相等）；步长请加大：--probe-mm 20"
                   % ratio)
    return {"kx": kx, "ky": ky, "sx": sx, "sy": sy, "u0": u0, "v0": v0}


def align_over_object(mc, cap, args, scale, cfg, label="对中", win=None):
    """
    在观察高度移动 XY，让金桔中心落到主点（光轴正下方）。

    参数:
        mc    —— MyCobot280
        cap   —— 相机
        args  —— 命令行参数（align_tol/max_step/align_iters/align_gain）
        scale —— calibrate_view() 返回值（像素↔毫米、方向符号）
        cfg   —— 标定数据（主点 cx/cy）
        label —— 日志前缀
        win   —— MeasureView 或 None（有则同步刷新预览窗口）
    返回:
        dict: ok, u, v, u_err, v_err, pose（对齐后的末端坐标）, iter；失败返回 None
    说明:
        对中移动用较严的到位容差（1.5mm），避免“机械臂没走但被判到位”导致原地打转；
        若某步移动后没完全到位但位置已更新，则用读回的实际坐标继续下一步。
        图像坐标 u 横向/列、v 纵向/行；du=u-cx 是横向误差，dv=v-cy 是纵向误差；
        本机安装下基座 X ↔ 图像 v、基座 Y ↔ 图像 u，所以 dx 用 dv 算、dy 用 du 算。
    """
    cam = cfg["camera"]
    tu, tv = float(cam["cx"]), float(cam["cy"])
    tol = float(args.align_tol)
    pose = common.read_coords(mc)
    last = None
    for it in range(1, int(args.align_iters) + 1):
        frame, det = capture_kumquat(cap)
        if win is not None:
            if det is None:
                win.show(frame, None, "align: no kumquat")
            else:
                win.show(frame, det, "align err u=%+.1f v=%+.1f px"
                         % (det["u"] - tu, det["v"] - tv))
        if det is None:
            common.log("[%s] 第 %d 次：看不到金桔" % (label, it))
            return None
        du = det["u"] - tu
        dv = det["v"] - tv
        last = (det["u"], det["v"], du, dv)
        if abs(du) <= tol and abs(dv) <= tol:
            common.log("[%s] 对准：u=%.1f v=%.1f，误差 (%.2f, %.2f) px，用了 %d 次"
                       % (label, det["u"], det["v"], du, dv, it))
            return {"ok": True, "u": det["u"], "v": det["v"],
                    "u_err": du, "v_err": dv, "pose": pose, "iter": it}
        # 负反馈：图像偏大就把相机往对应方向挪
        dx = -dv * scale["kx"] * scale["sx"] * float(args.align_gain)
        dy = -du * scale["ky"] * scale["sy"] * float(args.align_gain)
        lim = float(args.max_step)
        dx = max(-lim, min(lim, dx))
        dy = max(-lim, min(lim, dy))
        tgt = pose_at(pose[0] + dx, pose[1] + dy, pose[2], args)
        ok, actual = move_to(mc, tgt, args, label, mode=1, tries=2,
                             fallback=True, pos_tol=ALIGN_POS_TOL)
        if actual is None:
            common.log("[%s] 对中移动失败（读不到坐标）" % label)
            return None
        if not ok:
            common.log("[%s] 这一步未完全到位，用实际坐标继续" % label)
        pose = actual
        time.sleep(0.15)
    if last is not None and abs(last[2]) <= tol * 2 and abs(last[3]) <= tol * 2:
        common.log("[%s] 接近对准（误差 (%.2f, %.2f) px），按收敛处理"
                   % (label, last[2], last[3]))
        return {"ok": True, "u": last[0], "v": last[1],
                "u_err": last[2], "v_err": last[3], "pose": pose, "iter": int(args.align_iters)}
    common.log("[%s] 未收敛：最后误差 (%s)" % (label, last))
    return None


# --------------------------------------------------------------------------
# 单次抓取试验
# --------------------------------------------------------------------------

def contact_judge(g_close, grip, margin):
    """
    判断闭合夹爪后是否夹到了物体。

    参数:
        g_close —— 闭合后读到的夹爪值（可为 None）
        grip    —— calibrate_gripper() 结果（可为 None）
        margin  —— 夹住时读数与空夹全闭值至少要差的量
    返回:
        (是否夹到 bool, 说明文字)
    说明:
        夹住物体时夹爪被挡住停在半路：
        闭合读数变小型 → 读数 > 空夹全闭值 + margin 算夹到；
        闭合读数变大型 → 读数 < 空夹全闭值 - margin 算夹到。
    """
    if g_close is None or grip is None:
        return True, "夹爪数值读不到，未判没碰到"
    gap = (g_close - grip["close"]) if grip["decreasing"] else (grip["close"] - g_close)
    hit = gap >= float(margin)
    return hit, "闭合值 %.0f（空夹全闭 %.0f，差 %+.0f）" % (g_close, grip["close"], gap)


def slip_judge(g_close, g_vals, grip, slip_delta):
    """
    根据保持期间夹爪读数变化判断是否滑落。

    参数:
        g_close    —— 刚闭合时的读数（可为 None）
        g_vals     —— 保持期间读到的读数列表
        grip       —— calibrate_gripper() 结果（可为 None）
        slip_delta —— 读数往全闭方向变超过该值算滑落
    返回:
        (滑落 bool, drift float 或 None)
    说明:
        滑落时物体离开手指，夹爪继续合拢：闭合读数变小型读数下降，
        闭合读数变大型读数上升；drift 统一取“往全闭方向的偏移量”。
    """
    if g_close is None or not g_vals or grip is None:
        return False, None
    if grip["decreasing"]:
        drift = g_close - min(g_vals)
    else:
        drift = max(g_vals) - g_close
    return drift > float(slip_delta), drift


def run_one_trial(mc, cap, args, scale, cfg, grip, object_name, offset_mm, trial_id, win=None):
    """
    做一次完整抓取试验，返回一行 CSV 字典。

    参数:
        mc          —— MyCobot280
        cap         —— 相机
        args        —— 命令行参数
        scale       —— calibrate_view() 结果（像素↔毫米、方向符号）
        cfg         —— 标定数据
        grip        —— calibrate_gripper() 结果（可为 None）
        object_name —— 物体名（写入 object_type）
        offset_mm   —— 设定偏移（mm），默认 0
        trial_id    —— 试验编号
        win         —— MeasureView 或 None（有则在各步骤刷新预览窗口）
    返回:
        row 字典（FIELDS 各列），并已回到观察位
    说明:
        失败也返回行（success=0，failure_mode 写原因），不丢数据。
    """
    row = {k: "" for k in FIELDS}
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    row.update({
        "trial_id": trial_id, "student_id": "", "object_type": object_name,
        "height_z": common.fmt_num(args.grasp_z, 1), "bias_or_gain_setting": common.fmt_num(offset_mm, 1),
        "success": 0, "damage": 0, "notes": "", "date": now,
        "bias_set_mm": common.fmt_num(offset_mm, 1), "bias_axis": args.bias_axis,
        "grasp_z_cmd": common.fmt_num(args.grasp_z, 1), "lift_mm": common.fmt_num(args.lift_mm, 1),
        "hold_time_s": common.fmt_num(args.hold_time, 1),
    })
    if grip is not None:
        row["grip_open_value"] = common.fmt_num(grip["open"], 0)
        row["grip_empty_value"] = common.fmt_num(grip["close"], 0)
    obs = observation_pose(args)

    def back_to_obs():
        """先竖直抬到观察高度，再回到观察位；失败也尽量回观察位。"""
        try:
            cur = common.read_coords(mc)
            up = pose_at(cur[0], cur[1], args.obs_z, args)
            if move_to(mc, up, args, "收尾抬升", mode=1, tries=1, fallback=False)[0]:
                move_to(mc, obs, args, "回观察位", mode=1, tries=1)[0]
                return
        except Exception:
            pass
        try:
            move_to(mc, obs, args, "回观察位", mode=0)
        except Exception:
            pass

    def finish(failure_mode="", notes=""):
        """收尾：写失败类型/备注，先张开夹爪再尽力回到观察位。"""
        if failure_mode:
            row["failure_mode"] = failure_mode
        if notes:
            row["notes"] = notes
        try:
            gripper_set(mc, 0, args.grip_speed)
        except Exception:
            pass
        back_to_obs()
        if win is not None:
            win.pump(cap, "trial %d  done  success=0" % trial_id)
        return row

    # 0) 确保在观察位
    ok, _ = move_to(mc, obs, args, "观察位", mode=0)
    if not ok:
        return finish(FAIL_OTHER, "观察位移动失败")

    # 1) 视觉对中
    ali = align_over_object(mc, cap, args, scale, cfg,
                            label="trial %d 对中" % trial_id, win=win)
    if ali is None:
        return finish(FAIL_OTHER, "视觉对中失败")
    row["align_u"] = common.fmt_num(ali["u"], 1)
    row["align_v"] = common.fmt_num(ali["v"], 1)
    row["align_u_err"] = common.fmt_num(ali["u_err"], 2)
    row["align_v_err"] = common.fmt_num(ali["v_err"], 2)
    row["align_iter"] = ali["iter"]
    align_pose = ali["pose"]

    # 2) 由“相机对物体”换算到“夹爪中心对物体”，再加设定偏移（默认 0）
    off_x, off_y = tcp_offset_xy(cfg, args)
    center_x = align_pose[0] + off_x
    center_y = align_pose[1] + off_y
    bias = float(offset_mm)
    if args.bias_axis == "x":
        cmd_x, cmd_y = center_x + bias, center_y
    else:
        cmd_x, cmd_y = center_x, center_y + bias
    row["center_x"] = common.fmt_num(center_x, 2)
    row["center_y"] = common.fmt_num(center_y, 2)
    row["cmd_x"] = common.fmt_num(cmd_x, 2)
    row["cmd_y"] = common.fmt_num(cmd_y, 2)

    # 3) 在观察高度移到夹爪中心 + 偏移处，再竖直下降到抓取高度
    high = pose_at(cmd_x, cmd_y, args.obs_z, args)
    if not move_to(mc, high, args, "trial %d 移上方" % trial_id, mode=1)[0]:
        return finish(FAIL_OTHER, "移到抓取点上方失败")
    grasp = pose_at(cmd_x, cmd_y, args.grasp_z, args)
    if not move_to(mc, grasp, args, "trial %d 下降" % trial_id, mode=1, fallback=False)[0]:
        return finish(FAIL_OTHER, "下降到抓取高度失败")
    try:
        g_actual = common.read_coords(mc)
    except Exception:
        g_actual = None
    if g_actual is not None:
        row["grasp_x"] = common.fmt_num(g_actual[0], 2)
        row["grasp_y"] = common.fmt_num(g_actual[1], 2)
        row["grasp_z_actual"] = common.fmt_num(g_actual[2], 2)
        row["actual_bias_x"] = common.fmt_num(g_actual[0] - center_x, 2)
        row["actual_bias_y"] = common.fmt_num(g_actual[1] - center_y, 2)
    if win is not None:
        win.pump(cap, "trial %d  grasp  bias %+.1fmm" % (trial_id, bias))

    # 4) 闭合夹爪，读闭合值判断有没有夹到
    gripper_set(mc, 1, args.grip_speed)
    time.sleep(float(args.close_wait))
    g_close = read_gripper(mc)
    row["grip_close_value"] = "" if g_close is None else common.fmt_num(g_close, 0)
    if win is not None:
        win.pump(cap, "trial %d  close  g=%s" % (trial_id, "NA" if g_close is None else "%.0f" % g_close))
    contact, contact_note = contact_judge(g_close, grip, args.contact_margin)
    row["notes"] = contact_note
    if not contact:
        gripper_set(mc, 0, args.grip_speed)
        return finish(FAIL_MISS, contact_note)

    # 5) 抬高，保持 hold_time，看夹爪有没有继续闭合（滑落）
    lift_z = args.grasp_z + float(args.lift_mm)
    lift = pose_at(cmd_x, cmd_y, lift_z, args)
    if not move_to(mc, lift, args, "trial %d 抬起" % trial_id, mode=1, fallback=False)[0]:
        return finish(FAIL_OTHER, "抬升失败")
    try:
        l_actual = common.read_coords(mc)
        if l_actual is not None:
            row["lift_z_actual"] = common.fmt_num(l_actual[2], 2)
    except Exception:
        pass

    # 抬升动作完成的瞬间先读一次作为“保持阶段”的基准：
    # 闭合时读到的 g_close 可能在抬升途中就已经掉落了，不能直接拿它当保持起点。
    g_lift = read_gripper(mc)
    g_base = g_lift if g_lift is not None else g_close
    hold_start = time.time()
    g_vals = []
    while True:
        g_now = read_gripper(mc)
        if g_now is not None:
            g_vals.append(g_now)
        if win is not None:
            win.pump(cap, "trial %d  hold  g=%s"
                     % (trial_id, "NA" if g_now is None else "%.0f" % g_now))
        if time.time() - hold_start >= float(args.hold_time):
            break
        time.sleep(0.2)
    g_end = g_vals[-1] if g_vals else None
    row["grip_end_value"] = "" if g_end is None else common.fmt_num(g_end, 0)
    slipped, drift = slip_judge(g_base, g_vals, grip, args.slip_delta)
    if drift is not None:
        row["grip_drift"] = common.fmt_num(drift, 1)

    if slipped:
        gripper_set(mc, 0, args.grip_speed)
        return finish(FAIL_SLIP, "抬升/保持期间夹爪向闭合方向变化 %.1f（从 %.0f 到 %.0f）"
                      % (drift, g_base, g_end))

    # 6) 成功：下降放回原处、张开、抬起、回观察位
    row["success"] = 1
    row["failure_mode"] = ""
    row["notes"] = (row["notes"] + "；" if row["notes"] else "") + "夹住并保持 %.1f s" % args.hold_time
    back = pose_at(cmd_x, cmd_y, args.grasp_z, args)
    if move_to(mc, back, args, "trial %d 放回" % trial_id, mode=1, fallback=False)[0]:
        gripper_set(mc, 0, args.grip_speed)
        time.sleep(float(args.release_wait))
        back_to_obs()
    else:
        back_to_obs()
        row["notes"] += "；放回时未到位"
    if win is not None:
        win.pump(cap, "trial %d  done  OK" % trial_id)
    return row


def wait_object_placed(cap, win, label="probe"):
    """
    机械臂已到观察位后暂停，等操作者把金桔放到视野内（不必居中）再继续。

    参数:
        cap   —— 已打开相机
        win   —— MeasureView
        label —— 日志前缀（probe / measure）
    返回:
        "x"     —— 按了 x：金桔只需在视野内，调用方随后把它自动移到画面中央
        "enter" —— 按了回车/空格：沿用原流程
        False   —— 操作者输入 q 取消
    说明:
        终端输入 x 回车（或直接回车）；画面窗口直接按 x / 回车。回车后若画面里
        看不到金桔，会再等一次，不直接往下走。
    """
    prompt = ("[%s] 把金桔放到画面里任意位置（不必居中）；按 x 确认：程序会自动把金桔移到画面正中央"
              "并开始（画面窗口直接按 x；终端输入 x 回车）；按 回车 也可，输入 q 回车 取消："
              % label)
    status = "kumquat in view?  [x] center & start  [Enter] start  [q] cancel"
    while True:
        if win.enabled:
            ok = win.wait_confirm(cap, prompt, status, accept_x=True)
            key = win.last_key
        else:
            if not sys.stdin.isatty():
                ok, key = True, "enter"
            else:
                try:
                    ans = input(prompt).strip().lower()
                except (EOFError, KeyboardInterrupt):
                    return False
                ok = ans != "q"
                key = "x" if ans == "x" else "enter"
        if not ok or key == "q":
            return False
        frame, det = capture_kumquat(cap)
        if det is not None:
            if win.enabled:
                win.show(frame, det, "kumquat OK  u=%.0f v=%.0f  starting..." % (det["u"], det["v"]))
                time.sleep(0.3)
            common.log("[%s] 已看到金桔 u=%.1f v=%.1f，%s"
                       % (label, det["u"], det["v"],
                          "按 x：自动移到画面中央后开始" if key == "x" else "开始后续动作"))
            return key
        common.log("[%s] 画面里还没看到金桔，请调整位置后再按 x / 回车：" % label)


# --------------------------------------------------------------------------
# 子命令
# --------------------------------------------------------------------------

def cmd_probe(args):
    """
    probe：连接机械臂 -> 观察位 -> 测夹爪开合值 -> 测像素方向和比例 -> 视觉对中，
    不下降到抓取高度、不抓取。用来确认识别、夹爪、偏置方向都正常。

    参数:
        args —— 命令行参数
    返回:
        退出码（0 正常）
    """
    try:
        cfg = common.load_calibration()
        common.log_calibration(cfg)
    except (FileNotFoundError, ValueError) as exc:
        common.log("[错误] %s" % exc)
        return 1
    try:
        mc = common.connect_robot(args.port, args.baud)
    except Exception as exc:
        common.log("[错误] %s" % exc)
        return 1
    common.prepare_robot(mc)
    cap = None
    win = None
    try:
        common.log("[连接] 成功")
        cap = common.open_camera(args.cam)
        common.log("[相机] 已打开")
        win = MeasureView()
        if win.enabled:
            common.log("[预览] 已打开：蓝框=金桔，红点=中心，黄十字=画面中心")
        gripper_set(mc, 0, args.grip_speed)
        move_to(mc, observation_pose(args), args, "观察位", mode=0)
        if not wait_object_placed(cap, win, "probe"):
            common.log("[取消] 已退出 probe")
            return 1
        grip = calibrate_gripper(mc, args)
        scale = calibrate_view(mc, cap, args, cfg, win=win)
        off_x, off_y = tcp_offset_xy(cfg, args)
        common.log("[偏置] 相机→夹爪中心补偿：(%+.1f, %+.1f) mm（由 calibration.json 的 T_ee_cam 换算）"
                   % (off_x, off_y))
        ali = align_over_object(mc, cap, args, scale, cfg, label="probe 对中", win=win)
        if ali is None:
            common.log("[失败] 对中未成功：检查光照/阈值/金桔位置")
            return 1
        cx = ali["pose"][0] + off_x
        cy = ali["pose"][1] + off_y
        common.log("[对中] 当前末端 (%.1f, %.1f, %.1f)，夹爪中心对准金桔应为 (%.1f, %.1f)"
                   % (ali["pose"][0], ali["pose"][1], ali["pose"][2], cx, cy))
        common.log("[说明] probe 不会下降抓取；measure 按 --offsets 在夹爪中心 x/y 上叠加偏移（默认 0）")
        common.log("[提醒] 抓取高度 --grasp-z 当前 %.1f mm：先确认夹爪降到这个 z 时手指正好夹住金桔中腰"
                   % args.grasp_z)
        if win.enabled:
            common.log("[预览] 按 回车/空格/q/ESC（或在终端按回车）退出 probe")
            win.preview(cap, "probe OK  Enter/q to exit")
        return 0
    except RuntimeError as exc:
        common.log("[错误] %s" % exc)
        return 1
    finally:
        try:
            gripper_set(mc, 0, args.grip_speed)
            move_to(mc, observation_pose(args), args, "收尾观察位", mode=0)
        except Exception:
            pass
        if win is not None:
            win.close()
        if cap is not None:
            cap.release()
        try:
            mc.stop()
        except Exception:
            pass


def handeye_t(cfg):
    """
    取手眼 T_ee_cam 的平移部分 t（相机原点在末端坐标系里的坐标，mm）。

    参数:
        cfg —— load_calibration() 结果
    返回:
        3 元素 numpy 数组；无标定时返回零向量
    """
    he = cfg.get("handeye") or {}
    T = he.get("T_ee_cam")
    if T is None:
        return np.zeros(3, dtype=float)
    return np.array([float(T[0][3]), float(T[1][3]), float(T[2][3])], dtype=float)


def camera_xy(cfg, coords):
    """
    由末端位姿 [x, y, z, rx, ry, rz] 求相机光心在基座下的 XY（mm）。

    参数:
        cfg    —— load_calibration() 结果
        coords —— 末端位姿
    返回:
        (cx, cy)
    说明:
        相机原点 = 末端位置 + R(rx, ry, rz) @ t；用于姿态变化前后保持相机 XY 不变。
    """
    off = rpy_matrix(coords[3], coords[4], coords[5]) @ handeye_t(cfg)
    return float(coords[0]) + float(off[0]), float(coords[1]) + float(off[1])


def flange_xy_for_camera(cfg, cam_x, cam_y, rx, ry, rz):
    """
    已知希望相机停在 (cam_x, cam_y) 且末端姿态为 (rx, ry, rz) 时，反算末端应处的 XY。

    参数:
        cfg    —— load_calibration() 结果
        cam_x, cam_y —— 相机光心目标 XY（mm）
        rx, ry, rz   —— 目标末端姿态（度）
    返回:
        (x, y) 末端坐标（mm）
    """
    off = rpy_matrix(rx, ry, rz) @ handeye_t(cfg)
    return float(cam_x) - float(off[0]), float(cam_y) - float(off[1])


def cmd_manual(args):
    """
    manual：不指定起始观察位置。启动后不移动机械臂，先手动键盘点动（键位同 06 jog_capture）
    把金桔调进视野，按 x 解除手动控制；程序先算按 x 时的相机 XY，直线回正姿态并抬到
    --obs-z 时用 T_ee_cam 反算末端 XY、保持相机 XY 不变（避免相机绕法兰轴摆出画面），
    再走与 measure 相同的自动抓取流程（对中 -> 下降 -> 夹住 -> 抬高保持
    --hold-time 秒 -> 判断滑落 -> 放回），记录 1 行 CSV 后结束。

    参数:
        args —— 命令行参数
    返回:
        退出码（0 正常）
    """
    try:
        cfg = common.load_calibration()
        common.log_calibration(cfg)
    except (FileNotFoundError, ValueError) as exc:
        common.log("[错误] %s" % exc)
        return 1
    if args.grasp_z < 40.0 or args.grasp_z > 180.0:
        common.log("[错误] --grasp-z=%.1f 不合理（应在 40~180 之间，通常约 111.7）" % args.grasp_z)
        return 1
    if args.obs_z <= args.grasp_z + 30.0 or args.obs_z > 215.0:
        common.log("[错误] --obs-z=%.1f 不合理：应比抓取高度高至少 30mm 且不超过 215" % args.obs_z)
        return 1

    args.bias_axis = "x"        # manual 只做 0 偏移正抓；run_one_trial 需要写这一列

    common.log("=" * 62)
    common.log("课题 11 抓取金桔：手动点动定位 -> 按 x 自动抓取")
    common.log("  串口 %s @ %d   相机编号 %d" % (args.port, args.baud, args.cam))
    common.log("  手动步长 %.1f°   速度 %d   观察高度 z=%.1f   抓取 z=%.1f   保持 %.1f s"
               % (args.jog_step, args.speed, args.obs_z, args.grasp_z, args.hold_time))
    common.log("  数据文件：%s" % args.csv)
    common.log("=" * 62)

    try:
        mc = common.connect_robot(args.port, args.baud)
    except Exception as exc:
        common.log("[错误] %s" % exc)
        return 1
    common.prepare_robot(mc)
    cap = None
    win = None
    try:
        common.log("[连接] 成功")
        cap = common.open_camera(args.cam)
        common.log("[相机] 已打开")
        win = MeasureView("grasp_kumquat - manual")
        if not win.enabled:
            common.log("[错误] 手动模式需要图像窗口来接收按键（x 等）；当前无图形界面")
            return 1
        common.log("[预览] 已打开：蓝框=金桔，红点=中心，黄十字=画面中心")
        common.log("[安全] 清空夹爪并张开；机械臂将随按键动作，手放电源旁，Ctrl+C 随时停止")
        gripper_set(mc, 0, args.grip_speed)

        # 按 x 后若回正失败、或回正后金桔不在画面里，会重新回到手动模式让操作者继续调
        while True:
            angles = read_angles(mc)
            if angles is None:
                common.log("[错误] 读取关节角失败，检查串口/电源")
                return 1
            jogger = ManualJogger(mc, angles, args.jog_step, args.speed)
            if not manual_jog_until_x(mc, cap, win, args, jogger):
                return 1
            # 先把最后一次目标角发下去，等机械臂停稳（边等边刷新窗口）
            jogger.flush(force=True)
            wait_still_ui(mc, cap, win, timeout=8.0, status="manual released  settling...")
            try:
                cur = common.read_coords(mc)
            except Exception as exc:
                common.log("[错误] 读取当前位姿失败：%s" % exc)
                return 1
            common.log("[解除手动] 当前位姿 x=%.1f y=%.1f z=%.1f rpy=(%.1f, %.1f, %.1f)"
                       % (cur[0], cur[1], cur[2], cur[3], cur[4], cur[5]))
            # 直线回正到竖直朝下并抬到观察高度：保持相机 XY 不变（相机偏离法兰轴约 45 mm，
            # 若只保留法兰 XY，转姿态时相机会绕法兰轴摆动，容易把金桔甩出视野）
            cam_x, cam_y = camera_xy(cfg, cur)
            tx, ty = flange_xy_for_camera(cfg, cam_x, cam_y, args.rx, args.ry, args.rz)
            common.log("[回正] 相机 XY 保持 (%.1f, %.1f)：末端由 (%.1f, %.1f) 调到 (%.1f, %.1f)"
                       % (cam_x, cam_y, cur[0], cur[1], tx, ty))
            target_up = pose_at(tx, ty, args.obs_z, args)
            ok = move_to(mc, target_up, args, "回正抬升", mode=1, tries=1, fallback=False)[0]
            if not ok:
                common.log("[手动] 无法直线回正到姿态 %.0f/%.0f/%.0f、z=%.1f"
                           "（可能太远或姿态太斜）；请继续手动调整后再按 x"
                           % (args.rx, args.ry, args.rz, args.obs_z))
                continue
            args.base_x = float(target_up[0])
            args.base_y = float(target_up[1])
            frame, det = capture_kumquat(cap)
            if det is None:
                win.show(frame, det, "no kumquat after lift  keep jogging  [x] retry")
                common.log("[手动] 回正后画面里看不到金桔，请继续手动微调后按 x")
                continue
            common.log("[手动] 回正后看到金桔 u=%.1f v=%.1f，开始自动抓取"
                       % (det["u"], det["v"]))
            break

        # 自动抓取（复用 measure 的同一套流程）
        grip = calibrate_gripper(mc, args)
        scale = calibrate_view(mc, cap, args, cfg, win=win)
        off_x, off_y = tcp_offset_xy(cfg, args)
        common.log("[偏置] 相机→夹爪中心补偿：(%+.1f, %+.1f) mm" % (off_x, off_y))
        trial_id = common.next_trial_id(args.csv)
        row = run_one_trial(mc, cap, args, scale, cfg, grip,
                            DEFAULT_OBJECT, 0.0, trial_id, win=win)
        common.append_row(args.csv, FIELDS, row)
        common.log("[%3d] %s 偏移 0.0mm  #%d  %s%s  %s"
                   % (trial_id, DEFAULT_OBJECT, trial_id,
                      "OK " if int(row["success"]) == 1 else "FAIL",
                      " [%s]" % row.get("failure_mode", "") if int(row["success"]) != 1 else "",
                      row.get("notes", "")))
        common.log("本次已记录 1 次，数据：%s" % args.csv)
        common.log("下一步：python3 -u grasp_kumquat.py analyze --csv %s" % args.csv)
        return 0
    except KeyboardInterrupt:
        common.log("\n[中断] 已停止")
        return 130
    except RuntimeError as exc:
        common.log("[错误] %s" % exc)
        return 1
    finally:
        if win is not None:
            win.close()
        if cap is not None:
            cap.release()
        try:
            mc.stop()
        except Exception:
            pass


def cmd_measure(args):
    """
    measure：按偏移档 × 次数逐个抓取试验，每完成一次立即追加一行 CSV。
    启动自动到观察位、测夹爪开合值、粗测像素方向；每个偏移档开始前等回车。

    参数:
        args —— 命令行参数
    返回:
        退出码（0 正常）
    """
    try:
        cfg = common.load_calibration()
        common.log_calibration(cfg)
    except (FileNotFoundError, ValueError) as exc:
        common.log("[错误] %s" % exc)
        return 1
    try:
        offsets = parse_float_list(args.offsets)
        objects = parse_str_list(args.objects)
    except ValueError as exc:
        common.log("[错误] 参数解析失败：%s" % exc)
        return 1
    if args.bias_axis not in ("x", "y"):
        common.log("[错误] --bias-axis 只能是 x 或 y")
        return 1
    if args.grasp_z < 40.0 or args.grasp_z > 180.0:
        common.log("[错误] --grasp-z=%.1f 不合理（应在 40~180 之间，通常约 111.7）" % args.grasp_z)
        return 1
    if args.obs_z <= args.grasp_z + 30.0 or args.obs_z > 215.0:
        common.log("[错误] --obs-z=%.1f 不合理：应比抓取高度高至少 30mm 且不超过 215" % args.obs_z)
        return 1

    total = len(objects) * len(offsets) * int(args.trials)
    common.log("=" * 62)
    common.log("课题 11 抓取金桔：视觉对中 + 夹爪抓取成功率")
    common.log("  串口 %s @ %d   相机编号 %d" % (args.port, args.baud, args.cam))
    common.log("  物体 %s   偏移档位 %s mm（沿 %s 轴）   每档 %d 次" %
               ("、".join(objects), args.offsets, args.bias_axis.upper(), args.trials))
    common.log("  观察位 z=%.1f   抓取 z=%.1f   抬高 %.0f mm 保持 %.1f s"
               % (args.obs_z, args.grasp_z, args.lift_mm, args.hold_time))
    common.log("  共 %d 次%s，数据文件：%s"
               % (total, "（--stop-on-success：成功一次即停）" if args.stop_on_success else "", args.csv))
    common.log("=" * 62)

    try:
        mc = common.connect_robot(args.port, args.baud)
    except Exception as exc:
        common.log("[错误] %s" % exc)
        return 1
    common.prepare_robot(mc)
    cap = None
    win = None
    done = 0
    try:
        common.log("[连接] 成功")
        cap = common.open_camera(args.cam)
        common.log("[相机] 已打开")
        win = MeasureView()
        if win.enabled:
            common.log("[预览] 已打开：蓝框=金桔，红点=中心，黄十字=画面中心")
            common.log("[交互] 等确认时：画面窗口按 回车/空格 开始、q 跳过；终端按 回车 开始、输入 q 回车 跳过")
            common.log("       按键只认当前有焦点的窗口；Ctrl+C 随时停止")
        gripper_set(mc, 0, args.grip_speed)
        move_to(mc, observation_pose(args), args, "观察位", mode=0)
        pressed = wait_object_placed(cap, win, "measure")
        if not pressed:
            common.log("[取消] 已退出 measure")
            return 1
        auto_start = (pressed == "x")
        grip = calibrate_gripper(mc, args)
        scale = calibrate_view(mc, cap, args, cfg, win=win)
        off_x, off_y = tcp_offset_xy(cfg, args)
        common.log("[偏置] 相机→夹爪中心补偿：(%+.1f, %+.1f) mm" % (off_x, off_y))

        # 按 x 触发：金桔只需在视野内，先自动把它移到画面正中央，再进入抓取流程
        if auto_start:
            common.log("[初始对中] 按 x：自动把金桔移到画面正中央…")
            ali0 = align_over_object(mc, cap, args, scale, cfg, label="初始对中", win=win)
            if ali0 is None:
                common.log("[提示] 初始对中未收敛，后面每次试验的对中步骤还会再尝试")
            else:
                common.log("[初始对中] 已居中：u=%.1f v=%.1f，误差 (%.2f, %.2f) px"
                           % (ali0["u"], ali0["v"], ali0["u_err"], ali0["v_err"]))

        trial_id = common.next_trial_id(args.csv)
        reached = False
        skip_confirm = 2 if auto_start else 0   # 按 x 已确认开始：跳过首轮物体/偏移两次回车
        for oi, obj in enumerate(objects):
            if reached:
                break
            if skip_confirm > 0:
                skip_confirm -= 1
                common.log("[开始] 物体 %s" % obj)
            elif not args.yes:
                prompt = ("物体「%s」放好、清场，按 回车 开始、输入 q 回车 跳过"
                          "（画面窗口：回车/空格开始、q跳过）：" % obj)
                status = "object %d/%d  [Enter/Space] start  [q] skip" % (oi + 1, len(objects))
                if not win.wait_confirm(cap, prompt, status):
                    common.log("[跳过] 物体 %s" % obj)
                    continue
                common.log("[开始] 物体 %s" % obj)
            for off in offsets:
                if reached:
                    break
                if skip_confirm > 0:
                    skip_confirm -= 1
                    common.log("[开始] 偏移 %.1f mm" % off)
                elif not args.yes:
                    prompt = ("偏移 %.1f mm：确认金桔在画面中央附近，按 回车 开始、输入 q 回车 跳过"
                              "（画面窗口：回车/空格开始、q跳过）：" % off)
                    status = "offset %.1fmm  [Enter/Space] start  [q] skip" % off
                    if not win.wait_confirm(cap, prompt, status):
                        common.log("[跳过] 偏移 %.1f mm" % off)
                        continue
                    common.log("[开始] 偏移 %.1f mm" % off)
                for k in range(int(args.trials)):
                    row = run_one_trial(mc, cap, args, scale, cfg, grip,
                                        obj, off, trial_id, win=win)
                    common.append_row(args.csv, FIELDS, row)
                    done += 1
                    common.log("[%3d/%3d] %s 偏移 %.1fmm  #%d  %s%s  %s"
                               % (done, total, obj, off, trial_id,
                                  "OK " if int(row["success"]) == 1 else "FAIL",
                                  " [%s]" % row.get("failure_mode", "") if int(row["success"]) != 1 else "",
                                  row.get("notes", "")))
                    trial_id += 1
                    if args.stop_on_success and int(row["success"]) == 1:
                        common.log("[完成] 已成功抓取一次（--stop-on-success），提前结束")
                        reached = True
                        break
        common.log("=" * 62)
        common.log("结束：本次记录 %d 次，数据已保存：%s" % (done, args.csv))
        common.log("下一步：python3 -u grasp_kumquat.py analyze --csv %s" % args.csv)
        return 0
    except KeyboardInterrupt:
        common.log("\n[中断] 已停止，已完成 %d 次并写入：%s" % (done, args.csv))
        return 130
    except RuntimeError as exc:
        common.log("[错误] %s" % exc)
        return 1
    finally:
        try:
            gripper_set(mc, 0, args.grip_speed)
            move_to(mc, observation_pose(args), args, "收尾观察位", mode=0)
        except Exception:
            pass
        if win is not None:
            win.close()
        if cap is not None:
            cap.release()
        try:
            mc.stop()
        except Exception:
            pass


def wilson_interval(success_n, n, z=1.96):
    """
    Wilson 95% 置信区间，小样本成功率也能用。

    参数:
        success_n —— 成功次数
        n         —— 总次数
        z         —— 正态分位数（默认 1.96）
    返回:
        (p, low, high)；n=0 返回 (None, None, None)
    """
    if n <= 0:
        return None, None, None
    p = success_n / float(n)
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / denom
    return p, max(0.0, center - half), min(1.0, center + half)


def is_truthy(value):
    """
    把 CSV 里的 "1"/"1.0"/"True" 判断为真。

    参数:
        value —— 字符串
    返回:
        bool
    """
    return str(value).strip().lower() in ("1", "1.0", "true", "yes", "y")


def load_rows(csv_path):
    """
    读入并整理 CSV 行，解析出数值，便于统计。

    参数:
        csv_path —— CSV 路径
    返回:
        字典列表（每项含 obj, bias, success, damage, mode）
    异常:
        FileNotFoundError —— 文件不存在
    """
    if not os.path.exists(csv_path):
        raise FileNotFoundError(
            "找不到数据文件：%s\n先运行 measure 采集数据。" % csv_path)
    _, raw = common.read_rows(csv_path)
    out = []
    for r in raw:
        try:
            bias = float(r.get("bias_set_mm") or r.get("bias_or_gain_setting") or 0)
        except (TypeError, ValueError):
            continue
        out.append({
            "obj": (r.get("object_type") or "未知").strip() or "未知",
            "bias": bias,
            "success": is_truthy(r.get("success", "0")),
            "damage": is_truthy(r.get("damage", "0")),
            "mode": (r.get("failure_mode") or "").strip(),
        })
    return out


def summarize(rows):
    """
    按 (物体, 偏移) 汇总次数、成功率、Wilson 区间、失败类型计数。

    参数:
        rows —— load_rows() 结果
    返回:
        dict: 键 (object_name, bias_mm) -> 统计字典
    """
    stats = {}
    for r in rows:
        key = (r["obj"], r["bias"])
        s = stats.setdefault(key, {"n": 0, "ok": 0, "damage": 0,
                                   FAIL_MISS: 0, FAIL_SLIP: 0, FAIL_OTHER: 0})
        s["n"] += 1
        if r["success"]:
            s["ok"] += 1
        if r["damage"]:
            s["damage"] += 1
        if not r["success"]:
            if r["mode"] in (FAIL_MISS, FAIL_SLIP):
                s[r["mode"]] += 1
            else:
                s[FAIL_OTHER] += 1
    return stats


def cmd_analyze(args):
    """
    analyze：读 CSV，算总体和各物体的“成功率–偏移”统计，写结果文件。

    参数:
        args —— 命令行参数（--csv）
    返回:
        退出码（0 正常）
    """
    try:
        rows = load_rows(args.csv)
    except FileNotFoundError as exc:
        common.log("[错误] %s" % exc)
        return 1
    if not rows:
        common.log("[错误] 数据文件里没有有效记录：%s" % args.csv)
        return 1
    stats = summarize(rows)
    objects = sorted({r["obj"] for r in rows})
    offsets = sorted({r["bias"] for r in rows})

    lines = []
    lines.append("=" * 70)
    lines.append("课题 11 抓取金桔：夹爪抓取成功率    数据：%s" % os.path.basename(args.csv))
    lines.append("总记录 %d 行，涉及物体：%s" % (len(rows), "、".join(objects)))
    lines.append("=" * 70)
    lines.append("")
    lines.append("一、总体")
    summary_rows = []
    for obj in objects:
        lines.append("  【%s】" % obj)
        lines.append("  偏移mm    n    成功   成功率   95%置信区间(Wilson)   没碰到  滑落  破损  其他")
        lines.append("  " + "-" * 74)
        for off in offsets:
            s = stats.get((obj, off))
            if not s:
                continue
            p, lo, hi = wilson_interval(s["ok"], s["n"])
            lines.append("  %6.1f %4d %6d   %6.1f%%   [%5.1f%%, %5.1f%%] %8d %5d %5d %5d"
                         % (off, s["n"], s["ok"], 100.0 * p, 100.0 * lo, 100.0 * hi,
                            s[FAIL_MISS], s[FAIL_SLIP], s["damage"], s[FAIL_OTHER]))
            summary_rows.append((obj, off, s, p, lo, hi))
        lines.append("")
    lines.append("二、怎么读")
    lines.append("  - 成功率 = 夹到并保持不滑落的次数 / 总次数；小样本看 95% 置信区间。")
    lines.append("  - 失败类型：没碰到=夹爪闭合后读数接近空夹全闭值；滑落=保持期间读数继续闭合。")
    lines.append("  - 破损/压伤需人工检查后在 CSV 的 damage/notes 写明。")
    lines.append("  - 结论只在测过的物体、高度、偏移范围内成立，不要外推。")
    text = "\n".join(lines)
    common.log(text)

    common.ensure_dir(RESULT_DIR)
    common.ensure_dir(os.path.dirname(args.csv))
    out_txt = os.path.join(RESULT_DIR, "grasp_kumquat_report.txt")
    with open(out_txt, "w", encoding="utf-8") as f:
        f.write(text + "\n")
    out_csv = os.path.join(RESULT_DIR, "grasp_kumquat_summary.csv")
    with open(out_csv, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["object_type", "offset_mm", "n", "success_n", "success_rate",
                    "ci_low", "ci_high", "miss_n", "slip_n", "damage_n", "other_n"])
        for obj, off, s, p, lo, hi in summary_rows:
            w.writerow([obj, common.fmt_num(off, 1), s["n"], s["ok"],
                        common.fmt_num(p, 4), common.fmt_num(lo, 4), common.fmt_num(hi, 4),
                        s[FAIL_MISS], s[FAIL_SLIP], s["damage"], s[FAIL_OTHER]])
    common.log("[已保存] %s" % out_csv)
    common.log("[已保存] %s" % out_txt)
    return 0


# --------------------------------------------------------------------------
# 参数解析
# --------------------------------------------------------------------------

def add_robot_args(parser):
    """
    所有子命令共用的机械臂/位姿参数。

    参数:
        parser —— argparse 子解析器
    返回:
        无
    """
    parser.add_argument("--port", default=common.DEFAULT_PORT,
                        help="串口，默认 %s；Windows 用 COM5 之类" % common.DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=common.BAUD, help="波特率，默认 115200")
    parser.add_argument("--speed", type=int, default=30, help="机械臂速度 1~100，默认 30")
    parser.add_argument("--move-timeout", type=float, default=15.0, help="单次移动超时（秒）")
    parser.add_argument("--settle", type=float, default=0.4, help="到位后静置（秒）")
    parser.add_argument("--base-x", type=float, default=DEFAULT_BASE_X, help="观察位 x (mm)")
    parser.add_argument("--base-y", type=float, default=DEFAULT_BASE_Y, help="观察位 y (mm)")
    parser.add_argument("--obs-z", type=float, default=DEFAULT_OBS_Z, help="观察位末端 z (mm)")
    parser.add_argument("--rx", type=float, default=DEFAULT_RX, help="末端姿态 rx (度)")
    parser.add_argument("--ry", type=float, default=DEFAULT_RY, help="末端姿态 ry (度)")
    parser.add_argument("--rz", type=float, default=DEFAULT_RZ, help="末端姿态 rz (度)")


def add_cam_args(parser):
    """
    相机参数。

    参数:
        parser —— argparse 子解析器
    返回:
        无
    """
    parser.add_argument("--cam", type=int, default=0, help="相机编号，默认 0")


def add_align_args(parser):
    """
    probe / measure 共用的对中参数。

    参数:
        parser —— argparse 子解析器
    返回:
        无
    """
    parser.add_argument("--probe-mm", type=float, default=DEFAULT_PROBE_MM,
                        help="粗测像素比例时移动的毫米数，默认 %.1f" % DEFAULT_PROBE_MM)
    parser.add_argument("--align-tol", type=float, default=DEFAULT_ALIGN_TOL,
                        help="对中容差（像素），默认 %.1f" % DEFAULT_ALIGN_TOL)
    parser.add_argument("--align-gain", type=float, default=0.8, help="对中步长增益，默认 0.8")
    parser.add_argument("--align-iters", type=int, default=DEFAULT_ALIGN_ITERS,
                        help="对中最多迭代次数，默认 %d" % DEFAULT_ALIGN_ITERS)
    parser.add_argument("--max-step", type=float, default=DEFAULT_MAX_STEP,
                        help="对中单步最大毫米数，默认 %.1f" % DEFAULT_MAX_STEP)


def build_parser():
    """
    构建命令行解析器（probe / measure / analyze）。

    参数:
        无
    返回:
        argparse.ArgumentParser
    """
    parser = argparse.ArgumentParser(
        description="课题 11 抓取金桔：视觉对中 + 夹爪抓取成功率（probe / measure / analyze）")
    sub = parser.add_subparsers(dest="cmd")
    sub.required = True

    p_probe = sub.add_parser("probe", help="只检测：对中、夹爪值、像素方向，不抓取")
    add_robot_args(p_probe)
    add_cam_args(p_probe)
    add_align_args(p_probe)
    p_probe.add_argument("--grasp-z", type=float, default=DEFAULT_GRASP_Z,
                         help="抓取高度末端 z (mm)，默认 %.1f（仅提示用）" % DEFAULT_GRASP_Z)
    p_probe.add_argument("--grip-speed", type=int, default=DEFAULT_GRIP_SPEED,
                         help="夹爪速度 1~100，默认 %d" % DEFAULT_GRIP_SPEED)

    p_measure = sub.add_parser("measure", help="正式采集：抓取-抬高保持-判断，逐行写 CSV")
    add_robot_args(p_measure)
    add_cam_args(p_measure)
    add_align_args(p_measure)
    p_measure.add_argument("--objects", default=DEFAULT_OBJECT,
                           help="物体名，逗号分隔，默认 %s" % DEFAULT_OBJECT)
    p_measure.add_argument("--offsets", default=DEFAULT_OFFSETS,
                           help="偏移档位 mm，逗号分隔，默认 %s（只做正抓）" % DEFAULT_OFFSETS)
    p_measure.add_argument("--trials", type=int, default=DEFAULT_TRIALS,
                           help="每档次数，默认 %d（主线 ≥8）" % DEFAULT_TRIALS)
    p_measure.add_argument("--csv", default=DEFAULT_CSV,
                           help="数据文件路径，默认 data/grasp_kumquat.csv")
    p_measure.add_argument("--stop-on-success", action="store_true",
                           help="成功抓取一次就结束（--trials 作为最多尝试次数）")
    p_measure.add_argument("--grasp-z", type=float, default=DEFAULT_GRASP_Z,
                           help="夹爪夹住金桔时的末端 z (mm)，默认 %.1f；不对会夹空或压果"
                                % DEFAULT_GRASP_Z)
    p_measure.add_argument("--lift-mm", type=float, default=DEFAULT_LIFT_MM,
                           help="抓取后抬高多少毫米，默认 %.0f" % DEFAULT_LIFT_MM)
    p_measure.add_argument("--hold-time", type=float, default=DEFAULT_HOLD_TIME,
                           help="提起后保持多少秒，默认 %.1f" % DEFAULT_HOLD_TIME)
    p_measure.add_argument("--bias-axis", choices=["x", "y"], default=DEFAULT_BIAS_AXIS,
                           help="偏移加在哪个水平轴，默认 %s" % DEFAULT_BIAS_AXIS)
    p_measure.add_argument("--grip-speed", type=int, default=DEFAULT_GRIP_SPEED,
                           help="夹爪开合速度 1~100，默认 %d" % DEFAULT_GRIP_SPEED)
    p_measure.add_argument("--close-wait", type=float, default=1.2,
                           help="夹爪闭合后等待读数时间（秒），默认 1.2")
    p_measure.add_argument("--release-wait", type=float, default=1.0,
                           help="放回张开夹爪后等待时间（秒），默认 1.0")
    p_measure.add_argument("--contact-margin", type=float, default=DEFAULT_CONTACT_MARGIN,
                           help="夹住时读数与空夹全闭值的最小差，默认 %.0f" % DEFAULT_CONTACT_MARGIN)
    p_measure.add_argument("--slip-delta", type=float, default=DEFAULT_SLIP_DELTA,
                           help="保持期间读数往全闭方向变多少算滑落，默认 %.0f" % DEFAULT_SLIP_DELTA)
    p_measure.add_argument("--yes", action="store_true", help="不等回车，一口气跑完")

    p_manual = sub.add_parser(
        "manual", help="手动点动定位（不指定起始观察位），按 x 自动对中抓取，保持默认 5 秒")
    add_robot_args(p_manual)
    add_cam_args(p_manual)
    add_align_args(p_manual)
    p_manual.add_argument("--jog-step", type=float, default=DEFAULT_JOG_STEP,
                          help="手动点动每按一次键的关节增量（度），默认 %.1f" % DEFAULT_JOG_STEP)
    p_manual.add_argument("--grasp-z", type=float, default=DEFAULT_GRASP_Z,
                          help="夹爪夹住金桔时的末端 z (mm)，默认 %.1f" % DEFAULT_GRASP_Z)
    p_manual.add_argument("--lift-mm", type=float, default=DEFAULT_LIFT_MM,
                          help="抓取后抬高多少毫米，默认 %.0f" % DEFAULT_LIFT_MM)
    p_manual.add_argument("--hold-time", type=float, default=DEFAULT_MANUAL_HOLD,
                          help="夹住后保持多少秒看滑落，默认 %.1f" % DEFAULT_MANUAL_HOLD)
    p_manual.add_argument("--grip-speed", type=int, default=DEFAULT_GRIP_SPEED,
                          help="夹爪开合速度 1~100，默认 %d" % DEFAULT_GRIP_SPEED)
    p_manual.add_argument("--close-wait", type=float, default=1.2,
                          help="夹爪闭合后等待读数时间（秒），默认 1.2")
    p_manual.add_argument("--release-wait", type=float, default=1.0,
                          help="放回张开夹爪后等待时间（秒），默认 1.0")
    p_manual.add_argument("--contact-margin", type=float, default=DEFAULT_CONTACT_MARGIN,
                          help="夹住时读数与空夹全闭值的最小差，默认 %.0f" % DEFAULT_CONTACT_MARGIN)
    p_manual.add_argument("--slip-delta", type=float, default=DEFAULT_SLIP_DELTA,
                          help="保持期间读数往全闭方向变多少算滑落，默认 %.0f" % DEFAULT_SLIP_DELTA)
    p_manual.add_argument("--csv", default=DEFAULT_CSV,
                          help="数据文件路径，默认 data/grasp_kumquat.csv")

    p_analyze = sub.add_parser("analyze", help="统计抓取成功率和失败类型")
    p_analyze.add_argument("--csv", default=DEFAULT_CSV,
                           help="数据文件路径，默认 data/grasp_kumquat.csv")

    return parser


def main():
    """
    入口：解析参数并分发到 probe / measure / analyze。

    参数:
        无
    返回:
        退出码
    """
    parser = build_parser()
    args = parser.parse_args()
    if args.cmd == "probe":
        return cmd_probe(args)
    if args.cmd == "manual":
        return cmd_manual(args)
    if args.cmd == "measure":
        return cmd_measure(args)
    if args.cmd == "analyze":
        return cmd_analyze(args)
    parser.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
