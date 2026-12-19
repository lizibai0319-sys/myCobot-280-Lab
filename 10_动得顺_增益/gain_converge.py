#!/usr/bin/env python3
"""
课题 10（动得顺）：视觉对中增益 / 运动模式对收敛过程的影响
========================================================================
一句话:
    绿色方块放在观察位画面中央附近，机械臂每次从固定起始偏置位
    （观察位 + --start-dx/--start-dy）出发，用不同的对中增益
    （默认 0.4 / 0.8）和运动模式（0=关节插补、1=直线插补）反复做
    “拍照看像素误差 -> 按增益移动 -> 再看”的视觉对中闭环，
    记录每一步的像素误差、步长、到位误差和耗时。
    增益小：每步走得少、迭代多、耗时长；增益大：迭代少、可能超调。
    核心图是“像素误差 – 迭代次数”的收敛曲线（每个 mode×增益 一条）。

运行:
    python3 -u gain_converge.py probe                  # 只做一次对中并打印收敛过程，不写数据
    python3 -u gain_converge.py measure                # 正式采集，写 data/gain_converge.csv
    python3 -u gain_converge.py measure --gains 0.4,0.8,1.2 --modes 1 --trials 5
    python3 -u gain_converge.py analyze                # 统计收敛指标 + 输出收敛曲线数据
    Windows 加 --port COM5；相机默认 --cam 0

交互:
    probe / measure 期间有 OpenCV 预览窗口（绿框=绿色方块、红点=中心、黄十字=画面中心）。
    启动后机械臂先到观察位，然后暂停等你放好绿色方块：终端按 回车 继续（画面窗口按
    回车/空格 也可），输入 q 回车 取消；看到方块才会往下走。
    measure 每个（mode×增益）组合开始前再确认一次：回车开始、q 跳过（窗口同上）。
    按键只认当前焦点窗口。

流程（每次试验）:
    回起始偏置位 -> 反复:
        拍照检测 -> 算 du=u-cx, dv=v-cy
        -> 若 |du|,|dv| <= --align-tol：收敛，结束
        -> 按增益算步长 dx=-dv*kx*sx*gain, dy=-du*ky*sy*gain（超过 --max-step 截断）
        -> 按当前 mode 移动（0 关节 / 1 直线）-> 记录到位误差和耗时 -> 下一轮
    -> 写一行试验汇总（公共 8 列 + 扩展列）+ 每个观测点一行到 trace CSV
    -> 回观察位

判定:
    success=1：在 --align-iters 次内两轴像素误差都 <= --align-tol（收敛）；
    failure_mode：未收敛 / 丢失目标 / 移动失败 / 其他。
    本课题不抓取、不动夹爪、不下降到抓取高度，只在 obs_z 高度平面移动。

注意:
    --max-step 默认 40mm，避免起始偏置较小、增益稍大时步长被截断，
    否则各增益前几步走一样远、看不出增益差别（记录 clamped_n 方便排查）。
    起始偏置不能超出视野：默认 (+20, +12) mm，初始误差约 85px（约 23mm）。

输出:
    data/gain_converge.csv           每次试验一行（公共 8 列 + 扩展列）
    data/gain_converge_trace.csv     每个观测点/每步一行（画收敛曲线用）
    result/gain_converge_summary.csv 各 mode×增益 收敛指标统计
    result/gain_converge_curve.csv   各 mode×增益 按迭代次数的平均误差曲线
    result/gain_converge_curve.png   收敛曲线图（有 matplotlib 时生成）
    result/gain_converge_report.txt  分析报告文本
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

DEFAULT_OBJECT = "绿色方块"

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")
RESULT_DIR = os.path.join(HERE, "result")
DEFAULT_CSV = os.path.join(DATA_DIR, "gain_converge.csv")
DEFAULT_TRACE_CSV = os.path.join(DATA_DIR, "gain_converge_trace.csv")

# ---------------- 默认位姿与参数 ----------------
DEFAULT_BASE_X = 220.0
DEFAULT_BASE_Y = 0.0
DEFAULT_RX = 180.0
DEFAULT_RY = 0.0
DEFAULT_RZ = 45.0
DEFAULT_OBS_Z = 190.0       # 观察位高度（末端 z），与 08/09 一致
DEFAULT_GAINS = "0.4,0.8"   # 对中增益档位（2 档，可传 0.4,0.8,1.2）
DEFAULT_MODES = "0,1"       # 运动模式：0 关节插补 / 1 直线插补
DEFAULT_TRIALS = 5          # 每个（mode×增益）做几次（主线 5–8）
DEFAULT_START_DX = 20.0     # 起始偏置：相对观察位在 x 方向偏多少 mm
DEFAULT_START_DY = 12.0     # 起始偏置：相对观察位在 y 方向偏多少 mm
DEFAULT_PROBE_MM = 8.0      # 粗测“像素↔毫米”和方向时先走的小步长
DEFAULT_ALIGN_TOL = 3.0     # 对中容差（像素），3px ≈ 1mm
DEFAULT_MAX_STEP = 40.0     # 对中单次最大修正毫米数（避免增益被截断掩盖）
DEFAULT_ALIGN_ITERS = 20    # 对中最多迭代次数（增益 0.4 约 8~9 次收敛）
ALIGN_POS_TOL = 1.5         # 单次移动到位容差（mm），比普通的 5mm 严
CAP_FLUSH_SEC = 0.5

MODE_NAMES = {0: "关节", 1: "直线"}

EXTRA_COLS = [
    "date", "mode", "gain", "obs_z_cmd", "start_dx", "start_dy",
    "init_u", "init_v", "init_u_err", "init_v_err", "init_err_px", "init_err_mm",
    "final_u", "final_v", "final_u_err", "final_v_err", "final_err_px", "final_err_mm",
    "iterations", "moves", "conv_time_s",
    "overshoot_px", "overshoot_mm",
    "max_pos_err_mm", "mean_pos_err_mm", "max_step_mm", "total_path_mm",
    "clamped_n", "failure_mode",
]
FIELDS = common.COMMON_COLS + EXTRA_COLS

TRACE_FIELDS = [
    "trial_id", "mode", "gain", "iter",
    "u", "v", "du", "dv", "err_px", "err_mm", "obs_t_s",
    "cmd_dx", "cmd_dy", "clamped",
    "target_x", "target_y", "actual_x", "actual_y", "pos_err_mm", "move_s",
]

FAIL_NOT_CONV = "未收敛"
FAIL_LOST = "丢失目标"
FAIL_MOVE = "移动失败"
FAIL_OTHER = "其他"
FAIL_MODES = [FAIL_NOT_CONV, FAIL_LOST, FAIL_MOVE, FAIL_OTHER]


# --------------------------------------------------------------------------
# 参数与工具
# --------------------------------------------------------------------------

def parse_float_list(text):
    """
    把 "0.4,0.8" 解析成浮点数列表（接受中文逗号）。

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


def parse_int_list(text):
    """
    把 "0,1" 解析成整数列表（接受中文逗号）。

    参数:
        text —— 逗号分隔整数
    返回:
        整数列表
    异常:
        ValueError —— 没有数字或不是整数
    """
    values = []
    for part in str(text).replace("，", ",").split(","):
        part = part.strip()
        if part:
            values.append(int(part))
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


def start_pose(args):
    """
    每次对中试验的起始偏置位：观察位 + (start_dx, start_dy)，高度仍为 obs_z。
    目的是让绿色方块一开始明显偏离画面中心，不同增益才有收敛过程可比。

    参数:
        args —— 命令行参数（base_x/base_y/obs_z/start_dx/start_dy）
    返回:
        6 元素列表
    """
    return pose_at(args.base_x + float(args.start_dx),
                   args.base_y + float(args.start_dy),
                   args.obs_z, args)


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
    probe / measure 的实时预览窗口：画面 + 绿色方块边框/中心点 + 状态文字。

    参数:
        title —— 窗口标题（只用 ASCII，cv2 不能显示中文）
    说明:
        无图形界面时创建失败，自动降级为无窗口（各方法变空操作）；
        窗口被 × 关掉后，下次 show 会自动重建。
    """

    def __init__(self, title="gain_converge - green"):
        self.title = title
        self.enabled = False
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
            det    —— detect_green 的返回值，可为 None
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
        return cv2.waitKey(1) & 0xFF

    def pump(self, cap, status=""):
        """
        抓一帧、检测绿色方块并刷新窗口。

        参数:
            cap    —— 已打开相机
            status —— 状态文字（ASCII）
        返回:
            (det, key)：det 为检测结果或 None；key 为窗口按键码（无按键 255）
        """
        if not self.enabled:
            return None, 255
        try:
            frame = common.grab_frame(cap, discard=1)
        except Exception:
            return None, (cv2.waitKey(10) & 0xFF)
        det = common.detect_green(frame)
        return det, self.show(frame, det, status)

    def wait_confirm(self, cap, prompt, status=""):
        """
        边刷新实时画面边等确认（每个 mode×增益 组合开始前用）。

        参数:
            cap    —— 已打开相机
            prompt —— 终端提示文字（无窗口时回退给 confirm）
            status —— 画面上的提示文字（ASCII）
        返回:
            True 继续 / False 跳过
        说明:
            按键只对当前有焦点的窗口生效：画面窗口里按 回车/空格 开始、q 跳过；
            终端里按 回车 开始、输入 q 回车 跳过。非交互终端直接通过。
        """
        if not self.enabled:
            return confirm(prompt)
        if not sys.stdin.isatty():
            return True
        common.log(prompt)
        while True:
            if not self.enabled:
                return confirm(prompt)
            _, key = self.pump(cap, status)
            if key in (13, 10, 32):          # 回车 / 空格
                return True
            if key in (ord("q"), ord("Q")):
                return False
            ch = _poll_stdin()
            if ch is not None:
                return ch.strip().lower() != "q"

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
            time.sleep(0.02)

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


_STDIN_BUF = ""


def _poll_stdin():
    """
    非阻塞查看终端是否有输入（配合窗口刷新，避免 input() 卡住画面）。

    返回:
        Linux: 输入完整一行（含换行）时返回该行，否则返回 None；
        Windows: 有按键时返回单字符（回车统一成 "\\n"），否则返回 None
    说明:
        只做非阻塞轮询，绝不能阻塞窗口刷新循环。
        Linux 必须逐字节 os.read，不能用 sys.stdin.readline()（终端行缓冲下会卡住等回车）。
    """
    global _STDIN_BUF
    if hasattr(sys.stdin, "read_gui_key"):
        return None  # GUI 按键由预览窗口读取，避免抢读停止请求
    if os.name == "nt":
        try:
            import msvcrt
            if msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):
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


def capture_green(cap, settle=0.12, tries=5, stable_px=3.0):
    """
    抓一帧新鲜稳定的画面并检测绿色方块。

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
        det = common.detect_green(frame)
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
        fallback —— 直线失败后是否允许关节运动兜底（本实验 mode=0 时传 False）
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
        RuntimeError —— 观察位看不到绿色方块 / 像素变化太小
    """
    base = observation_pose(args)
    ok, c0 = move_to(mc, base, args, "观察位", mode=0)
    if not ok or c0 is None:
        raise RuntimeError("机械臂无法到达观察位，检查 --obs-z/--base-x/--base-y/--rx/--ry/--rz")
    frame0, det0 = capture_green(cap)
    if win is not None:
        win.show(frame0, det0, "calib: base")
    if det0 is None:
        raise RuntimeError("观察位看不到绿色方块：把方块放到基准位附近画面中央，检查光照/--base-x/--base-y")
    u0, v0 = det0["u"], det0["v"]
    common.log("[粗测] 观察位看到绿色方块 u=%.1f v=%.1f area=%.0f" % (u0, v0, det0["area"]))

    probe = float(args.probe_mm)
    # +X
    tgt = pose_at(c0[0] + probe, c0[1], c0[2], args)
    ok, _ = move_to(mc, tgt, args, "粗测+X", mode=1)
    frame_x, detx = capture_green(cap) if ok else (None, None)
    move_to(mc, pose_at(c0[0], c0[1], c0[2], args), args, "回位", mode=1)
    if win is not None and ok:
        win.show(frame_x, detx, "calib: +X %.1fmm" % probe)
    if detx is None:
        raise RuntimeError("+X 走 %.1f mm 后看不到绿色方块（方块太靠边或移动方向异常）；先把方块放画面中央" % probe)
    dv = detx["v"] - v0
    if abs(dv) < 3.0:
        raise RuntimeError("+X 走 %.1f mm 后图像 v 只变了 %.1f px，检查相机/方块" % (probe, dv))
    kx = probe / abs(dv)
    sx = 1.0 if dv > 0 else -1.0

    # +Y
    tgt = pose_at(c0[0], c0[1] + probe, c0[2], args)
    ok, _ = move_to(mc, tgt, args, "粗测+Y", mode=1)
    frame_y, dety = capture_green(cap) if ok else (None, None)
    move_to(mc, pose_at(c0[0], c0[1], c0[2], args), args, "回位", mode=1)
    if win is not None and ok:
        win.show(frame_y, dety, "calib: +Y %.1fmm" % probe)
    if dety is None:
        raise RuntimeError("+Y 走 %.1f mm 后看不到绿色方块；先把方块放画面中央" % probe)
    du = dety["u"] - u0
    if abs(du) < 3.0:
        raise RuntimeError("+Y 走 %.1f mm 后图像 u 只变了 %.1f px，检查相机/方块" % (probe, du))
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


# --------------------------------------------------------------------------
# 视觉对中闭环（收敛过程记录）
# --------------------------------------------------------------------------

def _obs_metrics(u, v, tu, tv, kx, ky):
    """
    由像素坐标算误差指标（像素 + 换算毫米）。

    参数:
        u, v     —— 检测到的目标中心像素
        tu, tv   —— 图像主点（cx, cy）
        kx, ky   —— 毫米/像素（X 对应 dv，Y 对应 du）
    返回:
        dict: u, v, du, dv, err_px, err_mm
    """
    du = u - tu
    dv = v - tv
    return {
        "u": float(u), "v": float(v), "du": float(du), "dv": float(dv),
        "err_px": float(math.hypot(du, dv)),
        "err_mm": float(math.hypot(dv * kx, du * ky)),
    }


def align_run(mc, cap, args, scale, cfg, gain, mode, label="对中", win=None):
    """
    做一次完整视觉对中闭环，返回收敛过程 trace 和统计量（不写文件）。

    参数:
        mc    —— MyCobot280（调用前应已在起始偏置位）
        cap   —— 相机
        args  —— 命令行参数（align_tol/max_step/align_iters）
        scale —— calibrate_view() 返回值（kx/ky/sx/sy）
        cfg   —— 标定数据（取主点 cx/cy）
        gain  —— 对中增益（0.1~2 之间，>1 可能超调）
        mode  —— 运动模式：0 关节插补 / 1 直线插补
        label —— 日志前缀
        win   —— MeasureView 或 None（有则同步刷新预览窗口）
    返回:
        dict:
            ok(bool), failure_mode, failure_note,
            init/final（各含 u/v/du/dv/err_px/err_mm 或 None）,
            iterations（观测次数）, moves（实际移动次数）, conv_time_s,
            overshoot_px, overshoot_mm,
            max_pos_err_mm, mean_pos_err_mm, max_step_mm, total_path_mm, clamped_n,
            trace（list[dict]，每条对应一次观测及随后的动作）
    说明:
        负反馈：du 偏大往 -Y 方向挪、dv 偏大往 -X 方向挪（符号由粗测 sx/sy 决定）；
        图像 u 横向/列、v 纵向/行：du=u-cx 是横向误差、dv=v-cy 是纵向误差；
        本机安装下基座 X ↔ 图像 v、基座 Y ↔ 图像 u，所以 dx 用 dv、dy 用 du；
        单步超过 max_step 会被截断，clamped=1 记入 trace 和 clamped_n；
        某步没完全到位（>ALIGN_POS_TOL）时用读回的实际坐标继续，不中断。
    """
    cam = cfg["camera"]
    tu, tv = float(cam["cx"]), float(cam["cy"])
    tol = float(args.align_tol)
    lim = float(args.max_step)
    kx, ky, sx, sy = scale["kx"], scale["ky"], scale["sx"], scale["sy"]
    gain = float(gain)
    mode = int(mode)

    t0 = time.time()
    pose = common.read_coords(mc)
    trace = []
    converged = False
    failure_mode = ""
    failure_note = ""
    init = None
    final = None
    last_obs = None
    iterations = 0
    moves = 0
    conv_time_s = None
    du0 = None
    dv0 = None
    overshoot_u = 0.0
    overshoot_v = 0.0
    max_pos_err = 0.0
    sum_pos_err = 0.0
    max_step_used = 0.0
    total_path = 0.0
    clamped_n = 0

    for it in range(1, int(args.align_iters) + 1):
        frame, det = capture_green(cap)
        if win is not None:
            if det is None:
                win.show(frame, None, "mode%d g%.2f it%d  no green" % (mode, gain, it))
            else:
                win.show(frame, det, "mode%d g%.2f it%d err u=%+.1f v=%+.1f px"
                         % (mode, gain, it, det["u"] - tu, det["v"] - tv))
        t_obs = time.time()
        if det is None:
            failure_mode = FAIL_LOST
            failure_note = "第 %d 次观测看不到绿色方块" % it
            iterations = it
            common.log("[%s] 第 %d 次：看不到绿色方块" % (label, it))
            break

        obs = _obs_metrics(det["u"], det["v"], tu, tv, kx, ky)
        last_obs = obs
        if it == 1:
            init = dict(obs)
            du0, dv0 = obs["du"], obs["dv"]
            if abs(du0) < tol and abs(dv0) < tol:
                common.log("[%s] 提示：起始时已在容差内（初始误差 %.2f px），"
                           "可加大 --start-dx/--start-dy 让收敛过程更明显"
                           % (label, obs["err_px"]))
        # 超调：越过目标到另一侧，且超过容差的偏移量
        if du0 is not None and du0 * obs["du"] < 0 and abs(obs["du"]) > tol:
            overshoot_u = max(overshoot_u, abs(obs["du"]))
        if dv0 is not None and dv0 * obs["dv"] < 0 and abs(obs["dv"]) > tol:
            overshoot_v = max(overshoot_v, abs(obs["dv"]))

        trow = {
            "iter": it,
            "u": common.fmt_num(obs["u"], 2), "v": common.fmt_num(obs["v"], 2),
            "du": common.fmt_num(obs["du"], 2), "dv": common.fmt_num(obs["dv"], 2),
            "err_px": common.fmt_num(obs["err_px"], 2),
            "err_mm": common.fmt_num(obs["err_mm"], 2),
            "obs_t_s": common.fmt_num(t_obs - t0, 2),
            "cmd_dx": "", "cmd_dy": "", "clamped": 0,
            "target_x": "", "target_y": "", "actual_x": "", "actual_y": "",
            "pos_err_mm": "", "move_s": "",
        }

        if abs(obs["du"]) <= tol and abs(obs["dv"]) <= tol:
            trace.append(trow)
            converged = True
            iterations = it
            conv_time_s = time.time() - t0
            final = dict(obs)
            common.log("[%s] 收敛：it=%d 误差 (%.2f, %.2f) px = %.2f px (%.2f mm)，"
                       "移动 %d 次，用时 %.2f s"
                       % (label, it, obs["du"], obs["dv"], obs["err_px"], obs["err_mm"],
                          moves, conv_time_s))
            break

        # 负反馈：图像误差 -> 基座 XY 修正量
        raw_dx = -obs["dv"] * kx * sx * gain
        raw_dy = -obs["du"] * ky * sy * gain
        dx = max(-lim, min(lim, raw_dx))
        dy = max(-lim, min(lim, raw_dy))
        clamped = 1 if (abs(raw_dx) > lim + 1e-9 or abs(raw_dy) > lim + 1e-9) else 0
        tgt = pose_at(pose[0] + dx, pose[1] + dy, pose[2], args)
        t_mv = time.time()
        ok, actual = move_to(mc, tgt, args, label, mode=mode, tries=2,
                             fallback=(mode == 1), pos_tol=ALIGN_POS_TOL)
        move_s = time.time() - t_mv
        trow.update({
            "cmd_dx": common.fmt_num(dx, 2), "cmd_dy": common.fmt_num(dy, 2),
            "clamped": clamped,
            "target_x": common.fmt_num(tgt[0], 2), "target_y": common.fmt_num(tgt[1], 2),
            "move_s": common.fmt_num(move_s, 2),
        })
        if actual is None:
            trace.append(trow)
            failure_mode = FAIL_MOVE
            failure_note = "第 %d 次移动失败（读不到坐标）" % it
            iterations = it
            final = dict(obs)
            common.log("[%s] 第 %d 次移动失败（读不到坐标）" % (label, it))
            break

        pos_err = common.pose_error(actual, tgt)[0]
        step_mm = math.hypot(dx, dy)
        moves += 1
        total_path += step_mm
        max_step_used = max(max_step_used, step_mm)
        max_pos_err = max(max_pos_err, pos_err)
        sum_pos_err += pos_err
        clamped_n += clamped
        trow.update({
            "actual_x": common.fmt_num(actual[0], 2),
            "actual_y": common.fmt_num(actual[1], 2),
            "pos_err_mm": common.fmt_num(pos_err, 2),
        })
        trace.append(trow)
        common.log("[%s] it=%d: 误差 (%+.1f, %+.1f) px = %.1f px -> 步 (%.1f, %.1f) mm%s "
                   "到位误差 %.2f mm，%.2f s"
                   % (label, it, obs["du"], obs["dv"], obs["err_px"], dx, dy,
                      " [clamped]" if clamped else "", pos_err, move_s))
        if not ok:
            common.log("[%s] 这一步未完全到位，用实际坐标继续" % label)
        pose = actual
        time.sleep(0.15)
    else:
        failure_mode = FAIL_NOT_CONV
        if last_obs is not None:
            failure_note = ("迭代 %d 次仍超差：最后误差 (%.2f, %.2f) px"
                            % (int(args.align_iters), last_obs["du"], last_obs["dv"]))
        else:
            failure_note = "迭代 %d 次仍超差" % int(args.align_iters)
        iterations = int(args.align_iters)
        final = dict(last_obs) if last_obs is not None else None
        common.log("[%s] 未收敛：%s" % (label, failure_note))

    if not converged and not failure_mode:
        failure_mode = FAIL_OTHER
        failure_note = "未知原因"

    if final is None and last_obs is not None:
        final = dict(last_obs)

    res = {
        "ok": bool(converged),
        "failure_mode": failure_mode,
        "failure_note": failure_note,
        "init": init,
        "final": final,
        "iterations": iterations,
        "moves": moves,
        "conv_time_s": conv_time_s,
        "overshoot_px": float(max(overshoot_u, overshoot_v)),
        "overshoot_mm": float(max(overshoot_u * ky, overshoot_v * kx)),
        "max_pos_err_mm": float(max_pos_err),
        "mean_pos_err_mm": (sum_pos_err / moves) if moves > 0 else None,
        "max_step_mm": float(max_step_used),
        "total_path_mm": float(total_path),
        "clamped_n": int(clamped_n),
        "trace": trace,
    }
    return res


# --------------------------------------------------------------------------
# 单次试验
# --------------------------------------------------------------------------

def run_one_trial(mc, cap, args, scale, cfg, gain, mode, trial_id, win=None):
    """
    做一次对中收敛试验：回起始偏置位 -> 跑对中闭环 -> 写 trace 行 -> 写汇总行。

    参数:
        mc       —— MyCobot280
        cap      —— 相机
        args     —— 命令行参数
        scale    —— calibrate_view() 返回值
        cfg      —— 标定数据
        gain     —— 增益档位
        mode     —— 运动模式 0/1
        trial_id —— 试验编号
        win      —— MeasureView 或 None
    返回:
        row 字典（FIELDS 各列）；已把 trace 行追加到 args.trace_csv
    说明:
        失败也返回行（success=0），不丢数据。
    """
    row = {k: "" for k in FIELDS}
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    row.update({
        "trial_id": trial_id, "student_id": "", "object_type": args.object,
        "height_z": common.fmt_num(args.obs_z, 1),
        "bias_or_gain_setting": common.fmt_num(gain, 2),
        "success": 0, "damage": 0, "notes": "", "date": now,
        "mode": int(mode), "gain": common.fmt_num(gain, 2),
        "obs_z_cmd": common.fmt_num(args.obs_z, 1),
        "start_dx": common.fmt_num(args.start_dx, 1),
        "start_dy": common.fmt_num(args.start_dy, 1),
        "failure_mode": "",
    })
    label = "trial %d mode%d g%.2f" % (trial_id, int(mode), float(gain))

    def back_to_obs():
        """把机械臂放回观察位（不计入收敛时间）。"""
        try:
            move_to(mc, observation_pose(args), args, "回观察位", mode=0, tries=1)
        except Exception:
            pass

    def finish(failure_mode="", notes=""):
        """收尾：填失败类型/备注，回观察位，刷新一下窗口。"""
        if failure_mode:
            row["failure_mode"] = failure_mode
        if notes:
            row["notes"] = notes
        back_to_obs()
        if win is not None:
            win.pump(cap, "trial %d done  mode%d g%.2f  success=%d"
                     % (trial_id, int(mode), float(gain), int(row["success"])))
        return row

    # 0) 回起始偏置位（固定起始条件：观察位平移 (start_dx, start_dy)）
    ok, _ = move_to(mc, start_pose(args), args, label + " 起始位", mode=0)
    if not ok:
        return finish(FAIL_OTHER, "无法到达起始偏置位")

    # 1) 视觉对中收敛过程
    res = align_run(mc, cap, args, scale, cfg, gain, mode, label=label, win=win)

    # 2) trace 行逐行落盘（每行都带 trial_id/mode/gain，便于画收敛曲线）
    for tr in res["trace"]:
        trow = dict(tr)
        trow["trial_id"] = trial_id
        trow["mode"] = int(mode)
        trow["gain"] = common.fmt_num(gain, 2)
        try:
            common.append_row(args.trace_csv, TRACE_FIELDS, trow)
        except Exception as exc:
            common.log("[警告] trace 写入失败：%s" % exc)

    # 3) 汇总列
    init = res["init"]
    final = res["final"]
    if init is not None:
        row.update({
            "init_u": common.fmt_num(init["u"], 2), "init_v": common.fmt_num(init["v"], 2),
            "init_u_err": common.fmt_num(init["du"], 2),
            "init_v_err": common.fmt_num(init["dv"], 2),
            "init_err_px": common.fmt_num(init["err_px"], 2),
            "init_err_mm": common.fmt_num(init["err_mm"], 2),
        })
    if final is not None:
        row.update({
            "final_u": common.fmt_num(final["u"], 2), "final_v": common.fmt_num(final["v"], 2),
            "final_u_err": common.fmt_num(final["du"], 2),
            "final_v_err": common.fmt_num(final["dv"], 2),
            "final_err_px": common.fmt_num(final["err_px"], 2),
            "final_err_mm": common.fmt_num(final["err_mm"], 2),
        })
    row.update({
        "iterations": res["iterations"],
        "moves": res["moves"],
        "conv_time_s": "" if res["conv_time_s"] is None else common.fmt_num(res["conv_time_s"], 2),
        "overshoot_px": common.fmt_num(res["overshoot_px"], 2),
        "overshoot_mm": common.fmt_num(res["overshoot_mm"], 2),
        "max_pos_err_mm": common.fmt_num(res["max_pos_err_mm"], 2),
        "mean_pos_err_mm": "" if res["mean_pos_err_mm"] is None
                           else common.fmt_num(res["mean_pos_err_mm"], 2),
        "max_step_mm": common.fmt_num(res["max_step_mm"], 2),
        "total_path_mm": common.fmt_num(res["total_path_mm"], 2),
        "clamped_n": res["clamped_n"],
    })

    if res["ok"]:
        row["success"] = 1
        notes = ("收敛：%d 次观测/%d 次移动，末误差 %.2f px（%.2f mm），用时 %.2f s"
                 % (res["iterations"], res["moves"], final["err_px"], final["err_mm"],
                    res["conv_time_s"]))
        if res["clamped_n"] > 0:
            notes += "；%d 步被 max-step 截断" % res["clamped_n"]
        return finish("", notes)
    return finish(res["failure_mode"], res["failure_note"])


def wait_block_placed(cap, win, label="probe"):
    """
    机械臂已到观察位后暂停，等操作者把绿色方块放到画面中心附近再继续。

    参数:
        cap   —— 已打开相机
        win   —— MeasureView
        label —— 日志前缀（probe / measure）
    返回:
        True 已放好并看到方块 / False 操作者输入 q 取消
    说明:
        终端按 回车 继续、输入 q 回车 取消；画面窗口按 回车/空格 继续、q 取消。
        回车后若画面里看不到绿色方块，会再等一次，不直接往下走。
    """
    prompt = ("[%s] 请把绿色方块放到观察位画面中心附近（u≈341, v≈269）；"
              "放好后在终端按 回车 继续（画面窗口按 回车/空格 也可），输入 q 回车 取消："
              % label)
    status = "place green block near center  [Enter] continue  [q] cancel"
    while True:
        if not win.wait_confirm(cap, prompt, status):
            return False
        frame, det = capture_green(cap)
        if det is not None:
            if win.enabled:
                win.show(frame, det, "block OK  u=%.0f v=%.0f  starting..." % (det["u"], det["v"]))
                time.sleep(0.3)
            common.log("[%s] 已看到绿色方块 u=%.1f v=%.1f，开始后续动作" % (label, det["u"], det["v"]))
            return True
        common.log("[%s] 画面里还没看到绿色方块，请调整方块位置后再按 回车：" % label)


# --------------------------------------------------------------------------
# 子命令
# --------------------------------------------------------------------------

def cmd_probe(args):
    """
    probe：连接机械臂 -> 观察位 -> 粗测像素方向/比例 -> 从起始偏置位做一次对中，
    打印每一步的收敛过程。不写 CSV、不抓取、不下降。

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
            common.log("[预览] 已打开：绿框=绿色方块，红点=中心，黄十字=画面中心")
        move_to(mc, observation_pose(args), args, "观察位", mode=0)
        if not wait_block_placed(cap, win, "probe"):
            common.log("[取消] 已退出 probe")
            return 1
        scale = calibrate_view(mc, cap, args, cfg, win=win)
        common.log("[起始] 每次对中从观察位偏移 (%+.1f, %+.1f) mm 出发，起始偏置位 x=%.1f y=%.1f"
                   % (args.start_dx, args.start_dy,
                      args.base_x + args.start_dx, args.base_y + args.start_dy))
        ok, _ = move_to(mc, start_pose(args), args, "起始偏置位", mode=0)
        if not ok:
            common.log("[失败] 无法到达起始偏置位")
            return 1
        res = align_run(mc, cap, args, scale, cfg, args.align_gain, args.mode,
                        label="probe mode%d g%.2f" % (int(args.mode), float(args.align_gain)),
                        win=win)
        if not res["ok"]:
            common.log("[失败] 对中未收敛：%s" % res["failure_note"])
            return 1
        common.log("[完成] mode=%d(%s) gain=%.2f：起始误差 %.1f px -> 末误差 %.2f px，"
                   "迭代 %d 次 / 移动 %d 次，用时 %.2f s，超调 %.2f px，最大到位误差 %.2f mm"
                   % (int(args.mode), MODE_NAMES.get(int(args.mode), "?"),
                      float(args.align_gain),
                      0.0 if res["init"] is None else res["init"]["err_px"],
                      res["final"]["err_px"], res["iterations"], res["moves"],
                      res["conv_time_s"], res["overshoot_px"], res["max_pos_err_mm"]))
        if win.enabled:
            common.log("[预览] 按 回车/空格/q/ESC（或在终端按回车）退出 probe")
            win.preview(cap, "probe OK  Enter/q to exit")
        return 0
    except RuntimeError as exc:
        common.log("[错误] %s" % exc)
        return 1
    finally:
        try:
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


def cmd_measure(args):
    """
    measure：按 mode × 增益 × 次数逐个试验，每完成一次立即追加一行汇总 CSV，
    并对每个观测点追加一行 trace CSV。启动自动到观察位、粗测像素方向；每组开始前等回车。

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
        gains = parse_float_list(args.gains)
        modes = parse_int_list(args.modes)
    except ValueError as exc:
        common.log("[错误] 参数解析失败：%s" % exc)
        return 1
    for m in modes:
        if m not in (0, 1):
            common.log("[错误] --modes 只能是 0(关节) 或 1(直线)，收到：%d" % m)
            return 1
    if any(g <= 0.0 for g in gains):
        common.log("[错误] 增益必须大于 0")
        return 1
    if args.obs_z < 60.0 or args.obs_z > 215.0:
        common.log("[错误] --obs-z=%.1f 不合理（应在 60~215 之间，通常 190）" % args.obs_z)
        return 1
    if abs(args.start_dx) > 60.0 or abs(args.start_dy) > 60.0:
        common.log("[错误] 起始偏置 |dx|,|dy| 不能超过 60 mm，否则目标可能出视野")
        return 1
    if abs(args.start_dx) < 1e-9 and abs(args.start_dy) < 1e-9:
        common.log("[警告] --start-dx/--start-dy 都为 0：方块在中心时初始误差很小，"
                   "各增益差异可能只剩 1 步；建议保留默认 (+20, +12) mm")

    total = len(modes) * len(gains) * int(args.trials)
    common.log("=" * 66)
    common.log("课题 10 动得顺：视觉对中增益/mode 收敛实验")
    common.log("  串口 %s @ %d   相机编号 %d" % (args.port, args.baud, args.cam))
    common.log("  模式 %s   增益档位 %s   每组 %d 次"
               % ("、".join("%d(%s)" % (m, MODE_NAMES[m]) for m in modes),
                  "、".join("%.2f" % g for g in gains), args.trials))
    common.log("  观察位 (%0.1f, %0.1f, %.1f)   起始偏置 (%+.1f, %+.1f) mm   "
               "容差 %.1f px   最大步长 %.1f mm   最多 %d 次"
               % (args.base_x, args.base_y, args.obs_z, args.start_dx, args.start_dy,
                  args.align_tol, args.max_step, args.align_iters))
    common.log("  共 %d 次，数据文件：%s" % (total, args.csv))
    common.log("  轨迹明细：%s" % args.trace_csv)
    common.log("=" * 66)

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
            common.log("[预览] 已打开：绿框=绿色方块，红点=中心，黄十字=画面中心")
            common.log("[交互] 等确认时：画面窗口按 回车/空格 开始、q 跳过；终端按 回车 开始、输入 q 回车 跳过")
            common.log("       按键只认当前有焦点的窗口；Ctrl+C 随时停止")
        common.log("[安全] 机械臂即将动作，手放电源旁；Ctrl+C 随时停止")
        move_to(mc, observation_pose(args), args, "观察位", mode=0)
        if not wait_block_placed(cap, win, "measure"):
            common.log("[取消] 已退出 measure")
            return 1
        scale = calibrate_view(mc, cap, args, cfg, win=win)
        common.log("[起始] 每次对中从观察位偏移 (%+.1f, %+.1f) mm 出发，起始偏置位 x=%.1f y=%.1f"
                   % (args.start_dx, args.start_dy,
                      args.base_x + args.start_dx, args.base_y + args.start_dy))

        trial_id = common.next_trial_id(args.csv)
        for mode in modes:
            for gain in gains:
                if not args.yes:
                    prompt = ("mode=%d(%s) gain=%.2f：确认方块仍在画面中心附近、清场，"
                              "按 回车 开始、输入 q 回车 跳过（画面窗口：回车/空格开始、q跳过）："
                              % (int(mode), MODE_NAMES[int(mode)], float(gain)))
                    status = "mode%d g%.2f  [Enter/Space] start  [q] skip" % (int(mode), float(gain))
                    if not win.wait_confirm(cap, prompt, status):
                        common.log("[跳过] mode=%d gain=%.2f" % (int(mode), float(gain)))
                        continue
                    common.log("[开始] mode=%d(%s) gain=%.2f"
                               % (int(mode), MODE_NAMES[int(mode)], float(gain)))
                for _ in range(int(args.trials)):
                    row = run_one_trial(mc, cap, args, scale, cfg, gain, mode,
                                        trial_id, win=win)
                    common.append_row(args.csv, FIELDS, row)
                    done += 1
                    common.log("[%3d/%3d] mode%d gain %.2f  #%d  %s%s  %s"
                               % (done, total, int(mode), float(gain), trial_id,
                                  "OK " if int(row["success"]) == 1 else "FAIL",
                                  " [%s]" % row.get("failure_mode", "")
                                  if int(row["success"]) != 1 else "",
                                  row.get("notes", "")))
                    trial_id += 1
        common.log("=" * 66)
        common.log("结束：本次记录 %d 次，数据已保存：%s" % (done, args.csv))
        common.log("下一步：python3 -u gain_converge.py analyze --csv %s --trace-csv %s"
                   % (args.csv, args.trace_csv))
        return 0
    except KeyboardInterrupt:
        common.log("\n[中断] 已停止，已完成 %d 次并写入：%s" % (done, args.csv))
        return 130
    except RuntimeError as exc:
        common.log("[错误] %s" % exc)
        return 1
    finally:
        try:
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


# --------------------------------------------------------------------------
# 统计与收敛曲线
# --------------------------------------------------------------------------

def is_truthy(value):
    """
    把 CSV 里的 "1"/"1.0"/"True" 判断为真。

    参数:
        value —— 字符串
    返回:
        bool
    """
    return str(value).strip().lower() in ("1", "1.0", "true", "yes", "y")


def to_float(value):
    """
    把 CSV 值转 float；空值或非法返回 None。

    参数:
        value —— 字符串/数字
    返回:
        float 或 None
    """
    try:
        text = str(value).strip()
        if text == "":
            return None
        return float(text)
    except (TypeError, ValueError):
        return None


def mean(values):
    """
    算术平均；空列表返回 None。

    参数:
        values —— 数值列表
    返回:
        float 或 None
    """
    vals = [float(v) for v in values if v is not None]
    if not vals:
        return None
    return sum(vals) / len(vals)


def std(values):
    """
    样本标准差（n-1）；少于 2 个值返回 None。

    参数:
        values —— 数值列表
    返回:
        float 或 None
    """
    vals = [float(v) for v in values if v is not None]
    if len(vals) < 2:
        return None
    m = sum(vals) / len(vals)
    return math.sqrt(sum((v - m) ** 2 for v in vals) / (len(vals) - 1))


def median(values):
    """
    中位数；空列表返回 None。

    参数:
        values —— 数值列表
    返回:
        float 或 None
    """
    vals = sorted(float(v) for v in values if v is not None)
    n = len(vals)
    if n == 0:
        return None
    if n % 2 == 1:
        return vals[n // 2]
    return 0.5 * (vals[n // 2 - 1] + vals[n // 2])


def load_trial_rows(csv_path):
    """
    读试验汇总 CSV，解析出数值字段。

    参数:
        csv_path —— CSV 路径
    返回:
        字典列表
    异常:
        FileNotFoundError —— 文件不存在
    """
    if not os.path.exists(csv_path):
        raise FileNotFoundError("找不到数据文件：%s\n先运行 measure 采集数据。" % csv_path)
    _, raw = common.read_rows(csv_path)
    out = []
    for r in raw:
        gain = to_float(r.get("gain") or r.get("bias_or_gain_setting"))
        mode = to_float(r.get("mode"))
        if gain is None or mode is None:
            continue
        out.append({
            "trial_id": r.get("trial_id", ""),
            "mode": int(round(mode)),
            "gain": gain,
            "success": is_truthy(r.get("success", "0")),
            "failure_mode": (r.get("failure_mode") or "").strip(),
            "notes": (r.get("notes") or "").strip(),
            "iterations": to_float(r.get("iterations")),
            "moves": to_float(r.get("moves")),
            "conv_time_s": to_float(r.get("conv_time_s")),
            "init_err_px": to_float(r.get("init_err_px")),
            "final_err_px": to_float(r.get("final_err_px")),
            "final_err_mm": to_float(r.get("final_err_mm")),
            "overshoot_px": to_float(r.get("overshoot_px")),
            "max_pos_err_mm": to_float(r.get("max_pos_err_mm")),
            "total_path_mm": to_float(r.get("total_path_mm")),
            "clamped_n": to_float(r.get("clamped_n")),
        })
    return out


def load_trace_rows(csv_path):
    """
    读迭代轨迹 CSV（没有文件时返回空列表，不报错）。

    参数:
        csv_path —— trace CSV 路径
    返回:
        字典列表
    """
    if not os.path.exists(csv_path):
        return []
    _, raw = common.read_rows(csv_path)
    out = []
    for r in raw:
        mode = to_float(r.get("mode"))
        gain = to_float(r.get("gain"))
        it = to_float(r.get("iter"))
        err = to_float(r.get("err_px"))
        if mode is None or gain is None or it is None or err is None:
            continue
        out.append({
            "mode": int(round(mode)), "gain": gain, "iter": int(round(it)),
            "du": to_float(r.get("du")), "dv": to_float(r.get("dv")),
            "err_px": err, "err_mm": to_float(r.get("err_mm")),
            "clamped": to_float(r.get("clamped")),
        })
    return out


def summarize_groups(rows):
    """
    按 (mode, gain) 汇总收敛指标。

    参数:
        rows —— load_trial_rows() 结果
    返回:
        dict: 键 (mode, gain) -> 统计字典
    """
    groups = {}
    for r in rows:
        key = (r["mode"], r["gain"])
        g = groups.setdefault(key, {
            "n": 0, "ok": 0, "iters": [], "times": [], "init": [],
            "final": [], "overshoot": [], "pos_err": [], "path": [],
            "clamped_trials": 0, "fails": {k: 0 for k in FAIL_MODES},
        })
        g["n"] += 1
        if r["success"]:
            g["ok"] += 1
            if r["iterations"] is not None:
                g["iters"].append(r["iterations"])
            if r["conv_time_s"] is not None:
                g["times"].append(r["conv_time_s"])
        else:
            fm = r["failure_mode"] if r["failure_mode"] in FAIL_MODES else FAIL_OTHER
            g["fails"][fm] += 1
        if r["init_err_px"] is not None:
            g["init"].append(r["init_err_px"])
        if r["final_err_px"] is not None:
            g["final"].append(r["final_err_px"])
        if r["overshoot_px"] is not None:
            g["overshoot"].append(r["overshoot_px"])
        if r["max_pos_err_mm"] is not None:
            g["pos_err"].append(r["max_pos_err_mm"])
        if r["total_path_mm"] is not None:
            g["path"].append(r["total_path_mm"])
        if r["clamped_n"] and r["clamped_n"] > 0:
            g["clamped_trials"] += 1
    return groups


def build_curve(trace_rows):
    """
    按 (mode, gain, iter) 汇总平均误差，得到收敛曲线数据。

    参数:
        trace_rows —— load_trace_rows() 结果
    返回:
        list[dict]: mode, gain, iter, n, mean_err_px, std_err_px,
                    mean_abs_du, mean_abs_dv
    """
    buckets = {}
    for r in trace_rows:
        key = (r["mode"], r["gain"], r["iter"])
        b = buckets.setdefault(key, {"err": [], "du": [], "dv": []})
        b["err"].append(r["err_px"])
        if r["du"] is not None:
            b["du"].append(abs(r["du"]))
        if r["dv"] is not None:
            b["dv"].append(abs(r["dv"]))
    curve = []
    for key in sorted(buckets.keys()):
        mode, gain, it = key
        b = buckets[key]
        curve.append({
            "mode": mode, "gain": gain, "iter": it, "n": len(b["err"]),
            "mean_err_px": mean(b["err"]),
            "std_err_px": std(b["err"]),
            "mean_abs_du": mean(b["du"]),
            "mean_abs_dv": mean(b["dv"]),
        })
    return curve


def save_curve_png(curve, path):
    """
    用 matplotlib 画“平均像素误差–迭代次数”收敛曲线并存 PNG（无 matplotlib 时跳过）。

    参数:
        curve —— build_curve() 结果
        path  —— PNG 输出路径
    返回:
        True 已保存 / False 跳过
    """
    if not curve:
        return False
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as exc:
        common.log("[提示] 没有 matplotlib，跳过画图（曲线数据已写入 CSV）：%s" % exc)
        return False
    try:
        groups = {}
        for c in curve:
            groups.setdefault((c["mode"], c["gain"]), []).append(c)
        fig, ax = plt.subplots(figsize=(7.2, 4.6), dpi=150)
        for (mode, gain) in sorted(groups.keys()):
            pts = sorted(groups[(mode, gain)], key=lambda x: x["iter"])
            xs = [p["iter"] for p in pts]
            ys = [p["mean_err_px"] for p in pts]
            ax.plot(xs, ys, marker="o", markersize=4, linewidth=1.6,
                    label="mode %d, gain %.2f" % (mode, gain))
        ax.set_xlabel("iteration")
        ax.set_ylabel("mean pixel error (px)")
        ax.set_title("Visual alignment convergence: error vs iteration")
        ax.grid(True, alpha=0.35)
        ax.legend(fontsize=8)
        fig.tight_layout()
        common.ensure_dir(os.path.dirname(path))
        fig.savefig(path)
        plt.close(fig)
        return True
    except Exception as exc:
        common.log("[提示] 画图失败（曲线数据已写入 CSV）：%s" % exc)
        return False


def cmd_analyze(args):
    """
    analyze：读试验 CSV / trace CSV，输出分组收敛指标、平均收敛曲线数据与报告。

    参数:
        args —— 命令行参数（--csv / --trace-csv）
    返回:
        退出码（0 正常）
    """
    try:
        rows = load_trial_rows(args.csv)
    except FileNotFoundError as exc:
        common.log("[错误] %s" % exc)
        return 1
    if not rows:
        common.log("[错误] 数据文件里没有有效记录：%s" % args.csv)
        return 1
    groups = summarize_groups(rows)
    trace_rows = load_trace_rows(args.trace_csv)
    curve = build_curve(trace_rows)

    lines = []
    lines.append("=" * 78)
    lines.append("课题 10 动得顺：视觉对中增益/mode 收敛实验    数据：%s"
                 % os.path.basename(args.csv))
    lines.append("总记录 %d 行；mode 0=关节插补，1=直线插补" % len(rows))
    lines.append("=" * 78)
    lines.append("")
    lines.append("一、分组收敛指标（成功=在容差内收敛）")
    lines.append("  mode  增益   n   收敛  收敛率   迭代(均值/中位)  用时s   初始px  末误差px  超调px  "
                 "最大到位mm  总路程mm  截断组")
    lines.append("-" * 122)
    summary_rows = []
    for (mode, gain) in sorted(groups.keys()):
        g = groups[(mode, gain)]
        rate = g["ok"] / float(g["n"]) if g["n"] else 0.0
        ok_iters = g["iters"]
        lines.append("  %4d  %4.2f %4d %5d  %6.1f%%  %6.2f / %-6.2f  %6.2f  %6.2f  %7.2f  %6.2f  "
                     "%9.2f  %8.1f  %5d"
                     % (mode, gain, g["n"], g["ok"], 100.0 * rate,
                        mean(ok_iters) or float("nan"),
                        median(ok_iters) if median(ok_iters) is not None else float("nan"),
                        mean(g["times"]) or float("nan"),
                        mean(g["init"]) or float("nan"),
                        mean(g["final"]) or float("nan"),
                        mean(g["overshoot"]) or 0.0,
                        mean(g["pos_err"]) or 0.0,
                        mean(g["path"]) or 0.0,
                        g["clamped_trials"]))
        if g["clamped_trials"] > 0:
            lines.append("         [注意] 有 %d 次出现单步被 max-step 截断，"
                         "前期步长可能各增益相同而掩盖增益差异" % g["clamped_trials"])
        if g["fails"][FAIL_NOT_CONV] or g["fails"][FAIL_LOST] or g["fails"][FAIL_MOVE]:
            lines.append("         失败构成：未收敛 %d / 丢失目标 %d / 移动失败 %d / 其他 %d"
                         % (g["fails"][FAIL_NOT_CONV], g["fails"][FAIL_LOST],
                            g["fails"][FAIL_MOVE], g["fails"][FAIL_OTHER]))
        summary_rows.append((mode, gain, g, rate))
    lines.append("")
    lines.append("二、收敛曲线（每个 mode×增益 在各迭代次数的平均像素误差，单位 px）")
    if not curve:
        lines.append("  （没有 trace 文件或为空：%s，跳过曲线统计）" % args.trace_csv)
    else:
        key_list = sorted(groups.keys())
        max_iter = max(c["iter"] for c in curve)
        by_key = {}
        for c in curve:
            by_key.setdefault((c["mode"], c["gain"]), {})[c["iter"]] = c
        head = "  iter  " + "".join("  mode%d/g%.2f(n)" % (m, g) for m, g in key_list)
        lines.append(head)
        lines.append("-" * len(head))
        for it in range(1, max_iter + 1):
            cells = []
            any_val = False
            for (m, g) in key_list:
                c = by_key.get((m, g), {}).get(it)
                if c is None:
                    cells.append("  %18s" % "-")
                else:
                    any_val = True
                    cells.append("  %10.2f(%2d)" % (c["mean_err_px"], c["n"]))
            if any_val:
                lines.append("  %4d  " % it + "".join(cells))
    lines.append("")
    lines.append("三、怎么读 / 下一步")
    lines.append("  - 收敛曲线看“平均像素误差–迭代次数”：下降越快越顺；曲线越低处趋平越稳。")
    lines.append("  - 增益小：每步修正少 -> 迭代多、收敛时间长，但一般不会超调；")
    lines.append("    增益大：迭代少、用时短，但增益接近/超过 1 容易来回超调（看 超调px 列）。")
    lines.append("  - mode 0（关节插补）与 mode 1（直线插补）对比看：同增益下迭代次数/到位误差/")
    lines.append("    总路程是否不同；路线是否平直看总路程（直线应更接近初始误差）。")
    lines.append("  - 若“截断组 > 0”，说明单步被 --max-step 截断，需加大 --max-step 或减小")
    lines.append("    起始偏置后重测，否则各增益前期走同样远、差异被掩盖。")
    lines.append("  - 画图用 result/gain_converge_curve.csv（mode,gain,iter,mean_err_px...）。")
    lines.append("  - 结论只在测过的增益/mode/起始偏置范围内成立，不要外推。")

    text = "\n".join(lines)
    common.log(text)

    common.ensure_dir(RESULT_DIR)
    out_txt = os.path.join(RESULT_DIR, "gain_converge_report.txt")
    with open(out_txt, "w", encoding="utf-8") as f:
        f.write(text + "\n")

    out_sum = os.path.join(RESULT_DIR, "gain_converge_summary.csv")
    with open(out_sum, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["mode", "gain", "n", "converged_n", "converge_rate",
                    "mean_iter", "median_iter", "mean_conv_time_s",
                    "mean_init_err_px", "mean_final_err_px", "mean_overshoot_px",
                    "mean_max_pos_err_mm", "mean_total_path_mm",
                    "clamped_trials", "not_converged_n", "lost_n", "movefail_n", "other_n"])
        for mode, gain, g, rate in summary_rows:
            w.writerow([mode, common.fmt_num(gain, 2), g["n"], g["ok"],
                        common.fmt_num(rate, 4),
                        common.fmt_num(mean(g["iters"]), 3),
                        common.fmt_num(median(g["iters"]), 3),
                        common.fmt_num(mean(g["times"]), 3),
                        common.fmt_num(mean(g["init"]), 3),
                        common.fmt_num(mean(g["final"]), 3),
                        common.fmt_num(mean(g["overshoot"]), 3),
                        common.fmt_num(mean(g["pos_err"]), 3),
                        common.fmt_num(mean(g["path"]), 3),
                        g["clamped_trials"], g["fails"][FAIL_NOT_CONV],
                        g["fails"][FAIL_LOST], g["fails"][FAIL_MOVE],
                        g["fails"][FAIL_OTHER]])

    out_curve = os.path.join(RESULT_DIR, "gain_converge_curve.csv")
    with open(out_curve, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["mode", "gain", "iter", "n", "mean_err_px", "std_err_px",
                    "mean_abs_du", "mean_abs_dv"])
        for c in curve:
            w.writerow([c["mode"], common.fmt_num(c["gain"], 2), c["iter"], c["n"],
                        common.fmt_num(c["mean_err_px"], 3),
                        common.fmt_num(c["std_err_px"], 3),
                        common.fmt_num(c["mean_abs_du"], 3),
                        common.fmt_num(c["mean_abs_dv"], 3)])

    out_png = os.path.join(RESULT_DIR, "gain_converge_curve.png")
    png_ok = save_curve_png(curve, out_png)

    common.log("[已保存] %s" % out_sum)
    common.log("[已保存] %s" % out_curve)
    if png_ok:
        common.log("[已保存] %s" % out_png)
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


def add_align_args(parser, with_gain=False):
    """
    对中闭环相关参数。

    参数:
        parser   —— argparse 子解析器
        with_gain —— 是否加 --align-gain（probe 用；measure 用 --gains 多档）
    返回:
        无
    """
    parser.add_argument("--start-dx", type=float, default=DEFAULT_START_DX,
                        help="起始偏置 x (mm)，默认 %+.1f" % DEFAULT_START_DX)
    parser.add_argument("--start-dy", type=float, default=DEFAULT_START_DY,
                        help="起始偏置 y (mm)，默认 %+.1f" % DEFAULT_START_DY)
    parser.add_argument("--probe-mm", type=float, default=DEFAULT_PROBE_MM,
                        help="粗测像素比例时移动的毫米数，默认 %.1f" % DEFAULT_PROBE_MM)
    parser.add_argument("--align-tol", type=float, default=DEFAULT_ALIGN_TOL,
                        help="对中容差（像素），默认 %.1f" % DEFAULT_ALIGN_TOL)
    parser.add_argument("--align-iters", type=int, default=DEFAULT_ALIGN_ITERS,
                        help="对中最多迭代次数，默认 %d" % DEFAULT_ALIGN_ITERS)
    parser.add_argument("--max-step", type=float, default=DEFAULT_MAX_STEP,
                        help="对中单次最大修正毫米数，默认 %.1f" % DEFAULT_MAX_STEP)
    if with_gain:
        parser.add_argument("--align-gain", type=float, default=0.8,
                            help="对中步长增益（probe 单次用），默认 0.8")
        parser.add_argument("--mode", type=int, choices=[0, 1], default=1,
                            help="运动模式：0 关节插补 / 1 直线插补，默认 1")


def build_parser():
    """
    构建命令行解析器（probe / measure / analyze）。

    参数:
        无
    返回:
        argparse.ArgumentParser
    """
    parser = argparse.ArgumentParser(
        description="课题 10 动得顺：视觉对中增益/mode 收敛实验（probe / measure / analyze）")
    sub = parser.add_subparsers(dest="cmd")
    sub.required = True

    p_probe = sub.add_parser("probe", help="只做一次对中收敛演示，不写数据、不抓取")
    add_robot_args(p_probe)
    add_cam_args(p_probe)
    add_align_args(p_probe, with_gain=True)

    p_measure = sub.add_parser("measure", help="正式采集：逐 mode×增益×次数写 CSV + trace")
    add_robot_args(p_measure)
    add_cam_args(p_measure)
    add_align_args(p_measure, with_gain=False)
    p_measure.add_argument("--object", default=DEFAULT_OBJECT,
                           help="物体名（写入 object_type），默认 %s" % DEFAULT_OBJECT)
    p_measure.add_argument("--gains", default=DEFAULT_GAINS,
                           help="增益档位，逗号分隔，默认 %s" % DEFAULT_GAINS)
    p_measure.add_argument("--modes", default=DEFAULT_MODES,
                           help="运动模式，逗号分隔：0 关节 / 1 直线，默认 %s" % DEFAULT_MODES)
    p_measure.add_argument("--trials", type=int, default=DEFAULT_TRIALS,
                           help="每个（mode×增益）次数，默认 %d（主线 5–8）" % DEFAULT_TRIALS)
    p_measure.add_argument("--csv", default=DEFAULT_CSV,
                           help="试验汇总 CSV 路径，默认 data/gain_converge.csv")
    p_measure.add_argument("--trace-csv", default=DEFAULT_TRACE_CSV,
                           help="迭代轨迹 CSV 路径，默认 data/gain_converge_trace.csv")
    p_measure.add_argument("--yes", action="store_true", help="不等回车，一口气跑完")

    p_analyze = sub.add_parser("analyze", help="统计收敛指标 + 输出收敛曲线数据/图")
    p_analyze.add_argument("--csv", default=DEFAULT_CSV,
                           help="试验汇总 CSV 路径，默认 data/gain_converge.csv")
    p_analyze.add_argument("--trace-csv", default=DEFAULT_TRACE_CSV,
                           help="迭代轨迹 CSV 路径，默认 data/gain_converge_trace.csv")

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
    if args.cmd == "measure":
        return cmd_measure(args)
    if args.cmd == "analyze":
        return cmd_analyze(args)
    parser.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
