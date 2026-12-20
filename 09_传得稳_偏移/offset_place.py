#!/usr/bin/env python3
"""
课题 09（传得稳）：物体视觉偏移对抓取成功率的影响
========================================================================
一句话:
    相机把绿色方块对准画面中心后，故意让夹爪中心偏离方块 0 / 1 / 3 / 5 mm
    再下降抓取、抬高 60 mm 并保持 2 秒，看不同偏移下能不能抓稳。
    偏移越大，夹爪越偏，越容易夹空或滑落——核心图是“成功率–偏移曲线”。

运行:
    python3 -u offset_place.py inspect                    # 只读检查和试算
    python3 -u offset_place.py observe                    # 实机只到观察位
    python3 -u offset_place.py probe                      # 只检测：对中、夹爪空夹值、偏移方向
    python3 -u offset_place.py measure                    # 正式采集，写 data/runs/批次编号/raw.csv
    python3 -u offset_place.py measure --offsets 0 --trials 8   # 预实验：只做 0 基线 8 次
    python3 -u offset_place.py analyze                    # 统计各偏移成功率 + 失败类型
    Windows 加 --port COM5；相机默认 --cam 0

交互:
    probe / measure 期间有 OpenCV 预览窗口（绿框=绿色方块、红点=中心、黄十字=画面中心）。
    启动后机械臂先到观察位，然后暂停等你放好绿色方块：终端按 回车 继续（画面窗口按
    回车/空格 也可），输入 q 回车 取消；看到方块才会往下走。
    measure 每个物体/偏移前还要再确认：终端按 回车 开始、输入 q 回车 跳过（窗口同上）。
    按键只认当前焦点窗口。

流程（每次试验）:
    观察位 -> 相机对中绿色方块 -> 夹爪中心对准方块 -> 叠加设定偏移
    -> 下降到抓取高度 -> 闭合夹爪 -> 抬高保持 N 秒 -> 判断成功/失败
    -> 放回原处 -> 回观察位

判定:
    夹爪读数方向自动识别：启动时实测张开值、空夹全闭值，判断“越闭合读数变大还是变小”
    （本机实测空夹全闭≈2、张开≈100，越闭合读数越小；夹住方块时停在半路，读数≈24~60）。
    成功 = 夹到物体（闭合读数与空夹全闭值之差 ≥ --contact-margin）且抬高保持 N 秒
    读数没有继续向全闭方向变化超过 --slip-delta（滑落）；
    失败类型 failure_mode：没碰到 / 滑落 / 其他（破损手动记，damage 列）。
    “夹爪值”用 get_gripper_value()，读数 0~100，开合方向以实测为准。

前提:
    1) 机械臂上电、Atom:ok、串口没被别的程序占用；清场，手放电源旁
    2) 绿色方块放在基准位附近（观察位画面中央），光照稳定
    3) --grasp-z 是手指刚好夹住方块时的末端 z（默认 111.7，来自教学演示流程）；
       你的方块高度/桌面不同就手动降到刚好夹住，读 get_coords 的 z 覆盖它
    4) --base-x/--base-y/--rx/--ry/--rz 默认 220/0/180/0/45，与 08 一致；相机斜装就改

输出:
    data/runs/批次编号/raw.csv          原始数据（公共 8 列 + 扩展列）
    result/offset_place_summary.csv 各物体×偏移成功率统计
    result/offset_place_report.txt  分析报告文本
========================================================================
"""
import argparse
from contextlib import ExitStack
import csv
import math
import os
import sys
import time

import numpy as np
import cv2

import common
from lab_control import vision, batch
from lab_control import motion, robot_link, grasp
from lab_control.motion import move_to
from lab_control.gripper import calibrate_gripper, read_gripper

STUDENT_ID = "佳玺"
DEFAULT_OBJECT = "绿色方块"

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")
RESULT_DIR = os.path.join(HERE, "result")
DEFAULT_CSV = os.path.join(DATA_DIR, "offset_place.csv")

# ---------------- 默认位姿与参数 ----------------
DEFAULT_BASE_X = 220.0
DEFAULT_BASE_Y = 0.0
DEFAULT_RX = 180.0
DEFAULT_RY = 0.0
DEFAULT_RZ = 45.0
DEFAULT_OBS_Z = 190.0       # 观察位高度（末端 z），与 08 相同，未超臂展
DEFAULT_GRASP_Z = 111.7     # 夹爪夹住方块时的末端 z（演示抓取流程值）
DEFAULT_LIFT_MM = 60.0      # 抬高多少毫米算“提起”
DEFAULT_HOLD_TIME = 2.0     # 提起后保持多少秒看滑落
DEFAULT_OFFSETS = "0"  # 偏移档位（mm）
DEFAULT_TRIALS = 1         # 每个（物体×偏移）做几次（主线 ≥8–10）
DEFAULT_BIAS_AXIS = "x"     # 偏移加在机械臂哪个水平方向：x 或 y
DEFAULT_PROBE_MM = 8.0      # 粗测“像素↔毫米”和方向时先走的小步长
DEFAULT_ALIGN_TOL = 3.0     # 对中容差（像素），3px ≈ 1.1mm，兼顾机械臂重复精度
DEFAULT_MAX_STEP = 25.0     # 对中时单次最大修正毫米数
DEFAULT_ALIGN_ITERS = 15    # 对中最多迭代次数
DEFAULT_GRIP_SPEED = 35     # 夹爪开合速度 1~100
DEFAULT_CONTACT_MARGIN = 5  # 夹住读数与空夹全闭值至少差这么多才算“夹到”
DEFAULT_SLIP_DELTA = 10     # 保持期间读数向全闭方向变化超过这么多算“滑落”
CAP_FLUSH_SEC = 0.5

EXTRA_COLS = [
    "date", "bias_set_mm", "bias_axis",
    "center_x", "center_y", "cmd_x", "cmd_y",
    "grasp_x", "grasp_y", "grasp_z_cmd", "grasp_z_actual",
    "actual_bias_x", "actual_bias_y",
    "align_u", "align_v", "align_u_err", "align_v_err",
    "lift_mm", "lift_z_actual",
    "grip_empty_value", "grip_close_value", "grip_end_value", "grip_drift",
    "hold_time_s", "failure_mode",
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
    把 "绿色方块,海绵块" 解析成字符串列表。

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
        raise RuntimeError("需使用交互终端或控制台确认")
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

    def __init__(self, title="offset_place - green"):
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
            # 丢弃缓冲里积压的旧帧，画面才跟得上实时（否则越看越延迟、像卡死）
            frame = common.grab_frame(cap, discard=1)
        except Exception:
            return None, (cv2.waitKey(10) & 0xFF)
        det = common.detect_green(frame)
        return det, self.show(frame, det, status)

    def wait_confirm(self, cap, prompt, status=""):
        """
        边刷新实时画面边等确认（每个物体 / 偏移开始前用）。

        参数:
            cap    —— 已打开相机
            prompt —— 终端提示文字（无窗口时回退给 confirm）
            status —— 画面上的提示文字（ASCII）
        返回:
            True 继续 / False 跳过
        说明:
            先打印一次 prompt，再边刷新画面边等确认。按键只对当前有焦点的窗口生效：
            画面窗口里按 回车/空格 开始、q 跳过；终端里按 回车 开始、输入 q 回车 跳过。
            非交互终端拒绝自动确认；Ctrl+C 照常抛给外层停止机械臂。
        """
        if not self.enabled:
            return confirm(prompt)
        if not sys.stdin.isatty():
            raise RuntimeError("需使用交互终端或控制台确认")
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
                c = ch.strip().lower()
                if c == "q":
                    return False
                if ch in ("\r", "\n", " ") or c == "":
                    return True
            time.sleep(0.02)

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
        Windows: 有按键时返回单字符（回车统一成 "\n"），否则返回 None
    说明:
        只做非阻塞轮询，绝不能阻塞窗口刷新循环。
        Linux 必须逐字节 os.read，不能用 sys.stdin.readline()（终端行缓冲下会卡住等回车）；
        Windows 用 msvcrt。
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


def capture_green(cap, settle=0.12, tries=12, stable_px=6.0):
    return vision.stable_capture(cap, common, common.detect_green, time,
                                 CAP_FLUSH_SEC, settle, tries, stable_px)


def start_observation(mc, args):
    """The first target is always the observation pose, never a reset or claw movement."""
    robot_link.prepare_robot(mc)
    if args.cmd != "observe" and read_gripper(mc, retries=3) is None:
        raise RuntimeError("夹爪读数无效，请检查自适应夹爪连接")
    move_to(mc, observation_pose(args), args, "观察位", mode=0, observation=True)


def verify_observation(mc, args):
    return motion.verify_observation(mc, observation_pose(args))


from lab_control.vision import rpy_matrix, tcp_offset_xy





def calibrate_view(mc, cap, args, cfg, win=None):
    return vision.calibrate_view(mc, cap, args, win, capture_green)


def align_over_object(mc, cap, args, scale, cfg, label="对中", win=None):
    return vision.align_over_object(mc, cap, args, scale, cfg, label, win, capture_green)


# --------------------------------------------------------------------------
# 单次试验
# --------------------------------------------------------------------------

def run_one_trial(mc, cap, args, scale, cfg, grip, object_name, offset_mm, trial_id, win=None):
    return grasp.run_one_trial(mc, cap, args, scale, cfg, grip, object_name, offset_mm,
                               trial_id, win, fields=FIELDS, student=STUDENT_ID,
                               align=align_over_object, compensate=tcp_offset_xy, fmt_num=common.fmt_num)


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

def run_probe(mc, cap, win, args, cfg, grip, scale, off_x, off_y):
    ali = align_over_object(mc, cap, args, scale, cfg, label="probe 对中", win=win)
    if ali is None:
        raise RuntimeError("对中未成功，请检查光照、阈值和方块位置")
    cx = ali["pose"][0] + off_x
    cy = ali["pose"][1] + off_y
    common.log("[对中] 当前末端 (%.1f, %.1f, %.1f)，夹爪中心对准方块应为 (%.1f, %.1f)"
               % (ali["pose"][0], ali["pose"][1], ali["pose"][2], cx, cy))
    common.log("[说明] probe 不会下降抓取；offset=%s mm 时夹爪中心再加在 x/y 上（--bias-axis %s）"
               % (args.offsets, args.bias_axis))
    common.log("[提醒] 抓取高度 --grasp-z 当前 %.1f mm：先确认夹爪降到这个 z 时手指正好夹住方块"
               % args.grasp_z)
    if grip is not None:
        common.log("[夹爪] 张开 %.0f / 空夹全闭 %.0f 已记录，measure 会自动再测一次"
                   % (grip["open"], grip["close"]))
    if win.enabled:
        common.log("[预览] 按 回车/空格/q/ESC（或在终端按回车）退出 probe")
        win.preview(cap, "probe OK  Enter/q to exit")
    move_to(mc, observation_pose(args), args, "收尾观察位", mode=0, observation=True)


def run_measure(mc, cap, win, args, cfg, grip, scale, offsets, objects):
    total = len(objects) * len(offsets) * args.trials
    done = 0
    common.log(f"[抓取] {total} 次，抓取高度 {args.grasp_z} mm，抬升 {args.lift_mm} mm")
    for oi, obj in enumerate(objects):
        if not args.run.pending(obj):
            continue
        if not args.yes:
            prompt = ("物体「%s」放好、清场，按 回车 开始、输入 q 回车 跳过"
                      "（画面窗口：回车/空格开始、q跳过）：" % obj)
            status = "object %d/%d  [Enter/Space] start  [q] skip" % (oi + 1, len(objects))
            if not win.wait_confirm(cap, prompt, status):
                common.log("[跳过] 物体 %s" % obj)
                total -= len(offsets) * int(args.trials)
                continue
            common.log("[开始] 物体 %s" % obj)
        for off in offsets:
            if not args.run.pending(obj, off):
                continue
            if not args.yes:
                prompt = ("偏移 %.1f mm：确认方块在画面中央附近，按 回车 开始、输入 q 回车 跳过"
                          "（画面窗口：回车/空格开始、q跳过）：" % off)
                status = "offset %.1fmm  [Enter/Space] start  [q] skip" % off
                if not win.wait_confirm(cap, prompt, status):
                    common.log("[跳过] 偏移 %.1f mm" % off)
                    total -= int(args.trials)
                    continue
                common.log("[开始] 偏移 %.1f mm" % off)
            for k in range(int(args.trials)):
                if not args.run.pending(obj, off, k):
                    continue
                trial_id = args.run.begin(obj, off, k)
                row = run_one_trial(mc, cap, args, scale, cfg, grip,
                                    obj, off, trial_id, win=win)
                args.run.commit(row)
                done += 1
                common.log("[%3d/%3d] %s 偏移 %.1fmm  #%d  %s%s  %s"
                           % (done, total, obj, off, trial_id,
                              "OK " if int(row["success"]) == 1 else "FAIL",
                              " [%s]" % row.get("failure_mode", "") if int(row["success"]) != 1 else "",
                              row.get("notes", "")))
    common.log("=" * 62)
    common.log("结束：本次记录 %d 次，目标路径 %s" % (done, args.csv))



def validate(args):
    if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v, float)):
        raise ValueError("参数必须是有限数值")
    if not 1 <= args.speed <= 100 or not 0 <= args.settle < args.move_timeout:
        raise ValueError("速度或等待参数无效")
    if not 60 <= args.obs_z <= 215:
        raise ValueError("观察高度必须在 60 至 215 mm 之间")
    if args.cmd in ("inspect", "observe"):
        return
    if not 40 <= args.grasp_z <= 180 or args.obs_z <= args.grasp_z + 30:
        raise ValueError("请检查抓取高度 40 至 180 mm，观察位需高出 30 mm 以上")
    if not 1 <= args.grip_speed <= 100 or min(args.align_tol, args.align_gain, args.probe_mm,
                                               args.max_step, args.align_iters) <= 0:
        raise ValueError("夹爪速度或对中参数无效")
    if args.cmd == "measure":
        if args.grasp_z + args.lift_mm > args.obs_z:
            raise ValueError("抬升终点超过观察高度，请检查抓取高度和抬升距离")
        if (args.contact_margin <= 0 or args.trials < 1 or args.lift_mm <= 0 or min(args.hold_time, args.close_wait,
                args.release_wait, args.contact_margin, args.slip_delta) < 0):
            raise ValueError("抓取试验参数无效")


def run_hardware(args):
    return batch.execute(globals(), "09", args, _hardware)


def _hardware(args):
    """Single lifecycle for inspection, observation, alignment and complete trials."""
    try:
        validate(args)
        if args.cmd == "measure":
            offsets, objects = parse_float_list(args.offsets), parse_str_list(args.objects)
            if not all(math.isfinite(v) for v in offsets):
                raise ValueError("偏移必须是有限数值")
        if args.cmd in ("probe", "measure"):
            cfg = common.load_calibration()
            common.log_calibration(cfg)
            off_x, off_y = tcp_offset_xy(cfg, args)
        with robot_link.session(args) as mc:
            if args.cmd == "inspect":
                robot_link.report(mc)
                robot_link.check_ready(mc)
                motion.observation_angles(mc, observation_pose(args))
                common.log("[只读完成] 试算通过，未发送运动指令。仍需核对整个运动范围。")
                return 0
            start_observation(mc, args)
            if args.cmd == "observe":
                common.log("[09 完成] 保持观察位，未打开相机或操作夹爪")
                return 0
            with ExitStack() as cleanup:
                common.log("[09 观察位就绪] 开始打开相机")
                cap = common.open_camera(args.cam)
                cleanup.callback(cap.release)
                win = MeasureView()
                cleanup.callback(win.close)
                if not wait_block_placed(cap, win, args.cmd):
                    raise RuntimeError("操作员取消，未开始空夹标定")
                verify_observation(mc, args)
                grip = calibrate_gripper(mc, args)
                scale = calibrate_view(mc, cap, args, cfg, win=win)
                common.log(f"[偏置] 相机到夹爪补偿 ({off_x:+.1f}, {off_y:+.1f}) mm")
                if args.cmd == "probe":
                    run_probe(mc, cap, win, args, cfg, grip, scale, off_x, off_y)
                else:
                    run_measure(mc, cap, win, args, cfg, grip, scale, offsets, objects)
        return 0
    except KeyboardInterrupt:
        common.log("[中断] 已取消后续动作")
        return 130
    except Exception as exc:
        common.log(f"[09 错误] {exc}")
        return 1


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
            "obj": batch.condition_label(r),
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
    lines.append("=" * 66)
    lines.append("课题 09 传得稳：视觉偏移 vs 抓取成功率    数据：%s" % os.path.basename(args.csv))
    lines.append("总记录 %d 行，涉及物体：%s" % (len(rows), "、".join(objects)))
    lines.append("=" * 66)
    lines.append("")
    summary_rows = []
    lines.append("一、按物体、方向、高度、保持时间及偏移分组")
    for obj in objects:
        lines.append("  【%s】" % obj)
        lines.append("  偏移mm    n    成功   成功率   95%置信区间(Wilson)   没碰到  滑落  破损  其他")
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
    lines.append("  - 比较设定和实测偏移时请核对样本量与置信区间。")
    lines.append("  - 视觉失败和夹空可分别查看原始记录。")
    lines.append("  - 结论只在测过的偏移和物体范围内成立，不要外推。")
    text = "\n".join(lines)
    common.log(text)

    RESULT_DIR = args.result_dir
    common.ensure_dir(RESULT_DIR)
    common.ensure_dir(os.path.dirname(args.csv))
    out_txt = os.path.join(RESULT_DIR, "offset_place_report.txt")
    with open(out_txt, "w", encoding="utf-8") as f:
        f.write(text + "\n")
    out_csv = os.path.join(RESULT_DIR, "offset_place_summary.csv")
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
    port = robot_link.default_port()
    parser.add_argument("--port", default=port,
                        help="串口，默认 %s；Windows 用 COM5 之类" % port)
    parser.add_argument("--baud", type=int, default=robot_link.BAUD, help="波特率，默认 115200")
    parser.add_argument("--speed", type=int, default=10, help="机械臂速度 1~100，默认 10")
    parser.add_argument("--move-timeout", type=float, default=25.0, help="单次移动超时（秒）")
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


def build_parser():
    """
    构建命令行解析器（probe / measure / analyze）。

    参数:
        无
    返回:
        argparse.ArgumentParser
    """
    parser = argparse.ArgumentParser(
        description="课题 09 传得稳：视觉偏移对抓取成功率的影响（probe / measure / analyze）")
    sub = parser.add_subparsers(dest="cmd")
    sub.required = True

    add_robot_args(sub.add_parser("inspect", help="只读诊断和逆解试算，不运动"))
    add_robot_args(sub.add_parser("observe", help="仅到观察位，不打开相机或操作夹爪"))
    p_probe = sub.add_parser("probe", help="只检测：对中、空夹值、像素方向，不抓取")
    add_robot_args(p_probe)
    add_cam_args(p_probe)
    p_probe.add_argument("--probe-mm", type=float, default=DEFAULT_PROBE_MM,
                         help="粗测像素比例时移动的毫米数，默认 %.1f" % DEFAULT_PROBE_MM)
    p_probe.add_argument("--align-tol", type=float, default=DEFAULT_ALIGN_TOL,
                         help="对中容差（像素），默认 %.1f" % DEFAULT_ALIGN_TOL)
    p_probe.add_argument("--align-gain", type=float, default=0.8, help="对中步长增益，默认 0.8")
    p_probe.add_argument("--align-iters", type=int, default=DEFAULT_ALIGN_ITERS,
                         help="对中最多迭代次数，默认 %d" % DEFAULT_ALIGN_ITERS)
    p_probe.add_argument("--max-step", type=float, default=DEFAULT_MAX_STEP, help="对中单步最大毫米数")
    p_probe.add_argument("--grasp-z", type=float, default=DEFAULT_GRASP_Z,
                         help="抓取高度末端 z (mm)，默认 %.1f（仅提示用）" % DEFAULT_GRASP_Z)
    p_probe.add_argument("--grip-speed", type=int, default=DEFAULT_GRIP_SPEED,
                         help="夹爪速度 1~100，默认 %d" % DEFAULT_GRIP_SPEED)
    p_probe.add_argument("--bias-axis", choices=["x", "y"], default=DEFAULT_BIAS_AXIS,
                         help="偏移加在哪个水平轴，默认 %s" % DEFAULT_BIAS_AXIS)
    p_probe.add_argument("--offsets", default=DEFAULT_OFFSETS, help="仅打印提示用")

    p_measure = sub.add_parser("measure", help="正式采集：抓取-抬高保持-判断，逐行写 CSV")
    add_robot_args(p_measure)
    add_cam_args(p_measure)
    p_measure.add_argument("--objects", default=DEFAULT_OBJECT,
                           help="物体名，逗号分隔，默认 %s" % DEFAULT_OBJECT)
    p_measure.add_argument("--offsets", default=DEFAULT_OFFSETS,
                           help="偏移档位 mm，逗号分隔，默认 %s" % DEFAULT_OFFSETS)
    p_measure.add_argument("--trials", type=int, default=DEFAULT_TRIALS,
                           help="每个（物体×偏移）次数，默认 %d（主线 ≥8）" % DEFAULT_TRIALS)
    p_measure.add_argument("--csv", default=DEFAULT_CSV,
                           help="批次默认独立存储，可指定 CSV 文件")
    p_measure.add_argument("--grasp-z", type=float, default=DEFAULT_GRASP_Z,
                           help="夹爪夹住方块时的末端 z (mm)，默认 %.1f；不对会夹空或撞桌"
                                % DEFAULT_GRASP_Z)
    p_measure.add_argument("--lift-mm", type=float, default=DEFAULT_LIFT_MM,
                           help="抓取后抬高多少毫米，默认 %.0f" % DEFAULT_LIFT_MM)
    p_measure.add_argument("--hold-time", type=float, default=DEFAULT_HOLD_TIME,
                           help="提起后保持多少秒，默认 %.1f" % DEFAULT_HOLD_TIME)
    p_measure.add_argument("--bias-axis", choices=["x", "y"], default=DEFAULT_BIAS_AXIS,
                           help="偏移加在哪个水平轴，默认 %s" % DEFAULT_BIAS_AXIS)
    p_measure.add_argument("--probe-mm", type=float, default=DEFAULT_PROBE_MM,
                           help="粗测像素比例时移动的毫米数")
    p_measure.add_argument("--align-tol", type=float, default=DEFAULT_ALIGN_TOL,
                           help="对中容差（像素），默认 %.1f" % DEFAULT_ALIGN_TOL)
    p_measure.add_argument("--align-gain", type=float, default=0.8, help="对中步长增益")
    p_measure.add_argument("--align-iters", type=int, default=DEFAULT_ALIGN_ITERS,
                           help="对中最多迭代次数，默认 %d" % DEFAULT_ALIGN_ITERS)
    p_measure.add_argument("--max-step", type=float, default=DEFAULT_MAX_STEP,
                           help="对中单步最大毫米数")
    p_measure.add_argument("--grip-speed", type=int, default=DEFAULT_GRIP_SPEED,
                           help="夹爪开合速度 1~100，默认 %d" % DEFAULT_GRIP_SPEED)
    p_measure.add_argument("--close-wait", type=float, default=1.2,
                           help="夹爪闭合后等待读数时间（秒），默认 1.2")
    p_measure.add_argument("--release-wait", type=float, default=1.0,
                           help="放回张开夹爪后等待时间（秒），默认 1.0")
    p_measure.add_argument("--contact-margin", type=float, default=DEFAULT_CONTACT_MARGIN,
                           help="夹住读数与空夹全闭值至少差多少算夹到，默认 %.0f" % DEFAULT_CONTACT_MARGIN)
    p_measure.add_argument("--slip-delta", type=float, default=DEFAULT_SLIP_DELTA,
                           help="保持期间读数向全闭方向变化多少算滑落，默认 %.0f" % DEFAULT_SLIP_DELTA)
    p_measure.add_argument("--yes", action="store_true", help="不等回车，一口气跑完")

    p_analyze = sub.add_parser("analyze", help="统计各物体×偏移成功率和失败类型")
    p_analyze.add_argument("--csv", default=DEFAULT_CSV,
                           help="批次默认独立存储，可指定 CSV 文件")

    batch.options(sub)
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
    return run_hardware(args)


if __name__ == "__main__":
    sys.exit(main())
