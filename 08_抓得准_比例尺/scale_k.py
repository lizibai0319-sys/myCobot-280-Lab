#!/usr/bin/env python3
"""
课题 08（抓得准）：多高度比例尺 k 测量（眼在手上）
========================================================================
一句话:
    相机装在机械臂末端，手越高离桌面越远，1 个像素代表的毫米就越多。
    本程序把末端放到 50 / 80 / 110 / 140 mm 四个高度，每个高度沿 X、Y
    各走一段已知毫米数（编码器读真值），看绿色方块在图像里移动了多少
    像素，算出比例尺:
        k = 实际移动毫米 / 图像移动像素   (mm/px)

坐标约定:
    图像坐标系：u = 横向/列索引（向右为正），v = 纵向/行索引（向下为正）；
        OpenCV 像素索引是 img[v, u]，detect_green 返回的 (u, v) 即 (列, 行)。
    相机光学系：Xc 沿 u 向右、Yc 沿 v 向下、Zc 沿光轴向前（OpenCV 约定）。
    本机默认安装/姿态（rx/ry/rz=180/0/45）下光轴朝下，Xc≈-Y_base、Yc≈-X_base，
    所以基座 +X 移动对应图像 v 方向，基座 +Y 移动对应图像 u 方向
    （即 --x-image-axis 默认 v、--y-image-axis 默认 u，不是 X↔u、Y↔v）。

运行:
    python3 -u scale_k.py probe                  # 只看相机+检测，不动机械臂
    python3 -u scale_k.py probe --move           # 先自动移到观察位，再预览（推荐）
    python3 -u scale_k.py measure                # 正式测量，追加写 data/scale_k.csv
    python3 -u scale_k.py measure --trials 4     # 预实验（每方向 4 次）
    python3 -u scale_k.py analyze                # 读 CSV：每高度 k 均值、拟合、对比
    Windows 上运行加 --port COM5（串口号看设备管理器），相机默认 --cam 0
    measure 期间常驻 OpenCV 预览窗口（画面 + 绿色方块框/中心点 + 当前进度）；
    等确认时实时刷新：窗口里按 回车/空格 开始、q 跳过（终端按回车同样有效）；
    无图形界面时自动降级为无窗口测量。
    说明: measure 启动后自己用关节运动走到观察位（默认 [220, 0, 190, 180, 0, 45]，
          即“最高一档高度 + 10mm”，从任意/折叠姿态都行），结束时也抬回观察位。

前提:
    1) 绿色方块固定在基准面上，放在相机画面中央附近，光照稳定
    2) 机械臂上电、Atom:ok、串口没被别的程序占用
    3) 相机装在末端，夹爪张开不挡视线

风险:
    measure 会让机械臂实际运动。先清场、手放电源旁。
    --table-z 是“方块所在平面（桌面/方块顶）在末端坐标里的 z”，默认 0.0
    （机械臂底座坐桌面上时，方块顶面大约就在 z≈0）。若你的摆放不同（加垫板、
    机械臂倒装等），把夹爪慢慢降到刚好碰到方块顶面，读 get_coords 的 z 填进去。
    这个值不对，高度就不是你以为的高度，太高还会超出臂展导致“未到位”。

输出:
    data/scale_k.csv            原始数据（公共 8 列 + 扩展列，一行 = 一次移动）
    data/scale_k_frames/*.jpg   可选：每次移动前后带框的图（加 --save-images）
    result/scale_k_summary.csv  各高度各方向 k 的统计
    result/scale_k_report.txt   分析报告文本
========================================================================
"""
import argparse
import csv
import os
import sys
import time

import numpy as np
import cv2

import common

STUDENT_ID = "翔宇"
DEFAULT_OBJECT = "绿色方块"

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "data")
RESULT_DIR = os.path.join(HERE, "result")
DEFAULT_CSV = os.path.join(DATA_DIR, "scale_k.csv")
FRAME_DIR = os.path.join(DATA_DIR, "scale_k_frames")

# ---------------- 机械臂默认位姿（和你的机械臂摆放不一致时用命令行覆盖） ----------------
DEFAULT_BASE_X = 220.0     # 观察基准位 x (mm)
DEFAULT_BASE_Y = 0.0       # 观察基准位 y (mm)
DEFAULT_RX = 180.0         # 固定姿态 rx/ry/rz (度)
DEFAULT_RY = 0.0
DEFAULT_RZ = 45.0
DEFAULT_TABLE_Z = 0.0      # 方块所在平面（桌面/方块顶）的末端 z (mm)；底座坐桌面时约 0
DEFAULT_HEIGHTS = "90,120,150,180"     # 高度档位（相对该平面，mm），上限别超过臂展（约 210）
DEFAULT_PX_LIST = "40,60,80,100,120,140"   # 计划覆盖的像素偏移幅值
DEFAULT_TRIALS = 12        # 每个高度、每个方向做几次（主线 ≥8）
DEFAULT_PROBE_MM = 8.0     # 粗测比例尺时先走的小步长 (mm)
DEFAULT_MIN_SHIFT = 10.0   # 像素变化小于这个值算测量失败
DEFAULT_MAX_STEP_MM = 40.0  # 单次最大水平移动 (mm)，防止高高度时超出臂展/画面
OBS_MARGIN_MM = 10.0        # 观察位比最高一档再高 10mm（开始/收尾都停这里）
CAP_FLUSH_SEC = 0.5         # 每次拍照前先连续抓帧排空相机缓冲的时间（防止画面慢一拍）

# 扩展列（接在公共 8 列后面）
EXTRA_COLS = [
    "axis", "step_mm", "z_tcp_actual",
    "u0", "v0", "u1", "v1",
    "delta_u", "delta_v", "delta_x", "delta_y",
    "k_u", "k_v", "k_mm_per_px", "ground_truth_source",
]
FIELDS = common.COMMON_COLS + EXTRA_COLS

AXIS_TEXT = {
    "X": "X 移动",
    "Y": "Y 移动",
}


# --------------------------------------------------------------------------
# 参数与工具
# --------------------------------------------------------------------------

def parse_float_list(text):
    """
    把 "50,80,110,140" 这样的文本解析成浮点数列表（也接受中文逗号）。

    参数:
        text —— 逗号分隔的数字字符串
    返回:
        浮点数列表
    异常:
        ValueError —— 解析不出数字
    """
    values = []
    for part in str(text).replace("，", ",").split(","):
        part = part.strip()
        if part:
            values.append(float(part))
    if not values:
        raise ValueError("列表不能为空")
    return values


def pose_at(x, y, z, args):
    """
    拼出 [x, y, z, rx, ry, rz] 目标坐标。

    参数:
        x, y, z —— 末端位置 (mm)
        args    —— 命令行参数（提供固定姿态 rx/ry/rz）
    返回:
        6 元素列表
    """
    return [float(x), float(y), float(z), float(args.rx), float(args.ry), float(args.rz)]


def observation_pose(args):
    """
    拼出“观察位”坐标：基准位 XY + 姿态，高度 = 最高一档高度 + OBS_MARGIN_MM。

    参数:
        args —— 命令行参数；缺少 base_x/base_y/rx/ry/rz/table_z/heights 时用默认值
    返回:
        6 元素列表 [x, y, z, rx, ry, rz]
    说明:
        默认参数下为 [220, 0, 190.0, 180, 0, 45]（基准面上方 190 mm，未超臂展），
        开始/收尾都停这里，再逐档上下。别把观察位固定在太高（如 z>210）会够不着。
    """
    base_x = getattr(args, "base_x", DEFAULT_BASE_X)
    base_y = getattr(args, "base_y", DEFAULT_BASE_Y)
    table_z = getattr(args, "table_z", DEFAULT_TABLE_Z)
    rx = getattr(args, "rx", DEFAULT_RX)
    ry = getattr(args, "ry", DEFAULT_RY)
    rz = getattr(args, "rz", DEFAULT_RZ)
    heights = getattr(args, "heights", DEFAULT_HEIGHTS)
    try:
        hs = parse_float_list(heights) if isinstance(heights, str) else list(heights)
    except ValueError:
        hs = parse_float_list(DEFAULT_HEIGHTS)
    top_h = max(hs) if hs else max(parse_float_list(DEFAULT_HEIGHTS))
    return [float(base_x), float(base_y), float(table_z + top_h + OBS_MARGIN_MM),
            float(rx), float(ry), float(rz)]


def move_to_observation(mc, args, label="观察位"):
    """
    用关节运动（mode=0）把机械臂送到观察位，并核对是否真的到位。

    参数:
        mc    —— 已连接的 MyCobot280
        args  —— 命令行参数（speed/settle/move_timeout 缺省用默认）
        label —— 日志前缀
    返回:
        到位后的实际坐标；读不到返回 None
    说明:
        从任意姿态（含折叠归零位）出发都先用 mode=0 关节插补，避免直线插补
        从远处到观察位时 IK 不可达；未精确到位只告警不退出，后面每个高度
        仍会用绝对坐标自己核对。
    """
    obs = observation_pose(args)
    speed = min(int(getattr(args, "speed", 30)), 30)
    timeout = max(float(getattr(args, "move_timeout", 15.0)), 10.0)
    settle = float(getattr(args, "settle", 0.5))
    common.log("[%s] 移动机械臂到 x=%.1f y=%.1f z=%.1f 姿态 (%.0f, %.0f, %.0f)…"
               % (label, obs[0], obs[1], obs[2], obs[3], obs[4], obs[5]))
    try:
        ok = common.move_coords(mc, obs, speed, 0, timeout)
    except Exception as exc:
        common.log("[警告] %s 移动出错：%s" % (label, exc))
        ok = 0
    time.sleep(settle)
    try:
        actual = common.read_coords(mc)
    except Exception as exc:
        common.log("[警告] %s 后读坐标失败：%s" % (label, exc))
        return None
    pos_err, ang_err = common.pose_error(actual, obs)
    if ok and pos_err <= 5.0 and ang_err <= 3.0:
        common.log("[%s] 到位：实际 (%.1f, %.1f, %.1f)，误差 %.1fmm / %.1f°"
                   % (label, actual[0], actual[1], actual[2], pos_err, ang_err))
    else:
        common.log("[警告] %s 未精确到位：目标 (%.1f, %.1f, %.1f) 实际 (%.1f, %.1f, %.1f)，"
                   "差 %.1fmm / %.1f°（后面每个高度会再按绝对坐标核对）"
                   % (label, obs[0], obs[1], obs[2], actual[0], actual[1], actual[2],
                      pos_err, ang_err))
    return actual


def move_with_retry(mc, target, args, label, tries=2):
    """
    直线移动到目标，失败时重试；仍失败再退一步用关节运动（mode=0）试一次。

    参数:
        mc     —— MyCobot280
        target —— [x, y, z, rx, ry, rz]
        args   —— 命令行参数（speed/settle/move_timeout）
        label  —— 日志前缀（如 "高度 80mm" / "trial 7"）
        tries  —— 直线运动尝试次数
    返回:
        (是否到位 bool, 实际坐标 或 None, 最后错误码)
    说明:
        单次直线移动偶尔会被固件拒绝/中断（例如刚从极限位置起步），
        重试一次即可；再不行用关节运动兜底。
    """
    last_err = None
    for attempt in range(1, max(1, int(tries)) + 1):
        try:
            ok = common.move_coords(mc, target, args.speed, 1, args.move_timeout)
        except Exception as exc:
            common.log("[%s] 第 %d 次移动异常：%s" % (label, attempt, exc))
            ok = 0
        time.sleep(args.settle)
        try:
            actual = common.read_coords(mc)
        except Exception:
            actual = None
        if actual is not None:
            pos_err, ang_err = common.pose_error(actual, target)
            if ok and pos_err <= 5.0 and ang_err <= 3.0:
                return True, actual, None
        try:
            last_err = mc.get_error_information()
        except Exception:
            last_err = None
        common.log("[%s] 第 %d 次直线移动未到位（错误码 %s），重试…"
                   % (label, attempt, last_err))
    try:
        ok = common.move_coords(mc, target, args.speed, 0, max(args.move_timeout, 10.0))
        time.sleep(args.settle)
        actual = common.read_coords(mc)
    except Exception:
        return False, None, last_err
    pos_err, ang_err = common.pose_error(actual, target)
    if ok and pos_err <= 5.0 and ang_err <= 3.0:
        common.log("[%s] 直线未到位，改用关节运动后到位" % label)
        return True, actual, None
    return False, actual, last_err


def confirm(prompt):
    """
    等待回车确认；输入 q 返回 False（跳过当前高度）。非交互终端直接通过。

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
# measure 实时预览窗口
# --------------------------------------------------------------------------

class MeasureView:
    """
    measure 期间的常驻预览窗口：实时画面 + 绿色方块边框/中心点 + 进度文字。

    参数:
        title —— 窗口标题（只用 ASCII，cv2 不能显示中文）
    说明:
        无图形界面时创建失败，自动降级为无窗口测量（各方法变空操作）；
        窗口被 × 关掉后，下次 show 会自动重建。
    """

    def __init__(self, title="measure - green (Enter next, q skip)"):
        self.title = title
        self.enabled = False
        try:
            cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self.title, common.CAM_W, common.CAM_H)
            self.enabled = True
        except cv2.error as exc:
            common.log("[提示] 无法打开预览窗口（%s），继续无窗口测量" % exc)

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
            # 窗口被关掉（点了 ×）：重建后重试一次；不行就降级无窗口
            try:
                cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(self.title, common.CAM_W, common.CAM_H)
                cv2.imshow(self.title, img)
            except cv2.error:
                self.enabled = False
                common.log("[提示] 预览窗口已不可用，继续无窗口测量")
                return 255
        return cv2.waitKey(1) & 0xFF

    def pump(self, cap, status=""):
        """
        抓一帧、检测绿色方块并刷新窗口（等待确认时保持画面实时）。

        参数:
            cap    —— 已打开相机
            status —— 状态文字（ASCII）
        返回:
            (det, key)：det 为检测结果或 None；key 为窗口按键码（无按键 255）
        """
        if not self.enabled:
            return None, 255
        try:
            frame = common.grab_frame(cap, discard=0)
        except Exception:
            # 取图失败也要泵一下窗口事件，避免按键无响应
            return None, (cv2.waitKey(1) & 0xFF)
        det = common.detect_green(frame)
        return det, self.show(frame, det, status)

    def wait_confirm(self, cap, prompt, status=""):
        """
        边刷新实时画面边等确认（每个高度开始时用）。

        参数:
            cap    —— 已打开相机
            prompt —— 终端提示文字（无窗口时回退给 confirm）
            status —— 画面上的提示文字（ASCII）
        返回:
            True 继续 / False 跳过
        说明:
            先打印一次 prompt，再边刷新画面边等确认。按键只对当前有焦点的窗口生效：
            画面窗口里按 回车/空格 开始、q 跳过；终端里按 回车 开始、输入 q 回车 跳过。
            非交互终端直接通过；Ctrl+C 照常抛给外层停止机械臂。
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


def _poll_stdin():
    """
    非阻塞查看终端是否有输入（配合窗口刷新，避免 input() 卡住画面）。

    返回:
        有输入时返回读到的字符或一行（可能带换行）；没有返回 None
    说明:
        Windows 用 msvcrt，Linux/WSL 用 select + readline；只用于轮询。
    """
    if hasattr(sys.stdin, "read_gui_key"):
        return None  # GUI 按键由预览窗口读取，避免抢读停止请求
    if os.name == "nt":
        try:
            import msvcrt
            if msvcrt.kbhit():
                ch = msvcrt.getwch()
                return "\n" if ch in ("\r", "\n") else ch
        except Exception:
            return None
        return None
    try:
        import select
        ready, _, _ = select.select([sys.stdin], [], [], 0)
    except Exception:
        return None
    if ready:
        try:
            return sys.stdin.readline()
        except Exception:
            return None
    return None


def capture_green(cap, settle=0.12, tries=5, stable_px=3.0):
    """
    抓一帧“新鲜且稳定”的画面并检测绿色方块。

    参数:
        cap      —— 已打开的相机
        settle   —— 两次取图之间间隔（秒）
        tries    —— 最多取几次图来确认稳定
        stable_px—— 连续两帧检测中心差小于这个值（像素）才算稳定
    返回:
        (frame, det)；det 为 None 表示没检测到
    说明:
        先连续抓帧 CAP_FLUSH_SEC 秒把缓冲里的旧帧排空（相机画面常比机械臂慢一拍，
        只丢 2 帧不够，会拍到上一帧位置导致 k 乱跳）；再连拍两帧，
        检测中心基本不动才返回，否则继续排空重试。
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


def image_axis_of(axis, args):
    """
    某个机械臂移动轴在图像里主要对应哪个方向。

    参数:
        axis —— "X" 或 "Y"
        args —— 命令行参数（--x-image-axis / --y-image-axis）
    返回:
        "u" 或 "v"
    """
    return args.x_image_axis if axis == "X" else args.y_image_axis


def make_plan(px_list, trials):
    """
    生成每次移动的 (目标像素幅值, 方向符号) 序列。

    参数:
        px_list —— 像素幅值列表，如 [40, 60, 80, 100, 120, 140]
        trials  —— 每个高度每个方向做几次
    返回:
        [(px_target, sign), ...]，sign = +1 / -1
    说明:
        按"正、反、正、反"交替；同一幅值正好一正一反。
        12 次 = 6 个幅值 × 正反各一次；预实验 4 次 = 40/60 各正反一次。
    """
    plan = []
    n = len(px_list)
    for i in range(int(trials)):
        px = px_list[(i // 2) % n]
        sign = 1 if (i % 2 == 0) else -1
        plan.append((px, sign))
    return plan


# --------------------------------------------------------------------------
# 粗测比例尺（决定每次移动多少毫米）
# --------------------------------------------------------------------------

def rough_scale(mc, cap, args, height, view=None):
    """
    在某个高度先小走一步，粗测当前比例尺，用来把"目标像素幅值"换算成毫米步长。

    参数:
        mc     —— MyCobot280 实例
        cap    —— 已打开相机
        args   —— 命令行参数
        height —— 高度档位 (mm)
        view   —— MeasureView 或 None（有则同步刷新预览窗口）
    返回:
        粗测 k (mm/px)；失败或方向与设定不符返回 None
    说明:
        先走 +probe_mm，测不到再试 -probe_mm；每次测完都回到基准位。
        结果只用来给后续正式测量定步长，不写进 CSV。
        图像 u 横向/列、v 纵向/行；本机默认安装下基座 +X ↔ 图像 v、+Y ↔ 图像 u；
        cfg_col 取 args.x_image_axis（默认 "v"），shift_cfg 是 X 移动在对应图像轴上的变化。
    """
    z_cmd = args.table_z + height
    base_pose = pose_at(args.base_x, args.base_y, z_cmd, args)
    ok_base, coords0, _ = move_with_retry(mc, base_pose, args, "粗测 %.0fmm 基准位" % height, tries=1)
    if not ok_base or coords0 is None:
        return None

    frame0, det0 = capture_green(cap)
    if view is not None:
        view.show(frame0, det0, "rough h=%.0fmm  base" % height)
    if det0 is None:
        return None

    cfg_col = getattr(args, "x_image_axis", "v")
    other_col = "u" if cfg_col == "v" else "v"

    for sign in (+1, -1):
        target = pose_at(coords0[0] + sign * args.probe_mm, coords0[1], z_cmd, args)
        ok_p, _, _ = move_with_retry(
            mc, target, args, "粗测 %+0.1fmm" % (sign * args.probe_mm), tries=1)
        if not ok_p:
            continue
        frame1, det1 = capture_green(cap)
        if view is not None:
            view.show(frame1, det1, "rough h=%.0fmm  step %+0.1fmm" % (height, sign * args.probe_mm))
        # 先回基准位，再判断测没测到
        move_with_retry(mc, base_pose, args, "粗测回基准位", tries=1)
        if det1 is None:
            continue

        du = det1["u"] - det0["u"]
        dv = det1["v"] - det0["v"]
        shift_cfg = du if cfg_col == "u" else dv
        shift_other = dv if cfg_col == "u" else du

        # 设定方向几乎没动、另一个方向动得很多 → 相机朝向与默认不同，直接停下让老师改参数
        if (abs(shift_cfg) < 5.0
                and abs(shift_other) > 3.0 * abs(shift_cfg) + 3.0):
            common.log("[方向不符] X 移动时图像 %s 方向几乎没变（du=%.1f, dv=%.1f），"
                       "与 --x-image-axis %s 不符。\n"
                       "            请改用 --x-image-axis %s --y-image-axis %s 重跑。"
                       % (cfg_col, du, dv, cfg_col, other_col, cfg_col))
            return None

        if abs(shift_cfg) >= 10.0:
            return args.probe_mm / abs(shift_cfg)
    return None


# --------------------------------------------------------------------------
# 一次测量
# --------------------------------------------------------------------------

def run_one_trial(mc, cap, args, height, trial_id, axis, px_target, sign, step_mm, view=None):
    """
    完成一次「回基准位 -> 检测 -> 移动已知毫米 -> 检测 -> 算 k」。

    参数:
        mc        —— MyCobot280 实例
        cap       —— 已打开相机
        args      —— 命令行参数
        height    —— 当前高度档位 (mm，相对桌面)
        trial_id  —— 试验编号
        axis      —— "X" 或 "Y"
        px_target —— 计划的像素幅值（只用于记录/显示，实际以测得为准）
        sign      —— +1 / -1 移动方向
        step_mm   —— 本次移动的毫米数（正数）
        view      —— MeasureView 或 None（有则拍照后刷新预览窗口）
    返回:
        (row 字典, 是否合格 bool)
    """
    z_cmd = args.table_z + height
    base_pose = pose_at(args.base_x, args.base_y, z_cmd, args)

    row = dict((k, "") for k in FIELDS)
    row["trial_id"] = trial_id
    row["student_id"] = args.student
    row["object_type"] = args.object
    row["height_z"] = common.fmt_num(height, 1)
    row["bias_or_gain_setting"] = common.fmt_num(height, 1)
    row["success"] = 0
    row["damage"] = 0
    row["axis"] = axis
    row["ground_truth_source"] = "encoder"

    notes = []

    # 1) 回基准位，读坐标 + 看绿色方块
    ok_base, coords0, err_base = move_with_retry(
        mc, base_pose, args, "trial %d 回基准位" % trial_id, tries=1)
    if not ok_base or coords0 is None:
        row["notes"] = "回基准位未到位（错误码 %s）" % err_base
        return row, False
    frame0, det0 = capture_green(cap)
    if view is not None:
        view.show(frame0, det0, "h=%.0fmm trial %d  %s %+0.1fmm  base"
                  % (height, trial_id, axis, sign * step_mm))

    dx_cmd = sign * step_mm if axis == "X" else 0.0
    dy_cmd = sign * step_mm if axis == "Y" else 0.0
    row["step_mm"] = common.fmt_num(dx_cmd + dy_cmd, 2)
    row["z_tcp_actual"] = common.fmt_num(coords0[2], 2)

    # 2) 走已知毫米数
    target = pose_at(coords0[0] + dx_cmd, coords0[1] + dy_cmd, z_cmd, args)
    ok_step, _, err_step = move_with_retry(
        mc, target, args, "trial %d 移动" % trial_id, tries=1)
    result = 1 if ok_step else 0
    if result == 0 and not notes:
        notes.append("移动未到位（错误码 %s）" % err_step)
    try:
        coords1 = common.read_coords(mc)
    except Exception as exc:
        row["notes"] = "移动后读坐标失败:%s" % exc
        return row, False
    frame1, det1 = capture_green(cap)
    if view is not None:
        view.show(frame1, det1, "h=%.0fmm trial %d  %s %+0.1fmm  moved"
                  % (height, trial_id, axis, sign * step_mm))

    try:
        err = mc.get_error_information()
    except Exception:
        err = None

    delta_x = coords1[0] - coords0[0]
    delta_y = coords1[1] - coords0[1]
    row["delta_x"] = common.fmt_num(delta_x, 3)
    row["delta_y"] = common.fmt_num(delta_y, 3)

    # 3) 算 k
    ok = True
    if det0 is None or det1 is None:
        ok = False
        if det0 is None:
            notes.append("检测失败(移动前)")
        if det1 is None:
            notes.append("检测失败(移动后)")
    else:
        du = det1["u"] - det0["u"]
        dv = det1["v"] - det0["v"]
        row["u0"] = common.fmt_num(det0["u"], 2)
        row["v0"] = common.fmt_num(det0["v"], 2)
        row["u1"] = common.fmt_num(det1["u"], 2)
        row["v1"] = common.fmt_num(det1["v"], 2)
        row["delta_u"] = common.fmt_num(du, 2)
        row["delta_v"] = common.fmt_num(dv, 2)

        image_col = image_axis_of(axis, args)
        px_shift = du if image_col == "u" else dv
        moved = delta_x if axis == "X" else delta_y

        if abs(px_shift) < args.min_shift:
            ok = False
            notes.append("像素变化太小(%.1f px)" % px_shift)
        elif abs(moved) < 0.5 * step_mm:
            ok = False
            notes.append("机械臂位移不足(%.2f mm)" % moved)
        else:
            k_value = abs(moved / px_shift)
            row["k_mm_per_px"] = common.fmt_num(k_value, 5)
            if image_col == "u":
                row["k_u"] = common.fmt_num(k_value, 5)
            else:
                row["k_v"] = common.fmt_num(k_value, 5)
            diff = abs(moved) - step_mm
            if abs(diff) > max(3.0, 0.25 * step_mm):
                notes.append("设定%.1f实际%.1f差%.1fmm" % (step_mm, abs(moved), diff))

    if err not in (0, "0", None):
        ok = False
        notes.append("错误码%s" % err)

    row["success"] = 1 if ok else 0

    # 4) 可选：保存前后带检测框的图，供课后核对
    if args.save_images:
        common.ensure_dir(FRAME_DIR)
        tag = "h%03d_t%03d_%s_%s" % (int(round(height)), trial_id, axis, "p" if sign > 0 else "m")
        try:
            # Windows 下 cv2.imwrite 不支持中文路径，改用 imencode + tofile
            for prefix, img in (
                ("before_", common.draw_detection(frame0.copy(), det0)),
                ("after_", common.draw_detection(frame1.copy(), det1)),
            ):
                out_path = os.path.join(FRAME_DIR, prefix + tag + ".jpg")
                ok_enc, buf = cv2.imencode(".jpg", img)
                if not ok_enc:
                    raise RuntimeError("图像编码失败: %s" % out_path)
                buf.tofile(out_path)
        except Exception as exc:
            notes.append("存图失败:%s" % exc)

    row["notes"] = "；".join(notes)
    return row, ok


# --------------------------------------------------------------------------
# 三个子命令
# --------------------------------------------------------------------------

def open_optional_gripper(mc):
    """仅相机配置不会发送夹爪动作。"""
    try:
        value = mc.get_gripper_value()
        if type(value) is not int or not 0 <= value <= 100:
            common.log("[提示] 夹爪读数无效，跳过张爪，继续相机实验。")
            return
        mc.set_gripper_state(0, 50)
        time.sleep(0.5)
    except Exception as exc:
        common.log("[提示] 跳过可选夹爪操作：%s" % exc)


def cmd_probe(args):
    """
    probe 子命令：看相机和绿色方块检测；加 --move 会先把机械臂自动移到观察位。

    参数:
        args —— 命令行参数（--cam，--mask，--move，--port/--baud/--speed）
    返回:
        退出码（0 正常）
    """
    try:
        common.log_calibration(common.load_calibration())
    except (FileNotFoundError, ValueError) as exc:
        common.log("[错误] %s" % exc)
        return 1
    if getattr(args, "move", False):
        # 先把机械臂（从任意姿态）用关节运动送到观察位，再开相机看画面
        try:
            mc = common.connect_robot(args.port, args.baud)
            common.prepare_robot(mc)
            open_optional_gripper(mc)
            move_to_observation(mc, args, label="观察位")
        except Exception as exc:
            common.log("[错误] 连机械臂/移到观察位失败：%s（去掉 --move 可只看相机）" % exc)
            return 1
    cap = common.open_camera(args.cam)
    common.log("probe：按 q 或 ESC 退出。")
    common.log("把绿色方块放在画面中央附近，看红点是否稳定、黄十字是否在绿色方块附近。")
    win = "probe - green (q to quit)"
    try:
        while True:
            frame = common.grab_frame(cap, discard=0)
            mask = common.green_mask(frame) if args.mask else None
            det = common.detect_green(frame)
            common.draw_detection(frame, det)
            try:
                cv2.imshow(win, frame)
                if mask is not None:
                    cv2.imshow("mask (white = green)", mask)
            except cv2.error as exc:
                common.log("[错误] 打不开显示窗口（%s）。请在有图形界面的终端运行。" % exc)
                return 1
            key = cv2.waitKey(30) & 0xFF
            if key in (27, ord("q")):
                break
    finally:
        cap.release()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
    return 0


def cmd_measure(args):
    """
    measure 子命令：四个高度 × 两个方向 × N 次，自动测量并追加写入 CSV。

    参数:
        args —— 命令行参数
    返回:
        退出码（0 正常）
    """
    try:
        heights = parse_float_list(args.heights)
        px_list = parse_float_list(args.px_list)
    except ValueError as exc:
        raise SystemExit("--heights / --px-list 格式不对（要像 50,80,110）：%s" % exc)
    if any(h <= 0 for h in heights):
        raise SystemExit("高度必须为正数")
    if args.trials < 1:
        raise SystemExit("--trials 至少为 1")
    if args.x_image_axis == args.y_image_axis:
        raise SystemExit("--x-image-axis 和 --y-image-axis 不能相同")

    zs = [args.table_z + h for h in heights]
    for h, z in zip(heights, zs):
        if z < -100.0 or z > 215.0:
            raise SystemExit(
                "高度 %.0fmm 对应的末端 z=%.1f 超出安全范围（z 应在 -100~215，约 210 以上会超出臂展），"
                "检查 --table-z（当前 %.1f）与 --heights（当前 %s）"
                % (h, z, args.table_z, args.heights))

    try:
        calib = common.load_calibration()
    except (FileNotFoundError, ValueError) as exc:
        raise SystemExit(str(exc))

    plan = make_plan(px_list, args.trials)
    common.ensure_dir(os.path.dirname(args.csv))

    total = len(heights) * 2 * len(plan)
    minutes = total * 7.0 / 60.0
    common.log("=" * 62)
    common.log("课题 08 抓得准：多高度比例尺 k 测量")
    common.log("  串口 %s @ %d   相机编号 %d" % (args.port, args.baud, args.cam))
    common.log("  基准位 XY=(%.1f, %.1f)  姿态=(%.0f, %.0f, %.0f)"
               % (args.base_x, args.base_y, args.rx, args.ry, args.rz))
    common.log("  桌面 z=%.1f  高度档位 %s mm  →  末端 z %s"
               % (args.table_z, ",".join("%.0f" % h for h in heights),
                  ",".join("%.1f" % z for z in zs)))
    common.log("  每个高度: X/Y 两方向 × %d 次 = %d 次，共 %d 次（约 %.0f 分钟）"
               % (len(plan), 2 * len(plan), total, minutes))
    common.log("  数据文件: %s" % args.csv)
    common.log_calibration(calib)
    common.log("=" * 62)

    mc = common.connect_robot(args.port, args.baud)
    coords = common.read_coords(mc)
    common.log("[连接] 成功，当前坐标 x=%.1f y=%.1f z=%.1f" % (coords[0], coords[1], coords[2]))
    common.prepare_robot(mc)

    # 夹爪张开，避免挡住相机视线
    open_optional_gripper(mc)

    cap = common.open_camera(args.cam)
    common.log("[相机] 已打开")
    view = MeasureView()
    if view.enabled:
        common.log("[预览] 已打开：绿框=绿色方块，红点=中心，黄十字=画面中心")
        common.log("[交互] 等确认时：画面窗口按 回车/空格 开始、q 跳过；终端按 回车 开始、输入 q 回车 跳过")
        common.log("       按键只认当前有焦点的窗口；Ctrl+C 随时停止")
    common.log("[安全] 机械臂即将动作，手放在电源旁；按 Ctrl+C 随时停止")
    # 先自己走到观察位（从任意姿态/折叠归零位出发都用关节运动 mode=0）
    move_to_observation(mc, args)
    view.pump(cap, "ready")

    done = 0
    ok_count = 0
    interrupted = False
    try:
        for h in heights:
            z_cmd = args.table_z + h
            if not args.yes:
                prompt = ("高度 %.0f mm：确认绿色方块在画面中央附近。"
                          "画面窗口按 回车/空格 开始、q 跳过；终端按 回车 开始、输入 q 回车 跳过：" % h)
                status = "h=%.0fmm  [Enter/Space] start  [q] skip" % h
                if not view.wait_confirm(cap, prompt, status):
                    common.log("[跳过] 高度 %.0f mm" % h)
                    total -= 2 * len(plan)
                    continue
                common.log("[开始] 高度 %.0f mm" % h)

            # 先到当前高度的基准位，确认真的到位（失败会重试，并打印错误码）
            base_pose = pose_at(args.base_x, args.base_y, z_cmd, args)
            ok_base, c0, err_base = move_with_retry(mc, base_pose, args, "高度 %.0fmm 基准位" % h)
            if not ok_base or c0 is None:
                if c0 is not None:
                    common.log("[跳过] 高度 %.0fmm 未到位：目标 (%.1f, %.1f, %.1f)，实际 (%.1f, %.1f, %.1f)"
                               "（错误码 %s，可能超出臂展/被限位）"
                               % (h, base_pose[0], base_pose[1], base_pose[2],
                                  c0[0], c0[1], c0[2], err_base))
                else:
                    common.log("[跳过] 高度 %.0fmm 移动/读坐标失败" % h)
                total -= 2 * len(plan)
                continue

            try:
                k_rough = rough_scale(mc, cap, args, h, view=view)
            except Exception as exc:
                common.log("[跳过] 高度 %.0fmm 粗测出错：%s" % (h, exc))
                total -= 2 * len(plan)
                continue
            if k_rough is None:
                common.log("[跳过] 高度 %.0fmm 粗测失败：绿色方块没看到、移动后出画面，"
                           "或相机方向与 --x-image-axis 不符（看上面的提示）" % h)
                total -= 2 * len(plan)
                continue
            common.log("")
            common.log(">>> 高度 %.0f mm（末端 z=%.1f）粗测 k ≈ %.4f mm/px"
                       % (h, c0[2], k_rough))

            for axis in ("X", "Y"):
                img_col = image_axis_of(axis, args)
                for (px_target, sign) in plan:
                    step_mm = max(round(px_target * k_rough, 1), 1.0)
                    step_mm = min(step_mm, float(args.max_step_mm))
                    trial_id = common.next_trial_id(args.csv)
                    row, ok = run_one_trial(mc, cap, args, h, trial_id, axis, px_target,
                                            sign, step_mm, view=view)
                    common.append_row(args.csv, FIELDS, row)
                    done += 1
                    if ok:
                        ok_count += 1

                    moved = row.get("delta_x") if axis == "X" else row.get("delta_y")
                    px_shift = row.get("delta_" + img_col)
                    tail = "OK" if ok else ("FAIL：" + (row.get("notes") or ""))
                    common.log("[%3d/%3d] h=%3.0fmm 轴=%s 设定%+6.1fmm 实际%+7.2fmm 图像Δ%s=%+8.2fpx  k=%s  %s"
                               % (done, total, h, axis, sign * step_mm,
                                  float(moved) if moved not in ("", None) else float("nan"),
                                  img_col,
                                  float(px_shift) if px_shift not in ("", None) else float("nan"),
                                  row.get("k_mm_per_px") or "-", tail))
    except KeyboardInterrupt:
        interrupted = True
        common.log("")
        common.log("[中断] 收到 Ctrl+C，正在停止机械臂……")
        try:
            mc.stop()
        except Exception:
            pass
    finally:
        try:
            cap.release()
        except Exception:
            pass
        try:
            mc.stop()
        except Exception:
            pass
        if not interrupted:
            # 正常结束：抬回观察位，方便直接看清场/收尾
            try:
                move_to_observation(mc, args, label="收尾观察位")
            except Exception:
                pass
        view.close()
        common.log("")
        common.log("=" * 62)
        common.log("结束：本次记录 %d 次，成功 %d 次，失败 %d 次%s"
                   % (done, ok_count, done - ok_count, "（被中断）" if interrupted else ""))
        common.log("数据已保存：%s" % args.csv)
        common.log("下一步：python3 -u scale_k.py analyze")
        common.log("=" * 62)
    return 0


def load_measurements(csv_path):
    """
    读取 CSV 中成功的测量行。

    参数:
        csv_path —— CSV 路径
    返回:
        [(height, axis, k), ...]
    """
    _, rows = common.read_rows(csv_path)
    data = []
    for r in rows:
        if str(r.get("success", "")).strip() != "1":
            continue
        try:
            h = float(r["height_z"])
            k = float(r["k_mm_per_px"])
            axis = str(r.get("axis", "")).strip().upper()
        except (TypeError, ValueError, KeyError):
            continue
        if axis not in ("X", "Y") or k <= 0:
            continue
        data.append((h, axis, k))
    return data


def cmd_analyze(args):
    """
    analyze 子命令：按高度、按方向统计 k，拟合 k(z)，比较固定 k 与分高度 k。

    参数:
        args —— 命令行参数（--csv）
    返回:
        退出码（0 正常，1 数据不够）
    """
    csv_path = args.csv
    if not os.path.exists(csv_path):
        common.log("[错误] 找不到数据文件：%s\n       先运行 measure 采集数据。" % csv_path)
        return 1

    _, rows = common.read_rows(csv_path)
    data = load_measurements(csv_path)

    lines = []

    def out(text=""):
        common.log(text)
        lines.append(text)

    out("=" * 62)
    out("课题 08 抓得准：多高度比例尺 k 分析    数据: %s" % os.path.basename(csv_path))
    out("总记录 %d 行，其中成功测量 %d 行（失败行不计入 k，可在 CSV 里按 success=0 找到）"
        % (len(rows), len(data)))
    out("=" * 62)
    try:
        common.log_calibration(common.load_calibration())
    except (FileNotFoundError, ValueError) as exc:
        common.log("[警告] 未读到标定文件：%s" % exc)

    if len(data) < 2:
        out("[错误] 成功测量少于 2 行，没法分析。先跑 measure 采集。")
        return 1

    groups = {}
    for h, axis, k in data:
        groups.setdefault((h, axis), []).append(k)

    out("")
    out("一、各高度、各方向：k = 实际毫米 / 图像变化像素  (mm/px)")
    out("    （图像 u 横向/列、v 纵向/行；默认基座 X 移动对应图像 v，基座 Y 移动对应图像 u）")
    out("%8s  %-8s  %4s  %9s  %9s  %9s  %9s"
        % ("高度mm", "方向", "n", "k均值", "k标准差", "k最小", "k最大"))
    out("-" * 76)
    summary_rows = []
    for (h, axis) in sorted(groups.keys()):
        vals = np.array(groups[(h, axis)], dtype=float)
        n = len(vals)
        mean = float(np.mean(vals))
        std = float(np.std(vals, ddof=1)) if n > 1 else 0.0
        out("%8.0f  %-8s  %4d  %9.4f  %9.4f  %9.4f  %9.4f"
            % (h, AXIS_TEXT[axis], n, mean, std, float(vals.min()), float(vals.max())))
        summary_rows.append([common.fmt_num(h, 1), axis, n,
                             common.fmt_num(mean, 5), common.fmt_num(std, 5),
                             common.fmt_num(float(vals.min()), 5),
                             common.fmt_num(float(vals.max()), 5)])

    out("")
    out("二、k 随高度的变化：k ≈ a × 高度 + b  （高度单位 mm）")
    fit_info = {}
    for axis in ("X", "Y"):
        axis_data = [(h, k) for (h, ax, k) in data if ax == axis]
        if not axis_data:
            continue
        hs_present = sorted(set(h for h, _ in axis_data))
        means = [float(np.mean(groups[(h, axis)])) for h in hs_present]
        all_h = np.array([h for h, _ in axis_data], dtype=float)
        all_k = np.array([k for _, k in axis_data], dtype=float)

        fixed_k = float(np.mean(all_k))
        rmse_fixed = float(np.sqrt(np.mean((all_k - fixed_k) ** 2)))
        pred_h = np.array([float(np.mean(groups[(h, axis)])) for h in all_h], dtype=float)
        rmse_height = float(np.sqrt(np.mean((all_k - pred_h) ** 2)))

        a = b = r2 = rmse_fit = None
        if len(hs_present) >= 2:
            h_arr = np.array(hs_present, dtype=float)
            m_arr = np.array(means, dtype=float)
            a, b = np.polyfit(h_arr, m_arr, 1)
            a = float(a)
            b = float(b)
            pred = a * h_arr + b
            ss_res = float(np.sum((m_arr - pred) ** 2))
            ss_tot = float(np.sum((m_arr - np.mean(m_arr)) ** 2))
            r2 = (1.0 - ss_res / ss_tot) if ss_tot > 1e-12 else float("nan")
            rmse_fit = float(np.sqrt(np.mean((all_k - (a * all_h + b)) ** 2)))

        out("")
        out("  [%s 移动]  平均 k = %.4f mm/px" % (axis, fixed_k))
        if a is not None:
            out("    线性拟合: k = %.6f × 高度 %s %.4f"
                % (a, "+" if b >= 0 else "-", abs(b)))
            out("    拟合 R² = %.4f，单点拟合 RMSE = %.5f mm/px" % (r2, rmse_fit))
        else:
            out("    只有 1 个高度点，无法拟合直线（主线至少 3 个高度）。")
        out("    全场固定 k:  单点 RMSE = %.5f mm/px → 给 50 像素偏移时约偏 %.2f mm"
            % (rmse_fixed, rmse_fixed * 50.0))
        out("    分高度 k:    单点 RMSE = %.5f mm/px → 给 50 像素偏移时约偏 %.2f mm"
            % (rmse_height, rmse_height * 50.0))
        fit_info[axis] = {"fixed": fixed_k, "a": a, "b": b, "r2": r2,
                          "hs": hs_present, "means": means}

    if "X" in fit_info and "Y" in fit_info:
        kx = fit_info["X"]["fixed"]
        ky = fit_info["Y"]["fixed"]
        diff = abs(kx - ky) / max(kx, ky) * 100.0 if max(kx, ky) > 0 else 0.0
        out("")
        out("三、两个方向对比（各向异性）")
        out("  X 移动测得平均 k = %.4f，Y 移动测得平均 k = %.4f，相差 %.1f%%"
            % (kx, ky, diff))
        if diff > 10.0:
            out("  [提醒] 相差超过 10%：检查相机是否装歪、镜头畸变，报告里如实写。")

    out("")
    out("四、怎么读这些数（写结论用）")
    out("  - k 表示 1 像素对应多少毫米；高度越高，k 越大（近大远小）。")
    out("  - R² 越接近 1，说明 k 随高度越接近一条直线。")
    out("  - 比较“全场固定 k”和“分高度 k”的 RMSE：后者明显更小，才说明按高度分开算有必要。")
    out("  - 结论只写在测过的高度范围内（%s mm），不要外推。"
        % ",".join("%.0f" % h for h in sorted(set(h for h, _, _ in data))))

    # 写结果文件
    common.ensure_dir(RESULT_DIR)
    summary_path = os.path.join(RESULT_DIR, "scale_k_summary.csv")
    with open(summary_path, "w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["height_z", "axis", "n", "k_mean_mm_per_px", "k_std_mm_per_px", "k_min", "k_max"])
        writer.writerows(summary_rows)

    report_path = os.path.join(RESULT_DIR, "scale_k_report.txt")
    with open(report_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    common.log("")
    common.log("[已保存] %s" % summary_path)
    common.log("[已保存] %s" % report_path)
    return 0


# --------------------------------------------------------------------------
# 命令行入口
# --------------------------------------------------------------------------

def add_robot_args(parser):
    """
    给子命令加上机械臂串口参数。

    参数:
        parser —— argparse 的子解析器
    返回:
        无
    """
    parser.add_argument("--port", default=common.DEFAULT_PORT,
                        help="机械臂串口，默认 %s（Windows 用 COMx）" % common.DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=common.BAUD,
                        help="波特率，默认 %d" % common.BAUD)


def add_cam_args(parser):
    """
    给子命令加上相机参数。

    参数:
        parser —— argparse 的子解析器
    返回:
        无
    """
    parser.add_argument("--cam", type=int, default=0, help="相机编号，默认 0")


def build_parser():
    """
    构建命令行解析器（probe / measure / analyze 三个子命令）。

    返回:
        argparse.ArgumentParser
    """
    parser = argparse.ArgumentParser(
        description="课题 08（抓得准）：多高度比例尺 k 测量（眼在手上）")
    sub = parser.add_subparsers(dest="cmd")

    p_probe = sub.add_parser("probe", help="看相机检测绿色方块；加 --move 先把机械臂移到观察位")
    add_cam_args(p_probe)
    add_robot_args(p_probe)
    p_probe.add_argument("--mask", action="store_true", help="同时显示绿色方块掩码窗口（调 HSV 阈值用）")
    p_probe.add_argument("--move", action="store_true",
                         help="先把机械臂自动移到观察位（最高高度档 + 10mm）再预览")
    p_probe.add_argument("--speed", type=int, default=30, help="移动到观察位的速度 1~100，默认 30")

    p_measure = sub.add_parser("measure", help="正式测量并追加写入 CSV（会让机械臂运动）")
    add_robot_args(p_measure)
    add_cam_args(p_measure)
    p_measure.add_argument("--heights", default=DEFAULT_HEIGHTS,
                           help="高度档位（相对桌面 mm），默认 %s" % DEFAULT_HEIGHTS)
    p_measure.add_argument("--px-list", default=DEFAULT_PX_LIST,
                           help="计划覆盖的像素偏移幅值，默认 %s" % DEFAULT_PX_LIST)
    p_measure.add_argument("--trials", type=int, default=DEFAULT_TRIALS,
                           help="每个高度每个方向做几次，默认 %d（主线 ≥8）" % DEFAULT_TRIALS)
    p_measure.add_argument("--table-z", type=float, default=DEFAULT_TABLE_Z,
                           help="方块所在平面（桌面/方块顶）的末端 z (mm)，默认 %.1f；"
                                "高度=table_z+档位，别超过臂展（约 210）" % DEFAULT_TABLE_Z)
    p_measure.add_argument("--base-x", type=float, default=DEFAULT_BASE_X,
                           help="观察基准位 x (mm)，默认 %.1f" % DEFAULT_BASE_X)
    p_measure.add_argument("--base-y", type=float, default=DEFAULT_BASE_Y,
                           help="观察基准位 y (mm)，默认 %.1f" % DEFAULT_BASE_Y)
    p_measure.add_argument("--rx", type=float, default=DEFAULT_RX, help="固定姿态 rx (度)")
    p_measure.add_argument("--ry", type=float, default=DEFAULT_RY, help="固定姿态 ry (度)")
    p_measure.add_argument("--rz", type=float, default=DEFAULT_RZ, help="固定姿态 rz (度)")
    p_measure.add_argument("--speed", type=int, default=30, help="运动速度 1~100，默认 30")
    p_measure.add_argument("--probe-mm", type=float, default=DEFAULT_PROBE_MM,
                           help="粗测比例尺时先走的小步长 (mm)，默认 %.1f" % DEFAULT_PROBE_MM)
    p_measure.add_argument("--settle", type=float, default=0.5,
                           help="每次停下后等画面稳定再检测（秒），默认 0.5")
    p_measure.add_argument("--move-timeout", type=float, default=15.0,
                           help="单次移动到位超时（秒），默认 15")
    p_measure.add_argument("--min-shift", type=float, default=DEFAULT_MIN_SHIFT,
                           help="像素变化小于这个值算失败，默认 %.1f px" % DEFAULT_MIN_SHIFT)
    p_measure.add_argument("--max-step-mm", type=float, default=DEFAULT_MAX_STEP_MM,
                           help="单次水平移动上限 (mm)，默认 %.0f；防止高高度/大像素幅值超出臂展"
                                % DEFAULT_MAX_STEP_MM)
    p_measure.add_argument("--x-image-axis", choices=["u", "v"], default="v",
                           help="机械臂 X 移动对应图像哪个方向，默认 v")
    p_measure.add_argument("--y-image-axis", choices=["u", "v"], default="u",
                           help="机械臂 Y 移动对应图像哪个方向，默认 u")
    p_measure.add_argument("--student", default=STUDENT_ID, help="写入 CSV 的 student_id，默认 %s" % STUDENT_ID)
    p_measure.add_argument("--object", default=DEFAULT_OBJECT,
                           help="写入 CSV 的 object_type，默认 %s" % DEFAULT_OBJECT)
    p_measure.add_argument("--csv", default=DEFAULT_CSV,
                           help="数据文件路径，默认 data/scale_k.csv")
    p_measure.add_argument("--save-images", action="store_true",
                           help="保存每次移动前后带检测框的图片（data/scale_k_frames/）")
    p_measure.add_argument("--yes", action="store_true",
                           help="每个高度开始时不再等待回车确认")

    p_analyze = sub.add_parser("analyze", help="分析 CSV：每高度 k 均值、拟合、对比")
    p_analyze.add_argument("--csv", default=DEFAULT_CSV, help="数据文件路径，默认 data/scale_k.csv")

    return parser


def main():
    """
    入口：按子命令分发到 probe / measure / analyze。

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
    return 0


if __name__ == "__main__":
    sys.exit(main())
