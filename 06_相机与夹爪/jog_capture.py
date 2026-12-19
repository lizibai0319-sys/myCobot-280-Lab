#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
myCobot 280 键盘点动 + 相机拍照
=====================================================================
作用:
    一个窗口里实时看相机画面，用键盘微调 6 个关节；按 c 保存当前画面。
    每拍一张，同时把当时的 6 个关节角和末端坐标追加到 images/jog_capture.csv，
    方便事后查“这张图是在什么位姿拍的”。不做任何检测/标定。

按键（先点一下图像窗口让它获得焦点，否则按键不生效）:
    q / a   关节 1  增大 / 减小
    w / s   关节 2  增大 / 减小
    e / d   关节 3  增大 / 减小
    r / f   关节 4  增大 / 减小
    t / g   关节 5  增大 / 减小
    y / h   关节 6  增大 / 减小
    c       拍照保存（先等停稳，再抓一帧新画面写盘）
    p       在终端打印 角度 / 坐标 / 错误码
    ?       在终端打印按键表
    退出只有一种方式：在终端按 Ctrl+C。
    （ESC 不退出；把图像窗口点 × 关掉也不退出，会自动重建窗口继续）

运行:
    cd 06_相机与夹爪
    python3 jog_capture.py
    python3 jog_capture.py --step 1 --speed 20 --cam 0
    python3 jog_capture.py --port COM5          # Windows

输出:
    images/000.jpg ...             每次按 c 一张图，编号接着已有图往后排
    images/jog_capture.csv         序号、时间、J1~J6、末端 x y z rx ry rz

前置条件:
    1. 机械臂上电、Atom:ok、串口没被别的程序占用（WSL 下 /dev/ttyACM0）
    2. 相机插好且没被占用（WSL 下 /dev/video0）
    3. 机械臂周围清场

风险:
    机械臂会随按键实际动作。第一次把 --step 调小，手放电源旁，随时准备断电。
          各关节使用独立软限位，姿态仍可能自碰，注意观察。
=====================================================================
"""
import argparse
import csv
import os
from pathlib import Path
import sys
import time

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import check_servos, check_state, enable_serial_timeouts, stop_robot

import cv2

# pymycobot 4.x 直接导出 MyCobot280；老版本在 pymycobot.mycobot 下
try:
    from pymycobot import MyCobot280
except ImportError:
    from pymycobot.mycobot import MyCobot280


WIN = "jog capture  |  c=shot  Ctrl+C=quit"

SERIAL_PORT = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200
CAM_INDEX = 0
CAM_W, CAM_H = 640, 480

JOG_STEP = 2.0              # 每按一次键的角度增量 [度]
JOG_SPEED = 30              # 点动下发速度 1~100
JOG_MIN_INTERVAL = 0.08     # 最小下发间隔 [s]，按住键连发时保护串口
JOINT_LIMITS = [(-165, 165), (-137, 137), (-147, 147),
                (-147, 147), (-152, 157), (-165, 165)]

SETTLE_TIME = 0.3           # 停稳后静置多久再抓图 [s]
WAIT_STILL_TIMEOUT = 5.0    # 按 c 后最多等多久停稳 [s]

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "images")

CAPTURE_FIELDS = ["seq", "time", "j1", "j2", "j3", "j4", "j5", "j6",
                  "x", "y", "z", "rx", "ry", "rz"]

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
 c=拍照保存   p=打印状态   ?=本帮助   Ctrl+C=退出（只有它能退出）
------------------------------------------------------------"""


def log(msg):
    """
    输出到终端并强制刷新（图像窗口在跑时也不会因缓冲看不到）。

    参数:
        msg —— 要打印的内容
    返回:
        无
    """
    print(msg, flush=True)


# --------------------------------------------------------------------------
# 机械臂相关
# --------------------------------------------------------------------------

def connect_robot(port, baud):
    """
    连接机械臂、先确认通信与状态，再按需切到刷新模式（不盲目 stop/清错）。
    """
    mc = MyCobot280(port, baud)
    enable_serial_timeouts(mc)
    time.sleep(0.3)

    angles = read_angles(mc)
    if angles is None:
        mc.close()
        raise RuntimeError(
            "机械臂通信失败：%s 无有效应答。检查 Atom:ok / 电源 / "
            "串口是否被别的程序占用 / 串口号是否正确" % port)

    try:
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
    except BaseException:
        mc.close()
        raise

    log("[OK] 机械臂已连接，当前角度: %s" % angles)
    try:
        log("[OK] 错误码: %s" % mc.get_error_information())
    except Exception:
        pass
    return mc


def read_angles(mc):
    """
    回读 6 个关节角。点动过程中读失败不该中断，所以不抛异常。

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


def read_coords(mc):
    """
    回读末端坐标 [x, y, z, rx, ry, rz]（mm 与度）。

    参数:
        mc —— MyCobot280 实例
    返回:
        6 个浮点数的列表；读失败返回 None
    """
    try:
        coords = mc.get_coords()
    except Exception:
        return None
    if isinstance(coords, list) and len(coords) == 6:
        return [float(v) for v in coords]
    return None


def pump_frame(cap):
    """
    读一帧并刷新到窗口，用于阻塞等待期间保持画面流畅。

    参数:
        cap —— cv2.VideoCapture
    返回:
        无
    注意:
        窗口被关掉时 imshow 会抛 cv2.error，这里吞掉（主循环会负责重建窗口）。
    """
    ok, frame = cap.read()
    if ok and frame is not None:
        try:
            cv2.imshow(WIN, frame)
        except cv2.error:
            pass
        cv2.waitKey(1)


def wait_still(cap, mc, timeout=WAIT_STILL_TIMEOUT):
    """
    边刷新图像边等机械臂停稳，避免拍照窗口假死。

    参数:
        cap     —— cv2.VideoCapture
        mc      —— MyCobot280 实例
        timeout —— 最长等待时间 [s]
    返回:
        bool：True 表示已停止（is_moving 不可用的固件按已停止处理）
    """
    start = time.time()
    while time.time() - start < timeout:
        pump_frame(cap)
        try:
            if mc.is_moving() == 0:
                return True
        except Exception:
            return True
        time.sleep(0.03)
    return False


def hold(cap, seconds):
    """
    在指定秒数内持续刷新图像窗口（裸 sleep 会让画面冻住）。

    参数:
        cap     —— cv2.VideoCapture
        seconds —— 保持时长 [s]
    返回:
        无
    """
    end = time.time() + seconds
    while time.time() < end:
        pump_frame(cap)


# --------------------------------------------------------------------------
# 关节点动
# --------------------------------------------------------------------------

class Jogger:
    """
    关节角点动控制器：维护目标角、软限位夹紧、限速下发。

    用法:
        jogger = Jogger(mc, 当前角度, step, speed)
        jogger.jog("q")      # 改目标，标记待下发
        jogger.flush()       # 到间隔才真正 send_angles
    """

    def __init__(self, mc, start_angles, step, speed,
                 limits=JOINT_LIMITS, min_interval=JOG_MIN_INTERVAL):
        """
        参数:
            mc           —— MyCobot280 实例
            start_angles —— 启动时的实际角度，作为目标初值（不归零，避免猛摆）
            step         —— 每次按键的角度增量 [度]
            speed        —— 下发速度 1~100
            limits       —— 6 个关节的 (下限, 上限) 列表 [度]
            min_interval —— 两次下发的最小间隔 [s]
        """
        self.mc = mc
        self.target = list(start_angles)
        self.step = step
        self.speed = speed
        self.limits = limits
        self.min_interval = min_interval
        self.note = "ready"
        self._pending = False
        self._last_send = 0.0

    def jog(self, key):
        """
        按键 -> 目标角增量。

        参数:
            key —— 单个小写字符，须在 KEY_TABLE 中
        返回:
            bool，True 表示该键被识别
        """
        if key not in KEY_TABLE:
            return False

        joint, sign = KEY_TABLE[key]
        low, high = self.limits[joint]
        before = self.target[joint]
        after = min(max(before + sign * self.step, min(low, before)), max(high, before))
        self.target[joint] = after

        self.note = "J%d %+.1f -> %+.1f" % (joint + 1, before, after)
        if abs(after - before) < 1e-6:
            self.note += "  (limit)"
        else:
            self._pending = True
        return True

    def flush(self, force=False):
        """
        限速下发目标角。

        参数:
            force —— True 时忽略最小间隔立刻发（拍照前用，保证目标已下发）
        返回:
            bool，True 表示本次真的发了
        注意:
            下发失败只报警告并清 pending，不抛异常（串口偶发失败不该让程序退出）。
        """
        if not self._pending:
            return False

        now = time.time()
        if not force and now - self._last_send < self.min_interval:
            return False

        try:
            ack = self.mc.send_angles([round(v, 2) for v in self.target], self.speed)
            if ack != 1:
                self.note = "send ack=%s" % ack
                log("[警告] 下发关节角未获确认（应答 %s）" % ack)
        except Exception as exc:
            self._pending = False
            self.note = "send fail: %s" % exc
            log("[警告] 下发关节角失败：%s" % exc)
            return False

        self._last_send = now
        self._pending = False
        return True


# --------------------------------------------------------------------------
# 相机与拍照
# --------------------------------------------------------------------------

def open_camera(index):
    """
    打开 USB 相机并强制 MJPG（避开 yuyv 绿屏和 GStreamer 卡死）。

    参数:
        index —— 相机序号，/dev/videoN 的 N
    返回:
        cv2.VideoCapture，已预热
    异常:
        RuntimeError —— 打不开或读不到画面
    """
    if sys.platform == "darwin":
        backend = cv2.CAP_AVFOUNDATION
    elif sys.platform.startswith("win"):
        backend = cv2.CAP_DSHOW
    else:
        backend = cv2.CAP_V4L2

    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(
            "相机 %d 打不开：换个编号试 --cam 1，或检查是否被别的程序占用" % index)

    if sys.platform != "darwin":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    # 丢掉前 10 帧，等自动曝光/白平衡稳定
    frame = None
    for _ in range(10):
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
        time.sleep(0.03)

    if frame is None:
        cap.release()
        raise RuntimeError("相机 %d 已打开但读不到画面（可能被占用或驱动异常）" % index)

    h, w = frame.shape[:2]
    log("[OK] 相机已打开，实际分辨率: %dx%d" % (w, h))
    if (w, h) != (CAM_W, CAM_H):
        log("[警告] 实际分辨率与期望 %dx%d 不同（本脚本不依赖内参，可忽略）" % (CAM_W, CAM_H))
    return cap


def grab_frame(cap, discard=3, retries=5):
    """
    抓一帧新画面（先丢弃几帧，避免拿到缓冲区里的旧画面）。

    参数:
        cap     —— cv2.VideoCapture
        discard —— 先丢掉的旧帧数
        retries —— 读失败的重试次数
    返回:
        BGR 图像；一直读不到返回 None
    """
    for _ in range(int(discard)):
        cap.read()
    for _ in range(max(int(retries), 1)):
        ok, frame = cap.read()
        if ok and frame is not None:
            return frame
        time.sleep(0.05)
    return None


def next_seq(out_dir):
    """
    扫描输出目录已有图片，返回下一个要用的编号（从 0 开始）。

    参数:
        out_dir —— 图片输出目录
    返回:
        下一个编号（int）：空目录返回 0
    """
    max_seq = -1
    try:
        names = os.listdir(out_dir)
    except OSError:
        return 0
    for name in names:
        stem = os.path.splitext(name)[0]
        if name.lower().endswith(".jpg") and stem.isdigit():
            max_seq = max(max_seq, int(stem))
    return max_seq + 1


def append_capture_csv(out_dir, seq, angles, coords):
    """
    把一次拍照的位姿追加写入 images/jog_capture.csv。

    参数:
        out_dir —— 输出目录
        seq     —— 图片编号（与 xxx.jpg 对应）
        angles  —— 6 个关节角 [度]；读失败传 None
        coords  —— 6 个末端坐标 [mm, 度]；读失败传 None
    返回:
        无
    """
    path = os.path.join(out_dir, "jog_capture.csv")
    is_new = (not os.path.exists(path)) or os.path.getsize(path) == 0
    row = ["%03d" % seq, time.strftime("%Y-%m-%d %H:%M:%S")]
    if angles is not None and len(angles) == 6:
        row += ["%.2f" % float(v) for v in angles]
    else:
        row += [""] * 6
    if coords is not None and len(coords) == 6:
        row += ["%.2f" % float(v) for v in coords]
    else:
        row += [""] * 6

    with open(path, "a", encoding="utf-8-sig" if is_new else "utf-8", newline="") as f:
        writer = csv.writer(f)
        if is_new:
            writer.writerow(CAPTURE_FIELDS)
        writer.writerow(row)


def save_photo(cap, mc, out_dir, seq, settle=SETTLE_TIME):
    """
    拍一张：等停稳 -> 静置 -> 抓新帧 -> 存图 -> 记录位姿。

    参数:
        cap     —— cv2.VideoCapture
        mc      —— MyCobot280 实例
        out_dir —— 输出目录（须已存在）
        seq     —— 图片编号
        settle  —— 停稳后的静置时间 [s]
    返回:
        (ok, msg, path)：ok 为 bool，msg 为提示文字，path 为保存路径或 None
    注意:
        坐标读取失败不影响存图，CSV 里对应列留空。
    """
    if not wait_still(cap, mc):
        log("[警告] 等待停稳超时，仍按当前状态拍照")

    hold(cap, settle)

    frame = grab_frame(cap, discard=3)
    if frame is None:
        return False, "取图失败，未保存", None

    angles = read_angles(mc)
    coords = read_coords(mc)

    path = os.path.join(out_dir, "%03d.jpg" % seq)
    # Windows 下 cv2.imwrite 不支持中文路径，改用 imencode + tofile
    ok_enc, buf = cv2.imencode(".jpg", frame)
    if not ok_enc:
        return False, "写图失败: %s" % path, None
    try:
        buf.tofile(path)
    except Exception:
        return False, "写图失败: %s" % path, None

    try:
        append_capture_csv(out_dir, seq, angles, coords)
    except Exception as exc:
        return True, "已保存 %s（但写 CSV 失败：%s）" % (os.path.basename(path), exc), path

    return True, "已保存 %s（关节角/位姿已记入 jog_capture.csv）" % os.path.basename(path), path


# --------------------------------------------------------------------------
# 界面叠加
# --------------------------------------------------------------------------

def draw_overlay(frame, jogger, actual, next_no, banner=None):
    """
    在图像上叠加角度、下一张编号和提示。

    参数:
        frame   —— BGR 图像，原地绘制
        jogger  —— Jogger 实例（取目标角与最近提示）
        actual  —— 最近一次回读的实际角度
        next_no —— 下一张图的编号
        banner  —— 短暂高亮的提示文字（如 SAVED 001），None 表示不画
    返回:
        无（原地修改 frame）
    注意:
        cv2.putText 不支持中文，这里只画 ASCII；中文说明走终端。
    """
    def put(text, y, color=(0, 255, 0), scale=0.45):
        """带黑色描边的文字，浅色/深色背景都能看清。"""
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, color, 1, cv2.LINE_AA)

    exit_key = "Esc" if os.environ.get("MYCOBOT_GUI") == "1" else "Ctrl+C"
    put("next %03d   step %.1f   c=shot   %s=quit" % (next_no, jogger.step, exit_key),
        20, (200, 255, 200))

    put("act J1%+7.1f J2%+7.1f J3%+7.1f" % tuple(actual[:3]), 46)
    put("    J4%+7.1f J5%+7.1f J6%+7.1f" % tuple(actual[3:]), 68)
    put("tgt J1%+7.1f J2%+7.1f J3%+7.1f" % tuple(jogger.target[:3]), 94, (255, 220, 120))
    put("    J4%+7.1f J5%+7.1f J6%+7.1f" % tuple(jogger.target[3:]), 116, (255, 220, 120))
    put(jogger.note, 140, (180, 220, 255), 0.4)

    if banner:
        size = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 2)[0]
        x = max(10, (frame.shape[1] - size[0]) // 2)
        y = frame.shape[0] // 2
        cv2.putText(frame, banner, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, banner, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (0, 255, 255), 2, cv2.LINE_AA)


# --------------------------------------------------------------------------
# 主流程
# --------------------------------------------------------------------------

def safe_error_code(mc):
    """
    读错误码，失败返回 None（状态打印用）。

    参数:
        mc —— MyCobot280 实例
    返回:
        错误码 或 None
    """
    try:
        return mc.get_error_information()
    except Exception:
        return None


def parse_args():
    """
    解析命令行参数。

    返回:
        argparse.Namespace，含 port / baud / step / speed / cam / out_dir
    """
    parser = argparse.ArgumentParser(
        description="myCobot 280 键盘点动 + 相机拍照（按 c 拍照，Ctrl+C 退出）")
    parser.add_argument("--port", default=SERIAL_PORT,
                        help="串口设备节点，默认 %s（Windows 用 COMx）" % SERIAL_PORT)
    parser.add_argument("--baud", type=int, default=BAUD,
                        help="波特率，默认 %d" % BAUD)
    parser.add_argument("--step", type=float, default=JOG_STEP,
                        help="每次按键的角度增量 [度]，默认 %.1f" % JOG_STEP)
    parser.add_argument("--speed", type=int, default=JOG_SPEED,
                        help="点动速度 1~100，默认 %d" % JOG_SPEED)
    parser.add_argument("--cam", type=int, default=CAM_INDEX,
                        help="相机编号，默认 %d" % CAM_INDEX)
    parser.add_argument("--out-dir", default=OUT_DIR,
                        help="图片输出目录，默认脚本目录下 images/")
    return parser.parse_args()


def main():
    """
    完整流程：建目录 -> 连机械臂 -> 开相机 -> 点动/拍照主循环 -> 收尾。

    返回:
        退出码（只有出错启动失败会提前返回，正常只能被 Ctrl+C 停止）
    """
    args = parse_args()

    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)
    log("图片输出目录: %s" % out_dir)

    try:
        mc = connect_robot(args.port, args.baud)
    except Exception as exc:
        log("[错误] %s" % exc)
        return 1

    angles = read_angles(mc)
    if angles is None:
        mc.close()
        log("[错误] 读取初始角度失败")
        return 1

    try:
        cap = open_camera(args.cam)
    except Exception as exc:
        log("[错误] %s" % exc)
        mc.close()
        return 1

    jogger = Jogger(mc, angles, args.step, args.speed)
    seq_next = next_seq(out_dir)
    saved = 0

    log("[参数] 步长 %.1f°  速度 %d  各轴软限位 %s  刷新模式已开"
        % (args.step, args.speed, JOINT_LIMITS))
    log(HELP_TEXT)
    log("[提示] 先点一下图像窗口让按键生效；按 c 拍照；只能在终端按 Ctrl+C 退出")
    log("[提示] 下一张编号 %03d（已有图片自动接续）" % seq_next)

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, CAM_W, CAM_H)

    actual = list(angles)
    banner = None
    banner_until = 0.0
    last_read = 0.0
    fail_streak = 0

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                fail_streak += 1
                if fail_streak in (20, 200, 2000):
                    log("[警告] 连续 %d 次取不到画面，检查相机连接/占用（只能 Ctrl+C 退出）"
                        % fail_streak)
                time.sleep(0.05)
                continue
            fail_streak = 0

            now = time.time()
            if now - last_read >= 0.5:
                got = read_angles(mc)
                if got:
                    actual = got
                last_read = now

            draw_overlay(frame, jogger, actual, seq_next,
                         banner if now < banner_until else None)
            try:
                cv2.imshow(WIN, frame)
            except cv2.error:
                # 窗口被关掉（点了 ×）：程序不退出，重建窗口继续
                try:
                    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
                    cv2.resizeWindow(WIN, CAM_W, CAM_H)
                    cv2.imshow(WIN, frame)
                except cv2.error:
                    pass

            key = cv2.waitKey(1) & 0xFF
            if key != 255:
                if key == 27:
                    log("[提示] ESC 不退出；只能在终端按 Ctrl+C 停止")
                else:
                    char = chr(key).lower() if 32 <= key < 127 else ""
                    if char == "c":
                        jogger.flush(force=True)      # 先把待发的目标发下去
                        ok_save, msg, _path = save_photo(cap, mc, out_dir, seq_next)
                        log("[拍照] " + msg)
                        if ok_save:
                            banner = "SAVED %03d" % seq_next
                            seq_next += 1
                            saved += 1
                        else:
                            banner = "SAVE FAILED"
                        banner_until = time.time() + 1.2
                    elif char == "p":
                        log("[状态] 角度 %s  坐标 %s  错误码 %s"
                            % (actual, read_coords(mc), safe_error_code(mc)))
                    elif char == "?":
                        log(HELP_TEXT)
                    else:
                        jogger.jog(char)

            jogger.flush()                            # 限速下发

    except KeyboardInterrupt:
        log("")
        log("[中断] 收到 Ctrl+C，正在停止机械臂……")
    finally:
        try:
            cap.release()
        except Exception:
            pass
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        try:
            stop_robot(mc)
        except Exception:
            pass
        log("[退出] 本次运行共拍 %d 张；输出目录: %s" % (saved, out_dir))
        try:
            log("[退出] 错误码: %s" % mc.get_error_information())
        except Exception:
            pass
        mc.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
