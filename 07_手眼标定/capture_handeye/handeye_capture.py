#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
myCobot 280 M5 手眼标定 —— 键盘交互式数据采集
=====================================================================
作用:
    一个窗口里同时做三件事：实时看相机画面、用键盘微调关节、按 c 拍样本。
    每次拍照会同时落盘「图像」和「当时的 get_coords()」，供 handeye_solve.py
    求 T_ee_cam（相机相对末端法兰的安装关系）。
    与原版自动走预设位姿的区别：改成人眼确认标定板完整在画面里再按快门，
    避免自动位姿跑出视野/被夹爪遮挡却仍被当有效样本。

按键（先点一下图像窗口让它获得焦点，否则按键不生效）:
    q / a   关节 1  增大 / 减小
    w / s   关节 2  增大 / 减小
    e / d   关节 3  增大 / 减小
    r / f   关节 4  增大 / 减小
    t / g   关节 5  增大 / 减小
    y / h   关节 6  增大 / 减小
    c       拍照保存：先质检，合格才写图 + 追加坐标；不合格直接丢弃
    p       在终端打印 角度 / 坐标 / 错误码
    ?       在终端打印按键表
    ESC     退出（退出前自动 stop()，并把 coords.json 再写一次）

画面左下常驻一行质检结论（每 0.3s 刷新一次）：
    绿 READY    —— tags 数、tag 边长、重投影、距离全部达标，可以按 c
    红 NOT READY —— 直接告诉你差在哪一项，例如
                   NOT READY  tags 8/36  edge 41px   tag too small -> closer

落盘策略（重点）:
    先校验、后写盘。判废的帧既不写 images/，也不进 coords.json，
    磁盘上不会留下任何废数据。校验用的是即将写盘的那一帧，不是画面缓存帧。
    判据见 handeye_config.py 第 6 节，与 handeye_solve.py 共用同一套逻辑。

前置条件:
    1. 标定板固定在桌面，全程不动
    2. 末端相机已插好，/dev/video0 可见；实际分辨率必须等于内参对应的分辨率
    3. 串口 /dev/ttyACM0 已透传，底座屏幕 Atom:ok
    4. 串口没有被 ROS 节点占用（communication_service / slider_control 等全关）

运行:
    cd 07_手眼标定/capture_handeye
    python3 handeye_capture.py
    python3 handeye_capture.py --step 1 --speed 20 --cam 0

输出:
    images/000.jpg ...    每条样本一张图
    images/coords.json    与图片严格一一对应的位姿列表 [[x,y,z,rx,ry,rz], ...]

采集要点:
    - 至少 10~15 组；旋转要绕 2 个以上不同的轴变化，否则手眼方程解不出旋转
    - 每组让标定板完整、清晰地在画面内，倾斜别超过 60°
    - 采集期间别碰板子、别碰相机支架与末端（相机一动就整轮作废）

风险:
    机械臂会随按键实际动作。首次运行把 --step 调小，手放电源旁。
    角度被夹在 JOINT_LIMITS 内，但姿态仍可能自碰，注意观察。
=====================================================================
"""

import argparse
import json
import os
from pathlib import Path
import sys
import time

_ROOT = str(Path(__file__).resolve().parents[2])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import check_servos, check_state, enable_serial_timeouts, stop_robot

import cv2

import handeye_config as cfg
import tagdetect

# pymycobot 4.x 直接导出 MyCobot280；老版本在 pymycobot.mycobot 下
try:
    from pymycobot import MyCobot280
except ImportError:
    from pymycobot.mycobot import MyCobot280


WIN = "handeye capture  |  c=shot  ESC=quit"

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
 c=拍照保存   p=打印状态   ?=本帮助   ESC=退出
------------------------------------------------------------"""


def log(msg):
    """
    输出到终端并强制刷新（图像窗口在跑时也不会因缓冲看不到）。

    输入:
        msg : 要打印的内容
    输出:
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
            "机械臂通信失败：{0} 无有效应答。检查 Atom:ok / 电源 / "
            "dialout 权限 / 串口是否被 ROS 占用".format(port))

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

    log("[OK] 机械臂已连接，当前角度: {0}".format(angles))
    log("[OK] 错误码: {0}".format(mc.get_error_information()))
    return mc


def read_angles(mc):
    """
    回读 6 个关节角。点动过程中读失败不该中断，所以不抛异常。

    输入:
        mc : MyCobot280 实例
    输出:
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

    输入:
        mc : MyCobot280 实例
    输出:
        6 个浮点数的列表；读失败返回 None
    """
    try:
        coords = mc.get_coords()
    except Exception:
        return None
    if isinstance(coords, list) and len(coords) == 6:
        return [float(v) for v in coords]
    return None


def wait_still(cap, mc, timeout=5.0):
    """
    边刷新图像边等机械臂停稳，避免采集窗口假死。

    输入:
        cap     : cv2.VideoCapture
        mc      : MyCobot280 实例
        timeout : 最长等待时间 [s]
    输出:
        bool，True 表示检测到已停止（个别固件无 is_moving，按停止处理）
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

    输入:
        cap     : cv2.VideoCapture
        seconds : 保持时长 [s]
    输出:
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

    def __init__(self, mc, start_angles, step, speed):
        """
        输入:
            mc           : MyCobot280 实例
            start_angles : 启动时的实际角度，作为目标初值（不归零，避免猛摆）
            step         : 每次按键的角度增量 [度]
            speed        : 下发速度 1~100
        """
        self.mc = mc
        self.target = list(start_angles)
        self.step = step
        self.speed = speed
        self.note = "ready"
        self._pending = False
        self._last_send = 0.0

    def jog(self, key):
        """
        按键 -> 目标角增量。

        输入:
            key : 单个小写字符，须在 KEY_TABLE 中
        输出:
            bool，True 表示该键被识别
        """
        if key not in KEY_TABLE:
            return False

        joint, sign = KEY_TABLE[key]
        low, high = cfg.JOINT_LIMITS[joint]
        before = self.target[joint]
        after = min(max(before + sign * self.step, min(low, before)), max(high, before))
        self.target[joint] = after

        self.note = "J{0} {1:+.1f} -> {2:+.1f}".format(joint + 1, before, after)
        if abs(after - before) < 1e-6:
            self.note += "  (limit)"
        else:
            self._pending = True
        return True

    def flush(self, force=False):
        """
        限速下发目标角。

        输入:
            force : True 时忽略最小间隔立刻发（拍照前用，保证目标已下发）
        输出:
            bool，True 表示本次真的发了
        """
        if not self._pending:
            return False

        now = time.time()
        if not force and now - self._last_send < cfg.JOG_MIN_INTERVAL:
            return False

        try:
            ack = self.mc.send_angles([round(v, 2) for v in self.target], self.speed)
            if ack != 1:
                self.note = "send ack={0}".format(ack)
                log("[警告] 下发关节角未获确认（应答 {0}）".format(ack))
        except Exception as exc:
            self._pending = False
            self.note = "send fail: {0}".format(exc)
            log("[警告] 下发关节角失败：{0}".format(exc))
            return False
        self._last_send = now
        self._pending = False
        return True


# --------------------------------------------------------------------------
# 相机相关
# --------------------------------------------------------------------------

def open_camera(index):
    """
    打开 USB 相机并强制 MJPEG 格式（避开 yuyv 绿屏和 GStreamer 卡死）。

    输入:
        index : 相机序号，/dev/videoN 的 N
    输出:
        cv2.VideoCapture，已预热
    异常:
        RuntimeError: 打不开，或实际分辨率与内参不一致
    """
    backend = cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else (
        cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2)
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError("打不开相机 {0}".format(index))

    if sys.platform != "darwin":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.CALIB_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.CALIB_HEIGHT)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    # 丢掉前 10 帧，等自动曝光/白平衡稳定；用真实帧尺寸核对内参分辨率。
    frame = None
    for _ in range(10):
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
        time.sleep(0.03)
    if frame is None:
        cap.release()
        raise RuntimeError("相机 {0} 已打开但读不到画面（可能被占用或驱动异常）".format(index))

    real_h, real_w = frame.shape[:2]
    log("[OK] 相机已打开，实际分辨率: {0}x{1}".format(real_w, real_h))

    # 分辨率必须和内参标定时完全一致，否则 K 里的 cx/cy 全部偏移
    if (real_w, real_h) != (cfg.CALIB_WIDTH, cfg.CALIB_HEIGHT):
        cap.release()
        raise RuntimeError(
            "分辨率不一致：实际 {0}x{1}，内参对应 {2}x{3}。\n"
            "请改 handeye_config.py 的 CALIB_WIDTH / CALIB_HEIGHT，"
            "或按该分辨率重新标定内参。".format(
                real_w, real_h, cfg.CALIB_WIDTH, cfg.CALIB_HEIGHT))

    return cap


def grab_frame(cap, flush=3):
    """
    抓一帧图像。

    输入:
        cap   : cv2.VideoCapture
        flush : 抓取前丢弃的帧数，清掉缓冲区里的旧帧（MJPG 有明显延迟）
    输出:
        ndarray BGR 图像，失败返回 None
    """
    frame = None
    for _ in range(flush):
        ok, frame = cap.read()
        if not ok:
            frame = None
    return frame


def pump_frame(cap):
    """
    读一帧并刷新到窗口，用于阻塞等待期间保持画面流畅。

    输入:
        cap : cv2.VideoCapture
    输出:
        无
    """
    ok, frame = cap.read()
    if ok and frame is not None:
        cv2.imshow(WIN, frame)
        cv2.waitKey(1)


# --------------------------------------------------------------------------
# 样本质检
# --------------------------------------------------------------------------
# 检测器、多档预处理、PnP、判据全部在 tagdetect.py，采集与求解共用。
# 这里只保留界面提示用的「当前帧能不能拍」摘要。


# --------------------------------------------------------------------------
# 样本落盘
# --------------------------------------------------------------------------

def write_coords(samples):
    """
    把位姿列表写入 coords.json（每拍一张就写，崩溃也不丢已完成的数据）。

    输入:
        samples : list，每项是 6 个数值的坐标列表
    输出:
        无
    """
    with open(cfg.COORDS_JSON, "w", encoding="utf-8") as f:
        json.dump(samples, f, indent=2)


def load_samples():
    """
    载入已有样本，支持中途退出后续采（不会从 000 覆盖旧图）。

    输出:
        list，已保存的坐标；无文件或格式异常时返回空列表
    """
    if not os.path.isfile(cfg.COORDS_JSON):
        return []

    try:
        with open(cfg.COORDS_JSON, "r", encoding="utf-8") as f:
            data = json.load(f)
    except Exception:
        log("[警告] coords.json 读取失败，按空目录处理")
        return []

    if not isinstance(data, list):
        log("[警告] coords.json 格式不对，按空目录处理")
        return []

    if data:
        log("[提示] 载入已有样本 {0} 组，将从第 {0} 张继续编号".format(len(data)))
    return data


def save_sample(cap, mc, samples, detect, tag_points):
    """
    拍一条样本：停稳 -> 抓新帧 -> 质检 -> 合格才落盘。

    输入:
        cap         : cv2.VideoCapture
        mc          : MyCobot280 实例
        samples     : 已保存的坐标列表，本函数原地 append
        detect      : tagdetect.make_detector() 的返回值
        tag_points  : cfg.aprilgrid_object_points()
    输出:
        (是否成功, 提示文字, 质检结果 dict)
    说明:
        先校验后写盘，判废的图既不写 images/ 也不进 coords.json，
        磁盘上不会留下任何废数据；校验用的是即将写盘的那一帧，
        不是窗口里缓存的旧帧（MJPG 有几十毫秒延迟）。
    """
    if not wait_still(cap, mc):
        log("  [警告] 等待停稳超时，仍按当前状态拍照")

    hold(cap, cfg.SETTLE_TIME)          # 等振动完全停下，避免运动模糊

    frame = grab_frame(cap, flush=3)    # 重新取帧，避免存到缓冲区里的旧画面
    if frame is None:
        return False, "取图失败，未保存", None

    coords = read_coords(mc)
    if coords is None:
        return False, "get_coords 读数异常，未保存", None

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    res = tagdetect.evaluate(gray, detect, tag_points,
                             coords=coords, saved_coords=samples)

    # 质量不合格：直接丢弃，磁盘上不留任何痕迹
    if not res["ok"]:
        return False, "未通过质检，已丢弃（未写盘）", res

    seq = len(samples)
    path = os.path.join(cfg.DATA_DIR, "{0:03d}.jpg".format(seq))
    if os.path.exists(path):
        raise RuntimeError("样本编号冲突，请检查图片与 coords.json 是否对应，已保留原图。")
    if not tagdetect.save_image(path, frame):
        return False, "写图失败: {0}".format(path), res

    samples.append(coords)
    write_coords(samples)
    return True, "已保存 {0}  tag={1} 边长 {2:.0f}px 重投影 {3:.2f}px 距离 {4:.2f}m".format(
        os.path.basename(path), res["n_tag"], res["edge_px"],
        res["reproj_px"], res["dist_m"]), res


# --------------------------------------------------------------------------
# 界面叠加
# --------------------------------------------------------------------------

# overlay 用的短提示（cv2.putText 不支持中文，中文说明走终端）
CODE_HINT = {
    "noded": "no tag -> closer / face board",
    "tags": "tags too few -> closer",
    "edge": "tag too small -> closer",
    "border": "board cut off -> center it",
    "reproj": "blurred / glare -> hold still",
    "depth": "distance off -> adjust",
    "novel": "pose too similar -> move more",
}


def draw_overlay(frame, jogger, actual, saved, status=None, banner=None):
    """
    在图像上叠加角度、样本数、质检结论与提示。

    输入:
        frame  : BGR 图像，原地绘制
        jogger : Jogger 实例（取目标角与最近提示）
        actual : 最近一次回读的实际角度
        saved  : 当前已保存样本数
        status : tagdetect.evaluate() 的结果，None 表示不做这项提示
        banner : 短暂高亮的提示文字（如 SAVED），None 表示不画
    输出:
        无（原地修改 frame）
    说明:
        cv2.putText 不支持中文，这里只画 ASCII；中文信息走终端。
    """
    def put(text, y, color=(0, 255, 0), scale=0.45):
        """带黑色描边的文字，浅色/深色背景都能看清。"""
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, color, 1, cv2.LINE_AA)

    put("saved {0}   step {1:.1f}   c=shot  ESC=quit".format(
        saved, jogger.step), 20, (200, 255, 200))

    put("act J1{0:+7.1f} J2{1:+7.1f} J3{2:+7.1f}".format(*actual[:3]), 42)
    put("    J4{0:+7.1f} J5{1:+7.1f} J6{2:+7.1f}".format(*actual[3:]), 62)
    put("tgt J1{0:+7.1f} J2{1:+7.1f} J3{2:+7.1f}".format(*jogger.target[:3]),
        86, (255, 220, 120))
    put("    J4{0:+7.1f} J5{1:+7.1f} J6{2:+7.1f}".format(*jogger.target[3:]),
        106, (255, 220, 120))
    put(jogger.note, 130, (180, 220, 255), 0.4)

    if status is not None:
        total = cfg.TAG_COLS * cfg.TAG_ROWS
        if not status["ok"]:
            hint = CODE_HINT.get(status["codes"][0], "not ready")
            text = "NOT READY  tags {0}/{1}  edge {2:.0f}px   {3}".format(
                status["n_tag"], total, status["edge_px"], hint)
            put(text, 156, (0, 0, 255), 0.5)
        elif status["warns"]:
            # 能用，但精度在掉：黄灯，照样可以按 c 保存
            text = "READY*  tags {0}/{1}  edge {2:.0f}px  reproj {3:.2f}px  " \
                   "({4:.2f}m, quality low)".format(
                       status["n_tag"], total, status["edge_px"],
                       status["reproj_px"], status["dist_m"])
            put(text, 156, (0, 215, 255), 0.5)
        else:
            text = "READY  tags {0}/{1}  edge {2:.0f}px  reproj {3:.2f}px  " \
                   "{4:.2f}m".format(
                       status["n_tag"], total, status["edge_px"],
                       status["reproj_px"], status["dist_m"])
            put(text, 156, (0, 255, 0), 0.5)

    # 后端名常驻一行：一旦退化成 aruco 兜底，这里立刻能看出来（红字）
    backend_color = ((0, 0, 255) if "aruco" in tagdetect.BACKEND and cfg.BLACK_BORDER != 2
                     else (170, 205, 225))
    put("backend {0}".format(tagdetect.BACKEND), 180, backend_color, 0.42)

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

def parse_args():
    """
    解析命令行参数。

    输出:
        argparse.Namespace，含 port / baud / step / speed / cam
    """
    parser = argparse.ArgumentParser(
        description="myCobot 280 手眼标定：键盘点动 + 实时画面 + 按键拍照")
    parser.add_argument("--port", default=cfg.SERIAL_PORT,
                        help="串口设备节点，默认 {0}".format(cfg.SERIAL_PORT))
    parser.add_argument("--baud", type=int, default=cfg.BAUD,
                        help="波特率，默认 {0}".format(cfg.BAUD))
    parser.add_argument("--step", type=float, default=cfg.JOG_STEP,
                        help="每次按键的角度增量，默认 {0}".format(cfg.JOG_STEP))
    parser.add_argument("--speed", type=int, default=cfg.JOG_SPEED,
                        help="点动速度 1~100，默认 {0}".format(cfg.JOG_SPEED))
    parser.add_argument("--cam", type=int, default=cfg.CAM_INDEX,
                        help="相机序号，默认 {0}".format(cfg.CAM_INDEX))
    parser.add_argument("--min-tags", type=int, default=cfg.MIN_TAGS,
                        help="解位姿所需的最少 tag 数（硬门槛），默认 {0}".format(
                            cfg.MIN_TAGS))
    parser.add_argument("--edge-good", type=float, default=cfg.MIN_TAG_EDGE_GOOD_PX,
                        help="tag 中位边长期望值 [px]，只提示不拦，默认 {0:.0f}".format(
                            cfg.MIN_TAG_EDGE_GOOD_PX))
    parser.add_argument("--backend", default=None,
                        choices=["cpp", "pupil", "apriltag", "aruco"],
                        help="强制指定检测后端，默认自动"
                             "（双格黑边优先 cpp 或 aruco；"
                             "cpp 即同级目录 07_手眼标定/apriltag_handeye 的 pose）")
    return parser.parse_args()


def main():
    """
    完整流程：建目录 -> 连机械臂 -> 开相机 -> 点动/拍照主循环 -> 收尾。

    输出:
        无
    """
    args = parse_args()

    os.makedirs(cfg.DATA_DIR, exist_ok=True)
    log("样本输出目录: {0}".format(cfg.DATA_DIR))

    # 命令行参数覆盖配置里的质检阈值（tagdetect 每次读 cfg，改这里即生效）
    cfg.MIN_TAGS = args.min_tags
    cfg.MIN_TAG_EDGE_GOOD_PX = args.edge_good

    mc = connect_robot(args.port, args.baud)
    cap = None
    try:
        angles = read_angles(mc)
        if angles is None:
            raise RuntimeError("读取初始角度失败")

        jogger = Jogger(mc, angles, args.step, args.speed)
        cap = open_camera(args.cam)
        detect = tagdetect.make_detector(args.backend)
        tag_points = cfg.aprilgrid_object_points()
    except BaseException:
        if cap is not None:
            cap.release()
        mc.close()
        raise

    samples = load_samples()
    n_img = len([p for p in os.listdir(cfg.DATA_DIR)
                 if p.lower().endswith(".jpg")])
    if n_img != len(samples):
        log("[警告] images/ 里有 {0} 张图，但 coords.json 有 {1} 条记录。"
            "两者必须一致，建议清空 images/ 后重采。".format(n_img, len(samples)))

    log("[参数] 步长 {0}°  速度 {1}  软限位 {2}  刷新模式已开".format(
        args.step, args.speed, cfg.JOINT_LIMITS))
    log("[检测] 后端 {0}".format(tagdetect.BACKEND))
    if "aruco" in tagdetect.BACKEND and cfg.BLACK_BORDER != 2:
        log("=" * 62)
        log("[警告] 正在使用 OpenCV aruco 兜底后端 —— 它对这种小 tag"
            "（约 50 px）几乎整片漏检，")
        log("        表现就是画面里板子很清楚，却一直是 tags 0/36。")
        log("        首选 C++ 后端没编译或没装 Python 绑定，先执行其中一个：")
        log("            cd ../apriltag_handeye && bash setup.sh        # 编译 C++（推荐）")
        log("            pip3 install --user pupil-apriltags            # 或装 Python 兜底")
        log("        装完重跑本脚本；要确认是后端问题，跑 python3 probe_detect.py")
        log("=" * 62)
    log("[判据] 硬门槛: tags ≥{0} 个、重投影 ≤{1:.1f}px、距离 {2:.2f}~{3:.2f}m；"
        "质量参考: tags ≥{4} 个、边长 ≥{5:.0f}px（不达标只提示，照样保存）".format(
            cfg.MIN_TAGS, cfg.MAX_REPROJ_PX, cfg.MIN_BOARD_DIST_M,
            cfg.MAX_BOARD_DIST_M, cfg.MIN_TAGS_GOOD, cfg.MIN_TAG_EDGE_GOOD_PX))
    log("[提示] 画面左下 READY 为绿才能拍；红色会告诉你差在哪一项，"
        "不合格的图不会写盘")
    log(HELP_TEXT)
    log("提示：先点一下图像窗口再按键。已存 {0} 组，按 c 拍第 {1} 张。".format(
        len(samples), len(samples)))

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, cfg.CALIB_WIDTH, cfg.CALIB_HEIGHT)

    actual = list(angles)
    banner = None
    banner_until = 0.0
    last_read = 0.0
    last_detect = 0.0
    status = None
    fail_streak = 0

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                fail_streak += 1
                if fail_streak > 200:
                    raise RuntimeError(
                        "连续取不到图像，检查相机是否被别的进程占用")
                time.sleep(0.01)
                continue
            fail_streak = 0

            now = time.time()
            if now - last_read >= 0.5:
                got = read_angles(mc)
                if got:
                    actual = got
                last_read = now

            # 每 0.3s 更新一次预览结论。预览只跑前两档预处理（快），
            # 按 c 时才会跑完整四档，所以偶尔会出现「预览红、实拍却过」
            if now - last_detect >= 0.3:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                status = tagdetect.evaluate(gray, detect, tag_points,
                                            max_variants=2)
                last_detect = now

            draw_overlay(frame, jogger, actual, len(samples), status,
                         banner if now < banner_until else None)
            try:
                cv2.imshow(WIN, frame)
            except cv2.error:
                # 用户把窗口关掉（点了 ×）才会走到这里
                log("[退出] 图像窗口已关闭")
                break

            key = cv2.waitKey(1) & 0xFF
            if key != 255:
                char = chr(key).lower() if 32 <= key < 127 else ""

                if key == 27:                      # ESC
                    break
                elif char == "c":
                    jogger.flush(force=True)       # 先把手上的目标发下去
                    ok_save, msg, res = save_sample(
                        cap, mc, samples, detect, tag_points)
                    log("[拍照] " + msg)
                    if res is not None:
                        for reason in res["reasons"]:
                            log("         ✗ " + reason)
                        for text in res["warns"]:
                            log("         ! " + text)
                        if res["ok"] and "min_rot_deg" in res:
                            log("         ✓ tags {0}  与已存样本最小差 {1:.1f}° / "
                                "{2:.0f}mm".format(
                                    res["n_tag"], res["min_rot_deg"],
                                    res["min_trans_mm"]))
                    banner = ("SAVED {0:03d}".format(len(samples) - 1)
                              if ok_save else "REJECTED")
                    banner_until = time.time() + 1.2
                elif char == "p":
                    log("[状态] 角度 {0}  坐标 {1}  错误码 {2}".format(
                        actual, read_coords(mc), mc.get_error_information()))
                elif char == "?":
                    log(HELP_TEXT)
                else:
                    jogger.jog(char)

            jogger.flush()                          # 限速下发

    except KeyboardInterrupt:
        log("[中断] 收到 Ctrl+C")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        try:
            stop_robot(mc)
        except Exception:
            pass
        if samples:
            write_coords(samples)                   # 兜底再写一次
        log("[退出] 共 {0} 组有效样本".format(len(samples)))
        log("[退出] 图片与位姿: {0}".format(cfg.DATA_DIR))
        try:
            log("[退出] 错误码: {0}".format(mc.get_error_information()))
        except Exception:
            pass
        mc.close()
        log("下一步用C++工程apriltag_handeye进行标定")


if __name__ == "__main__":
    main()
