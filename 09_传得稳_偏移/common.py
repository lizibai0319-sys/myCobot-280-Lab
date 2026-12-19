#!/usr/bin/env python3
"""
课题实验公共模块（抓得准 / 传得稳 / 动得顺 三个课题共用，各文件夹内放一份副本）
========================================================================
内容:
  1) 机械臂: 连接、清状态、阻塞移动、读坐标
  2) 相机  : 打开、抓帧、绿色方块检测（HSV 阈值）、画面标注
  3) 数据  : 公共 8 列 CSV 的表头、追加、编号
不包含任何自动运动的代码，所有动作由各课题脚本自己调用。
========================================================================
"""
import csv
import json
import math
import os
import sys
import time

import cv2
import numpy as np

BAUD = 115200
# 默认串口；Windows 上用 --port COMx 覆盖，或先 set MYCOBOT_PORT=COMx
DEFAULT_PORT = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")

CAM_W = 640
CAM_H = 480
CAM_CX = CAM_W // 2
CAM_CY = CAM_H // 2

# 绿色方块 HSV 范围（与教学演示代码3 完整抓取流程.py 一致）：
# 光照变了认不出来时改这里；先用 scale_k.py probe --mask 看实时掩码
GREEN_LOWER = (35, 70, 50)
GREEN_UPPER = (85, 255, 255)
MIN_GREEN_AREA = 300        # 最小连通域面积（像素），小于当没看到

# 公共 8 列（三人共用，不改名、不改顺序、不改单位）
COMMON_COLS = [
    "trial_id", "student_id", "object_type", "height_z",
    "bias_or_gain_setting", "success", "damage", "notes",
]


def log(msg):
    """
    统一输出并强制刷新，避免缓冲导致"看不到输出"。

    参数:
        msg —— 要打印的内容
    返回:
        无
    """
    print(msg, flush=True)


def fmt_num(value, nd=3):
    """
    把数字格式化成保留 nd 位小数的字符串；None / 空值返回空串。

    参数:
        value —— 数字、字符串或 None
        nd    —— 小数位数
    返回:
        字符串
    """
    if value is None or value == "":
        return ""
    try:
        return ("%." + str(int(nd)) + "f") % float(value)
    except (TypeError, ValueError):
        return str(value)


def ensure_dir(path):
    """
    确保目录存在（path 为空或已存在时什么都不做）。

    参数:
        path —— 目录路径
    返回:
        无
    """
    if path and not os.path.isdir(path):
        os.makedirs(path)


# --------------------------------------------------------------------------
# 机械臂部分
# --------------------------------------------------------------------------

def connect_robot(port, baud=BAUD, retries=3):
    """
    打开串口并做一次通信自检（pymycobot 4.0.8 没有 is_controller_connected）。

    参数:
        port    —— 串口设备，如 /dev/ttyACM0 或 COM5
        baud    —— 波特率，M5 固定 115200
        retries —— get_angles 重试次数
    返回:
        MyCobot280 实例
    异常:
        RuntimeError —— 读不到 6 个关节角，说明通信不通
    说明:
        仅离线 analyze 不需要导入 pymycobot 或连接机械臂。
    """
    from pymycobot import MyCobot280

    mc = MyCobot280(port, baud)
    angles = None
    for _ in range(retries):
        try:
            angles = mc.get_angles()
        except Exception:
            angles = None
        if isinstance(angles, list) and len(angles) == 6:
            return mc
        time.sleep(0.3)
    raise RuntimeError(
        "机械臂通信失败：%s 无有效应答。依次检查：\n"
        "  1) 串口号对不对（Mac 查看 /dev/cu.*，Windows 查看设备管理器，WSL 查看 /dev/ttyACM*）\n"
        "  2) 机械臂是否上电、底座屏幕是否 Atom:ok\n"
        "  3) 串口是否被其他程序/ROS 节点占用\n"
        "  4) Windows 是否需要装 CH340 驱动" % port
    )


def motion_state(mc):
    """状态异常立即中止，不能把通信失败当成已停稳。"""
    power, paused = mc.is_power_on(), mc.is_paused()
    moving, error = mc.is_moving(), mc.get_error_information()
    if power != 1 or paused != 0 or moving not in (0, 1) or error != 0:
        raise RuntimeError(f"上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}。请检查控制器")
    return moving


def prepare_robot(mc):
    """GUI/菜单已处理残留暂停和错误；这里不重复 stop 或清错。"""
    if motion_state(mc):
        raise RuntimeError("机械臂仍在运动，未启动 09")
    fresh = mc.get_fresh_mode()
    if fresh == 0:
        mc.set_fresh_mode(1)
        time.sleep(0.3)
        fresh = mc.get_fresh_mode()
    if fresh != 1:
        raise RuntimeError(f"刷新模式回读异常 {fresh}")


def angle_diff(a, b):
    """
    两个角度（度）之间的最小夹角，返回 0~180。

    参数:
        a, b —— 角度（度）
    返回:
        夹角绝对值（度）
    """
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


def pose_error(actual, target):
    """
    比较实际坐标与目标坐标的差。

    参数:
        actual —— 实际 [x, y, z, rx, ry, rz]
        target —— 目标 [x, y, z, rx, ry, rz]
    返回:
        (位置误差 mm, 三个姿态角里最大的误差 度)
    """
    pos = math.sqrt(sum((float(actual[i]) - float(target[i])) ** 2 for i in range(3)))
    ang = max(angle_diff(actual[i], target[i]) for i in range(3, 6))
    return pos, ang


def read_coords(mc, retries=3):
    """
    回读末端坐标 [x, y, z, rx, ry, rz]（mm 与度）。

    参数:
        mc      —— MyCobot280 实例
        retries —— 重试次数
    返回:
        6 个浮点数的列表
    异常:
        RuntimeError —— 连续读不到合法坐标
    """
    last = None
    for attempt in range(retries):
        try:
            coords = mc.get_coords()
        except Exception:
            coords = None
        last = coords
        if (isinstance(coords, list) and len(coords) == 6
                and all(type(v) in (int, float) and math.isfinite(v) for v in coords)):
            return [float(v) for v in coords]
        if attempt + 1 < retries:
            time.sleep(0.08)
    raise RuntimeError("读取末端坐标失败，最后返回值：%r" % (last,))


def move_coords(mc, target, speed, mode, timeout, pos_tol, ang_tol, settle, label):
    """每段最多发一次。以实际末端位姿和连续静止回读为准，失败由任务中止并停止。"""
    if (len(target) != 6 or not all(math.isfinite(v) for v in target)
            or not math.isfinite(timeout) or not math.isfinite(settle)
            or settle < 0 or timeout <= settle):
        raise RuntimeError("位姿或等待参数无效")
    started = time.monotonic()
    deadline = started + timeout
    log(f"[{label}] 目标 {target}，速度 {speed}，模式 {mode}")
    current = read_coords(mc)
    if motion_state(mc) or time.monotonic() >= deadline:
        raise RuntimeError("无法确认启动前静止，未发送目标")
    pos, ang = pose_error(current, target)
    # 关节模式仅用于观察位。已在观察位时仍需核实停稳，但不重复求解。
    if mode == 0 and pos <= pos_tol and ang <= ang_tol:
        log(f"[{label}] 当前位姿在容差内，仅复核停稳")
    else:
        # 4.0.8 同步接口只等固件到位标志，超时也返回 1。异步写入不会因应答慢而重发。
        mc.send_coords(list(target), int(speed), int(mode), _async=True)
    stable = []
    stable_since = None
    next_log = started
    last = f"初始位姿 {current}"
    while time.monotonic() < deadline:
        time.sleep(0.10)
        actual = read_coords(mc)
        moving = motion_state(mc)
        now = time.monotonic()
        pos, ang = pose_error(actual, target)
        last = f"运动 {moving}，位置误差 {pos:.2f} mm，角度误差 {ang:.2f}°，实测 {actual}"
        if now >= deadline:
            break
        if now >= next_log:
            log(f"[{label} {now-started:.1f}s] {last}")
            next_log = now + 1.0
        if moving or pos > pos_tol or ang > ang_tol:
            stable.clear()
            continue
        if any(dp > 0.5 or da > 0.5 for dp, da in (pose_error(actual, p) for p in stable)):
            stable.clear()
        if not stable:
            stable_since = now
        stable.append(actual)
        if len(stable) >= 3 and now - stable_since >= settle:
            log(f"[{label}已到位] 用时 {now-started:.2f}s，连续 {len(stable)} 次停稳。{last}")
            return actual
    raise RuntimeError(f"{timeout:g}s 内未确认到位，已取消后续动作。{last}")


# --------------------------------------------------------------------------
# 相机与检测部分
# --------------------------------------------------------------------------

def open_camera(index=0, width=CAM_W, height=CAM_H):
    """
    打开相机并预热。

    参数:
        index  —— 相机编号（0 一般是第一个摄像头）
        width  —— 期望宽度，像素
        height —— 期望高度，像素
    返回:
        已打开的 cv2.VideoCapture
    异常:
        RuntimeError —— 打不开或出不了图
    说明:
        macOS 用 AVFoundation、Windows 用 DirectShow、Linux 用 V4L2，避免默认后端卡住；
        要求 640x480（与标定用的内参分辨率一致），Mac 不强制 MJPG。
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
            "相机 %d 打不开：\n"
            "  1) 换个编号试：--cam 1（设备管理器→相机 看是哪一个）\n"
            "  2) 是否被其他程序占用（相机预览、ROS usb_cam 等）\n"
            "  3) Mac 检查终端相机权限，WSL 检查 USB 转发与 video 组" % index
        )
    if sys.platform != "darwin":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    frame = None
    for _ in range(10):
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
        time.sleep(0.05)
    if frame is None:
        cap.release()
        raise RuntimeError("相机 %d 已打开但读不到画面（可能被占用或驱动异常）" % index)

    h, w = frame.shape[:2]
    if (w, h) != (width, height):
        cap.release()
        raise RuntimeError("相机实际分辨率 %dx%d，与期望 %dx%d 不同（会影响像素与毫米的换算）"
            % (w, h, width, height))
    return cap


def grab_frame(cap, discard=2, retries=5):
    """
    抓一帧新画面（先丢弃 discard 帧，避免拿到运动前的旧帧）。

    参数:
        cap     —— cv2.VideoCapture
        discard —— 先丢掉的帧数
        retries —— 读失败时的重试次数
    返回:
        一帧图像（numpy 数组）
    异常:
        RuntimeError —— 一直读不到画面
    """
    for _ in range(int(discard)):
        cap.read()          # 丢掉相机缓冲区里的旧帧

    frame = None
    for _ in range(max(int(retries), 1)):
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
            break
        time.sleep(0.05)
    if frame is None:
        raise RuntimeError("相机读不到画面，检查连接/是否被占用")
    return frame


def flush_camera(cap, seconds=0.4):
    """
    持续抓帧一段时间，把相机缓冲/驱动里积压的旧帧全部排掉。

    参数:
        cap     —— cv2.VideoCapture
        seconds —— 持续时间（秒），建议 ≥ 0.4
    返回:
        无
    说明:
        机械臂停顿期间没有程序读相机，帧会在缓冲里堆积；只丢 2 帧往往不够，
        画面会比机械臂"慢一拍"。连续 grab 一段时间能保证之后读到的是新画面。
    """
    end = time.time() + max(0.0, float(seconds))
    while time.time() < end:
        cap.grab()


def green_mask(frame):
    """
    从 BGR 画面里按 HSV 阈值提取绿色区域，并做开闭运算去掉噪点。

    参数:
        frame —— BGR 图像
    返回:
        单通道二值掩码（uint8，绿色=255）
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(GREEN_LOWER, np.uint8), np.array(GREEN_UPPER, np.uint8))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def detect_green(frame):
    """
    找到画面里最大的绿色目标（绿色方块），返回它的中心像素坐标。

    参数:
        frame —— BGR 图像
    返回:
        字典 {"u", "v", "area", "box"}；u = 横向/列索引（向右为正），
        v = 纵向/行索引（向下为正），与 OpenCV (x, y) 同序（数组索引为 img[v, u]）；
        没找到或面积小于 MIN_GREEN_AREA 时返回 None
    """
    mask = green_mask(frame)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    target = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(target))
    if area < MIN_GREEN_AREA:
        return None

    rect = cv2.minAreaRect(target)
    box = cv2.boxPoints(rect)
    u = float(rect[0][0])
    v = float(rect[0][1])
    return {"u": u, "v": v, "area": area, "box": box}


def draw_detection(frame, det):
    """
    在画面上画出图像中心（黄十字）、检测到的绿色中心（红点）和连线，原地修改并返回。

    参数:
        frame —— BGR 图像
        det   —— detect_green 的返回值，可为 None
    返回:
        画好的 frame
    说明:
        det 的 (u, v) 就是 (列, 行) = OpenCV (x, y)，可直接当 cv2 点用；
        黄十字和屏幕上的 du/dv 用画面几何中心，仅显示用；对中使用标定主点 (cx, cy)。
    """
    cx = frame.shape[1] // 2
    cy = frame.shape[0] // 2
    cv2.drawMarker(frame, (cx, cy), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
    if det is not None:
        box = np.int32(det["box"])
        cv2.drawContours(frame, [box], 0, (255, 0, 0), 2)
        u = int(round(det["u"]))
        v = int(round(det["v"]))
        cv2.circle(frame, (u, v), 5, (0, 0, 255), -1)
        cv2.line(frame, (cx, cy), (u, v), (0, 255, 0), 1)
        cv2.putText(frame, "u=%d v=%d area=%d" % (u, v, int(det["area"])),
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.putText(frame, "du=%d dv=%d" % (u - cx, v - cy),
                    (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    else:
        cv2.putText(frame, "no green target", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    return frame


# --------------------------------------------------------------------------
# 标定参数部分（相机内参 + 手眼 T_ee_cam，统一读 calibration.json）
# --------------------------------------------------------------------------

CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")


def load_calibration(path=CALIB_PATH):
    """
    读取 calibration.json：相机内参（kalibr）+ 手眼标定 T_ee_cam（眼在手上）。

    参数:
        path —— json 路径，默认本文件夹下的 calibration.json
    返回:
        dict：原 json 内容，并追加方便使用的 numpy 字段：
            camera["K"]         3x3 内参矩阵
            camera["dist"]      5 个畸变系数 (k1,k2,p1,p2,k3)
            handeye["T_ee_cam"] 4x4 齐次矩阵（单位 mm，p_ee = T_ee_cam @ p_cam）
    异常:
        FileNotFoundError —— 文件不存在（提示从 08/calibration.json 拷一份）
        ValueError        —— 标定分辨率与当前 CAM_W×CAM_H 不一致，内参作废
    注意:
        只读不校验标定精度；内参只能在标定时的分辨率下使用。
    """
    if not os.path.exists(path):
        raise FileNotFoundError(
            "找不到标定文件：%s\n  把 08_抓得准_比例尺/calibration.json 拷到本文件夹" % path)
    with open(path, "r", encoding="utf-8") as f:
        cfg = json.load(f)

    cam = cfg["camera"]
    w, h = int(cam["width"]), int(cam["height"])
    if (w, h) != (CAM_W, CAM_H):
        raise ValueError(
            "标定分辨率 %dx%d 与程序分辨率 %dx%d 不一致，内参不可用；"
            "把相机分辨率改回 %dx%d 或重新标定" % (w, h, CAM_W, CAM_H, w, h))
    cam["K"] = np.array(cam["K"], dtype=np.float64)
    cam["dist"] = np.array(cam["distortion"], dtype=np.float64)

    he = cfg.get("handeye") or {}
    if "T_ee_cam_mm" in he:
        he["T_ee_cam"] = np.array(he["T_ee_cam_mm"], dtype=np.float64)
    return cfg


def log_calibration(cfg):
    """
    打印当前使用的标定参数摘要（probe / measure 启动时调用，方便核对）。

    参数:
        cfg —— load_calibration() 的返回值
    返回:
        无
    """
    cam = cfg["camera"]
    log("[标定] 相机 %dx%d  fx=%.2f fy=%.2f cx=%.2f cy=%.2f  dist=%s"
        % (int(cam["width"]), int(cam["height"]), cam["fx"], cam["fy"], cam["cx"], cam["cy"],
           ", ".join("%.5g" % v for v in cam["dist"])))
    he = cfg.get("handeye") or {}
    if he:
        t = he.get("translation_mm") or [0.0, 0.0, 0.0]
        log("[标定] 手眼 T_ee_cam: 平移 (%+.1f, %+.1f, %+.1f) mm，rpy=%s，算法 %s，板离散 %.2f mm，%d 帧"
            % (t[0], t[1], t[2], he.get("euler_deg"), he.get("method"),
               he.get("board_spread_norm_mm", float("nan")), he.get("num_samples", 0)))


# --------------------------------------------------------------------------
# CSV 部分
# --------------------------------------------------------------------------

def read_rows(path):
    """
    读 CSV（兼容 Excel 的 utf-8-sig）。

    参数:
        path —— CSV 路径
    返回:
        (表头列表, 行字典列表)；文件不存在时返回 ([], [])
    """
    if not os.path.exists(path):
        return [], []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        fieldnames = list(reader.fieldnames or [])
        rows = list(reader)
    return fieldnames, rows


def next_trial_id(path):
    """
    读已有 CSV 里最大的 trial_id，返回 +1（文件不存在时返回 1）。

    参数:
        path —— CSV 路径
    返回:
        下一个 trial_id（int）
    """
    _, rows = read_rows(path)
    max_id = 0
    for r in rows:
        try:
            max_id = max(max_id, int(float(r.get("trial_id", 0))))
        except (TypeError, ValueError):
            pass
    return max_id + 1


def append_row(path, fieldnames, row):
    """
    把一行数据追加到 CSV（文件不存在时先写表头；每次立即落盘）。

    参数:
        path       —— CSV 路径
        fieldnames —— 表头列表（顺序固定）
        row        —— 行字典，缺的列自动留空
    异常:
        RuntimeError —— 已有文件的表头与 fieldnames 不一致（防止把不同课题写串）
    """
    ensure_dir(os.path.dirname(path))
    exists = os.path.exists(path) and os.path.getsize(path) > 0
    if exists:
        header, _ = read_rows(path)
        if header and header != list(fieldnames):
            raise RuntimeError(
                "CSV 表头不一致，拒绝写入：%s\n  文件表头: %s\n  程序表头: %s"
                % (path, header, list(fieldnames)))
    with open(path, "a" if exists else "w",
              encoding="utf-8" if exists else "utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(fieldnames), extrasaction="ignore")
        if not exists:
            writer.writeheader()
        writer.writerow(row)
