"""Camera, calibration, detection and CSV utilities."""
import math
import os
import sys

# Embedded Python ignores PYTHONPATH. Load lab_control from this installation.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import time

import cv2
import numpy as np


# 默认串口；Windows 上用 --port COMx 覆盖，或先 set MYCOBOT_PORT=COMx


CAM_W = 640
CAM_H = 480
CAM_CX = CAM_W // 2
CAM_CY = CAM_H // 2

# 金桔 RGB 判定门槛（由 金桔.jpg 采样得出：金桔 R≈165 G≈113 B≈31，H≈18、S≈224；
# 木桌、白色机械臂、黑线、银色底座都不满足；手/皮肤 B 高，靠 B 上限排除）
# 光照变了认不出来时改这里；先用 grasp_kumquat.py probe --mask 看实时掩码
KUMQUAT_R_MIN = 110         # 红通道下限
KUMQUAT_G_MIN = 60          # 绿通道下限
KUMQUAT_R_MINUS_B_MIN = 60  # R-B 下限（橙黄 vs 灰白/黑）
KUMQUAT_G_MINUS_B_MIN = 25  # G-B 下限
KUMQUAT_B_MAX = 100         # 蓝通道上限（金桔 B≈31；手/皮肤 B 高，靠它排除）
MIN_KUMQUAT_AREA = 300      # 最小连通域面积（像素），小于当没看到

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
# 相机与检测部分
# --------------------------------------------------------------------------

from lab_control.vision import open_camera, grab_frame, calibration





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


def kumquat_mask(frame):
    """
    从 BGR 画面里按 RGB 门槛提取金桔区域，并做开闭运算去掉噪点。

    参数:
        frame —— BGR 图像（OpenCV 顺序：B=0, G=1, R=2）
    返回:
        单通道二值掩码（uint8，金桔=255）
    说明:
        判据：R≥110、G≥60、B≤100、R-B≥60、G-B≥25、R>G；
        门槛来自 金桔.jpg 采样（金桔 R≈165 G≈113 B≈31）。
    """
    b = frame[:, :, 0].astype(np.int16)
    g = frame[:, :, 1].astype(np.int16)
    r = frame[:, :, 2].astype(np.int16)
    cond = ((r >= KUMQUAT_R_MIN) & (g >= KUMQUAT_G_MIN)
            & (b <= KUMQUAT_B_MAX)
            & ((r - b) >= KUMQUAT_R_MINUS_B_MIN)
            & ((g - b) >= KUMQUAT_G_MINUS_B_MIN)
            & (r > g))
    mask = (cond.astype(np.uint8) * 255)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def detect_kumquat(frame):
    """
    找到画面里最大的金桔，返回它的中心像素坐标。

    参数:
        frame —— BGR 图像
    返回:
        字典 {"u", "v", "area", "box"}；u = 横向/列索引（向右为正），
        v = 纵向/行索引（向下为正），与 OpenCV (x, y) 同序（数组索引为 img[v, u]）；
        没找到或面积小于 MIN_KUMQUAT_AREA 时返回 None
    """
    mask = kumquat_mask(frame)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None

    target = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(target))
    if area < MIN_KUMQUAT_AREA:
        return None

    rect = cv2.minAreaRect(target)
    box = cv2.boxPoints(rect)
    u = float(rect[0][0])
    v = float(rect[0][1])
    return {"u": u, "v": v, "area": area, "box": box}


def draw_detection(frame, det):
    """
    在画面上画出图像中心（黄十字）、检测到的金桔中心（红点）和连线，原地修改并返回。

    参数:
        frame —— BGR 图像
        det   —— detect_kumquat 的返回值，可为 None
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
        cv2.putText(frame, "no kumquat target", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    return frame


# --------------------------------------------------------------------------
# 标定参数部分（相机内参 + 手眼 T_ee_cam，统一读 calibration.json）
# --------------------------------------------------------------------------

CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")


def load_calibration(path=CALIB_PATH):
    return calibration(path, require_handeye=True)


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

from lab_control.batch import read_rows
