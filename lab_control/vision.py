"""Shared calibration, camera and stable image sampling for labs 08–11."""
import json
import math
from . import motion, robot_link
from .grasp import pose_at, observation_pose
import os
import sys
import time
import cv2
import numpy as np


def open_camera(index=0, width=640, height=480):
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
    try:
        if not cap.isOpened():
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
            raise RuntimeError("相机 %d 已打开但读不到画面（可能被占用或驱动异常）" % index)

        h, w = frame.shape[:2]
        if (w, h) != (width, height):
            raise RuntimeError("相机实际分辨率 %dx%d，与期望 %dx%d 不同（会影响像素与毫米的换算）"
                % (w, h, width, height))
        return cap
    except BaseException:
        cap.release()
        raise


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
    if frame.shape[:2] != (480, 640):
        raise RuntimeError("采集期间相机分辨率改变，停止实验")
    return frame

def calibration(path, require_handeye):
    with open(path, encoding="utf-8-sig") as stream:
        cfg = json.load(stream)
    cam = cfg["camera"]
    K = cam["K"] = np.array(cam["K"], dtype=float)
    dist = cam["dist"] = np.array(cam["distortion"], dtype=float)
    if ((cam["width"], cam["height"]) != (640, 480) or K.shape != (3, 3)
            or not np.isfinite(K).all() or not np.isfinite(dist).all() or dist.size != 5
            or not (0 < cam["cx"] < 640 and 0 < cam["cy"] < 480 and min(cam["fx"], cam["fy"]) > 0)
            or not np.allclose(K, [[cam["fx"], 0, cam["cx"]], [0, cam["fy"], cam["cy"]], [0,0,1]])):
        raise ValueError("相机标定无效，检查 640×480 分辨率、主点、焦距和畸变系数")
    he = cfg.get("handeye") or {}
    if require_handeye or "T_ee_cam_mm" in he:
        T = np.array(he.get("T_ee_cam_mm"), dtype=float)
        if (T.shape != (4,4) or not np.isfinite(T).all() or not np.allclose(T[3], [0,0,0,1])
                or not np.allclose(T[:3,:3].T @ T[:3,:3], np.eye(3), atol=1e-4)
                or np.linalg.det(T[:3,:3]) <= 0 or not 1 <= np.linalg.norm(T[:3,3]) <= 200
                or ("translation_mm" in he and not np.allclose(T[:3,3], he["translation_mm"], atol=.01))):
            raise ValueError("手眼矩阵缺失或无效，请核对当前相机安装和毫米标定，禁止抓取")
        he["T_ee_cam"] = T
    return cfg


def stable_capture(cap, common, detect, clock, flush, settle, tries, stable_px):
    common.flush_camera(cap, flush)
    total = max(1, int(tries))
    samples = []
    seen = 0
    last_span = None
    frame = None
    for attempt in range(1, total + 1):
        clock.sleep(settle)
        frame = common.grab_frame(cap, discard=0)
        det = detect(frame)
        if det is None:
            samples.clear()
            continue
        seen += 1
        samples = (samples + [det])[-3:]
        if len(samples) == 3:
            span_u = max(d["u"] for d in samples) - min(d["u"] for d in samples)
            span_v = max(d["v"] for d in samples) - min(d["v"] for d in samples)
            last_span = (span_u, span_v)
            if span_u <= stable_px and span_v <= stable_px:
                if max(span_u, span_v) > 3.0 or attempt > 3:
                    print(f"[视觉采样] 连续 3 帧抖动 (du={span_u:.2f} px, dv={span_v:.2f} px)，"
                          f"第 {attempt}/{total} 帧通过（阈值 {stable_px:.1f} px）", flush=True)
                return frame, dict(det, stable_u_px=float(span_u), stable_v_px=float(span_v),
                                   stable_tries=attempt)
    if seen == 0:
        print(f"[视觉采样] 连续 {total} 帧未检测到目标", flush=True)
    elif last_span is not None:
        print(f"[视觉采样] 检测到 {seen}/{total} 帧，但连续 3 帧抖动 "
              f"(du={last_span[0]:.2f} px, dv={last_span[1]:.2f} px) 超过阈值 {stable_px:.1f} px", flush=True)
    else:
        print(f"[视觉采样] 仅检测到 {seen}/{total} 帧，未凑满连续 3 帧", flush=True)
    return frame, None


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
        raise ValueError("缺少手眼标定，禁止抓取")
    t = [float(T[0][3]), float(T[1][3]), float(T[2][3])]
    R = rpy_matrix(args.rx, args.ry, args.rz)
    v = R @ np.array(t, dtype=float)
    return float(v[0]), float(v[1])

def calibrate_view(mc, cap, args, win, capture):
    """Calibrate each axis from its own measured baseline and stable images."""
    scale = {}
    for idx, axis, pixel in [(0, "x", "v"), (1, "y", "u")]:
        base = motion.verify_observation(mc, observation_pose(args))
        frame, det = capture(cap)
        if win is not None:
            win.show(frame, det, "calib: base")
        if det is None:
            raise RuntimeError("观察位目标丢失或不稳定，请检查摆放和光照")
        if not idx:
            scale.update(u0=det["u"], v0=det["v"])
        target = pose_at(*base[:3], args)
        target[idx] += args.probe_mm
        actual = motion.move_to(mc, target, args, "粗测+" + axis.upper(),
                                pos_tol=motion.VISION_XY_TOL, horizontal=True)
        frame, moved = capture(cap)
        if win is not None:
            win.show(frame, moved, "calib: +" + axis)
        motion.move_to(mc, pose_at(*base[:3], args), args, "粗测回位",
                       pos_tol=motion.VISION_XY_TOL, horizontal=True)
        if moved is None:
            raise RuntimeError("粗测移动后目标丢失或不稳定")
        delta = moved[pixel] - det[pixel]
        travel = actual[idx] - base[idx]
        robot_link.log(
            f"[粗测 {axis.upper()}] 基准 {base[idx]:.1f} → 实测 {actual[idx]:.1f} mm "
            f"(位移 {travel:+.2f} mm)，像素 {det[pixel]:.2f} → {moved[pixel]:.2f} "
            f"(Δ{pixel}={delta:+.2f} px)")
        if abs(delta) < 3 or travel < args.probe_mm * .5:
            raise RuntimeError(
                f"粗测 {axis.upper()} 像素变化 ({delta:+.2f} px) 或轴向位移 ({travel:+.2f} mm) 不足，停止后续动作")
        scale["k"+axis] = travel / abs(delta)
        scale["s"+axis] = 1. if delta > 0 else -1.
    ratio = max(scale["kx"], scale["ky"]) / min(scale["kx"], scale["ky"])
    scale["ratio"] = float(ratio)
    if ratio > 1.5:
        robot_link.log(
            f"[粗测提示] 两轴比例相差 {ratio:.2f} 倍 (kx={scale['kx']:.4f}, ky={scale['ky']:.4f} mm/px，"
            f"可能受机械臂残差或微移影响)；不中止实验，继续并如实记录")
    robot_link.log(f"[粗测] {scale}")
    return scale


def align_over_object(mc, cap, args, scale, cfg, label, win, capture):
    cam = cfg["camera"]
    tu, tv = float(cam["cx"]), float(cam["cy"])
    tol = float(args.align_tol)
    pose = robot_link.read_coords(mc)
    last = None
    stalled = False
    for it in range(1, int(args.align_iters) + 1):
        frame, det = capture(cap)
        if win is not None:
            if det is None:
                win.show(frame, None, "align: no target")
            else:
                win.show(frame, det, "align err u=%+.1f v=%+.1f px"
                         % (det["u"] - tu, det["v"] - tv))
        if det is None:
            robot_link.log("[%s] 第 %d 次：目标丢失或不稳定" % (label, it))
            return None
        du = det["u"] - tu
        dv = det["v"] - tv
        last = (det["u"], det["v"], du, dv)
        if abs(du) <= tol and abs(dv) <= tol:
            robot_link.log("[%s] 对准：u=%.1f v=%.1f，误差 (%.2f, %.2f) px，用了 %d 次"
                       % (label, det["u"], det["v"], du, dv, it))
            return {"ok": True, "u": det["u"], "v": det["v"],
                    "u_err": du, "v_err": dv, "pose": pose, "iter": it}
        # 负反馈：图像偏大就把相机往对应方向挪
        dx = -dv * scale["kx"] * scale["sx"] * float(args.align_gain)
        dy = -du * scale["ky"] * scale["sy"] * float(args.align_gain)
        lim = float(args.max_step)
        dx = max(-lim, min(lim, dx))
        dy = max(-lim, min(lim, dy))
        tgt = pose_at(pose[0] + dx, pose[1] + dy, args.obs_z, args)
        if stalled or it == int(args.align_iters):
            break  # 不能用移动前的旧画面批准下降
        before = pose
        pose = motion.move_to(mc, tgt, args, label, mode=1, pos_tol=motion.VISION_XY_TOL,
                              horizontal=True, visual_step=True)
        stalled = math.dist(pose[:2], before[:2]) <= motion.MIN_TRAVEL_MM + 1e-6
    robot_link.log("[%s] 未收敛：最后误差 (%s)" % (label, last))
    return None
