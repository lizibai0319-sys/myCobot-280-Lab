#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
检测后端与编码族体检（不连机械臂、不改任何标定数据）
=====================================================
作用:
    一次性回答「为什么画面里板子很清晰，却 0 个 tag」：
      1. 打印实际选中的检测后端，以及其余后端为什么不可用；
      2. 抓一帧真实相机图，存成 probe/frame.png（供离线复现）；
      3. 对这一帧，用每个可用的检测后端 × 每个编码族各跑一遍，打印检出个数；
      4. 顺带跑一遍 tagdetect.evaluate()，复现采集界面看到的判定。
    双格黑边的 36h11 板以 OpenCV 或 cpp 后端的位姿质检为准。

前置条件:
    相机可用（/dev/video0），不需要机械臂、不需要 ROS。

运行:
    cd 07_手眼标定/capture_handeye
    python3 probe_detect.py                 # 默认相机 0
    python3 probe_detect.py --cam 0 --save-dir probe

输出:
    终端表格 + probe/frame.png（原始彩色帧）+ probe/frame_gray.png（灰度帧）
=====================================================================
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np

import handeye_config as cfg
import tagdetect


# 逐个试的编码族。36h11 是 kalibr AprilGrid 用的族，排第一。
FAMILIES = [
    "tag36h11",
    "tag36h10",
    "tag25h9",
    "tag16h5",
    "tagStandard41h12",
    "tagStandard52h13",
]


def log(text):
    """打印一行并立刻刷新，避免输出缓冲让人以为卡住。"""
    print(text, flush=True)


def open_camera(index):
    """
    按 MJPEG 打开相机（与 handeye_capture 一致，避开 GStreamer 卡死）。

    输入:
        index : 相机序号
    输出:
        cv2.VideoCapture
    异常:
        RuntimeError: 打不开
    """
    backend = cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else (
        cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2)
    cap = cv2.VideoCapture(index, backend)
    if sys.platform != "darwin":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.CALIB_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.CALIB_HEIGHT)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError("打不开相机 {0}".format(index))
    return cap


def grab_frame(cap, warmup=15):
    """
    丢掉前若干帧再取一帧（MJPG 前几帧常是空的或曝光未收敛）。

    输入:
        cap    : cv2.VideoCapture
        warmup : 丢弃帧数
    输出:
        BGR 帧；取不到返回 None
    """
    frame = None
    for _ in range(warmup):
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
        time.sleep(0.02)
    return frame


def env_report():
    """
    打印环境信息：OpenCV 版本、各后端 import 情况、最终选中的后端。

    输出:
        无（只打印）
    """
    log("OpenCV: {0}".format(cv2.__version__))

    for name in ("pupil_apriltags", "apriltag"):
        try:
            mod = __import__(name)
            log("{0}: OK  ({1})".format(name, getattr(mod, "__file__", "?")))
        except Exception as exc:
            log("{0}: 不可用 -- {1}".format(name, exc))

    log("cv2.aruco: {0}".format("有" if hasattr(cv2, "aruco") else "没有"))

    # make_detector(prefer=...) 会自动降级，这里逐个探一遍谁真的能用
    for prefer in ("cpp", "pupil", "apriltag", "aruco"):
        try:
            tagdetect.make_detector(prefer)
            log("  后端 {0:8s} -> 可用".format(prefer))
        except Exception as exc:
            first = str(exc).splitlines()[0]
            log("  后端 {0:8s} -> 不可用（{1}）".format(prefer, first))
    log("cpp pose 路径: {0}".format(tagdetect.find_cpp_pose() or "未找到（先在 07_手眼标定/apriltag_handeye 执行 bash setup.sh 编译）"))

    detect = tagdetect.make_detector()
    log("实际选中后端: {0}".format(tagdetect.BACKEND))
    return detect


def pupil_sweep(gray):
    """
    用 pupil_apriltags 逐个编码族试检，打印检出个数（原图与 2x 各一次）。

    输入:
        gray : 灰度帧
    输出:
        dict: {family: (count_x1, count_x2)}；pupil 不可用时返回空字典
    """
    try:
        from pupil_apriltags import Detector
    except Exception:
        log("pupil_apriltags 不可用，跳过编码族逐一试检")
        return {}

    bigger = cv2.resize(gray, None, fx=2.0, fy=2.0,
                        interpolation=cv2.INTER_CUBIC)
    out = {}
    for family in FAMILIES:
        try:
            det = Detector(families=family, nthreads=2, quad_decimate=1.0,
                           refine_edges=1, decode_sharpening=0.25)
        except Exception as exc:
            out[family] = ("init-fail", str(exc).splitlines()[0])
            continue
        n1 = len(det.detect(gray))
        n2 = len(det.detect(bigger))
        out[family] = (n1, n2)
    return out


def aruco_sweep(gray):
    """
    用 cv2.aruco 逐个字典试检（兜底后端到底能检出多少）。

    输入:
        gray : 灰度帧
    输出:
        dict: {dict_name: count}；cv2.aruco 不可用时返回空字典
    """
    if not hasattr(cv2, "aruco"):
        return {}

    bigger = cv2.resize(gray, None, fx=2.0, fy=2.0,
                        interpolation=cv2.INTER_CUBIC)
    # 用 tagdetect 里那套宽参数，保证这里量到的就是实际兜底能力
    params = tagdetect.make_aruco_params()
    out = {}
    for name in ("DICT_APRILTAG_36h11", "DICT_APRILTAG_25h9",
                 "DICT_6X6_250", "DICT_4X4_50"):
        dict_id = getattr(cv2.aruco, name, None)
        if dict_id is None:
            continue
        d = cv2.aruco.getPredefinedDictionary(dict_id)
        detect = tagdetect.aruco_detect(d, params)
        n1 = len(detect(gray)[0])
        n2 = len(detect(bigger)[0])
        out[name] = (n1, n2)
    return out


def main():
    """
    体检主流程：环境 -> 抓帧 -> 各后端试检 -> 复现 evaluate。

    输出:
        无（打印 + 存 2 张图）
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--cam", type=int, default=cfg.CAM_INDEX)
    parser.add_argument("--save-dir",
                        default=os.path.join(os.path.dirname(
                            os.path.abspath(__file__)), "probe"))
    parser.add_argument("--frames", type=int, default=20,
                        help="抓帧时丢弃的前置帧数")
    args = parser.parse_args()

    log("=" * 60)
    detect = env_report()
    log("=" * 60)

    cap = open_camera(args.cam)
    try:
        frame = grab_frame(cap, args.frames)
    finally:
        cap.release()
    if frame is None:
        raise RuntimeError("取不到图像")

    os.makedirs(args.save_dir, exist_ok=True)
    p_color = os.path.join(args.save_dir, "frame.png")
    p_gray = os.path.join(args.save_dir, "frame_gray.png")
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    tagdetect.save_image(p_color, frame)
    tagdetect.save_image(p_gray, gray)
    log("帧 {0}x{1}  亮度均值 {2:.1f}  已存: {3}".format(
        frame.shape[1], frame.shape[0], float(gray.mean()), p_color))

    log("-" * 60)
    log("pupil_apriltags 逐族试检（x1 / x2）：")
    res = pupil_sweep(gray)
    if not res:
        log("  跳过")
    for family in FAMILIES:
        if family not in res:
            continue
        value = res[family]
        if isinstance(value, tuple) and isinstance(value[0], str):
            log("  {0:20s} init 失败: {1}".format(family, value[1]))
        else:
            log("  {0:20s} x1={1:2d}  x2={2:2d}".format(
                family, value[0], value[1]))

    log("-" * 60)
    log("cv2.aruco 逐字典试检（x1 / x2）：")
    ares = aruco_sweep(gray)
    if not ares:
        log("  跳过（没有 aruco 或没有这些字典）")
    for name in sorted(ares):
        log("  {0:22s} x1={1:2d}  x2={2:2d}".format(name, *ares[name]))

    log("-" * 60)
    log("用当前 tagdetect 复现采集界面的判定：")
    status = tagdetect.evaluate(gray, detect, cfg.aprilgrid_object_points())
    log("  tags={0}  edge={1:.1f}px  reproj={2:.2f}px  dist={3:.2f}m  "
        "variant={4}".format(status["n_tag"], status["edge_px"],
                             status["reproj_px"], status["dist_m"],
                             status["variant"]))
    for reason in status["reasons"]:
        log("  x " + reason)
    for text in status["warns"]:
        log("  ! " + text)

    log("=" * 60)
    log("结论怎么读：")
    log("  · 随附双格黑边板以 DICT_APRILTAG_36h11 和最终位姿质检为准。")
    log("  · pupil 按单格黑边检测，可能返回 0 或误认编码族。")


if __name__ == "__main__":
    main()
