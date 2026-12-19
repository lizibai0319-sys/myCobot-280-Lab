#!/usr/bin/env python3
"""
USB 相机自检（探测节点 + 抓一帧存盘）
========================================================================
作用    : 确认末端相机能不能正常出图（Linux/WSL 与 Windows 均可）
          逐个试视频节点（Linux /dev/video0/1；Windows 索引 0/1），找到第一个能出图的节点，
          抓一帧存成 camera_test.jpg
前置条件: Linux/WSL：相机 USB 已 attach 到 WSL、用户在 video 组、ROS usb_cam 未占用；
          Windows：摄像头驱动正常、未被其他程序占用。
运行    : python3 -u test_camera.py     # Windows 用 python -u test_camera.py
风险    : 无 —— 不涉及机械臂动作
注意    : UVC 相机常有两个节点，只有一个真正出图，另一个是 metadata 节点
========================================================================
"""
import os
import sys

import cv2

WINDOWS = sys.platform.startswith("win")
MAC = sys.platform == "darwin"
DEVICES = [0, 1] if WINDOWS or MAC else ["/dev/video0", "/dev/video1"]
if (WINDOWS or MAC) and os.environ.get("MYCOBOT_CAM"):
    DEVICES = [int(os.environ["MYCOBOT_CAM"])]
BACKEND = cv2.CAP_AVFOUNDATION if MAC else cv2.CAP_DSHOW if WINDOWS else cv2.CAP_V4L2
# 图片存到脚本所在目录，避免受当前工作目录影响
OUT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_test.jpg")


def probe_device(device):
    """
    尝试打开一个视频节点并读一帧。

    参数:
        device —— 相机标识：Linux/WSL 为设备节点路径（如 /dev/video0），Windows 为整数索引
    返回:
        成功 —— 读到的图像帧（numpy 数组）
        失败 —— None（打不开或读不到画面）
    说明:
        Linux 强制 CAP_V4L2：OpenCV 默认走 GStreamer，在 WSL 下会卡死；
        Windows 用 CAP_DSHOW，避免默认后端打开慢或读不到帧。
    """
    cap = cv2.VideoCapture(device, BACKEND)
    if not cap.isOpened():
        print(f"[跳过] {device} 打不开", flush=True)
        cap.release()
        return None

    ok, frame = cap.read()
    if not ok or frame is None:
        print(f"[跳过] {device} 能打开但读不到画面", flush=True)
        cap.release()
        return None

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    print(f"[可用] {device}  {w}x{h}  {fps:.1f}fps", flush=True)
    cap.release()
    return frame


def main():
    """
    逐个探测视频节点，用第一个能出图的节点保存一帧。

    参数:
        无
    返回:
        无
    异常:
        两个节点都读不到画面时抛 RuntimeError，按平台提示排查方向
    """
    for dev in DEVICES:
        frame = probe_device(dev)
        if frame is None:
            continue
        # Windows 下 cv2.imwrite 不支持中文路径，改用 imencode + tofile
        ok_enc, buf = cv2.imencode(".jpg", frame)
        if not ok_enc:
            raise RuntimeError(f"图像编码失败：{OUT_PATH}")
        buf.tofile(OUT_PATH)
        print(f"[保存] {OUT_PATH}", flush=True)
        print("相机正常，打开图片查看画面。", flush=True)
        return

    if MAC:
        raise RuntimeError(f"相机 {DEVICES} 读不到画面。检查系统设置 → 隐私与安全性 → 相机，授权终端并重新启动。")
    if WINDOWS:
        raise RuntimeError(f"相机 {DEVICES} 读不到画面，请检查相机权限以及是否被其他程序占用")
    raise RuntimeError("两个节点都读不到画面，检查 usbipd attach 和相机权限（video 组）")


if __name__ == "__main__":
    main()
