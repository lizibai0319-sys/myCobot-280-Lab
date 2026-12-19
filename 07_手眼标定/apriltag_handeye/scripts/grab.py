#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""抓图小工具：从 UVC 相机存一张（或多张）图，用于阶段 1/2 的离线测试。

用法：
    python3 grab.py                          # 存到 ../images/000.jpg
    python3 grab.py --n 5                    # 连存 5 张 000..004
    python3 grab.py --cam 2 --out /tmp/a.jpg # 指定相机与路径
    python3 grab.py --preview                # 先预览，按空格存图、q 退出

注意：分辨率固定 640x480，必须与 camera_board.ini 里的 width/height 一致。
"""

import argparse
import os
import sys
import time

import cv2


def open_cam(index):
    cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit("打不开相机 %d，请检查编号和相机权限" % index)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    for _ in range(8):          # 预热，等自动曝光稳定
        cap.read()
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print("实际分辨率 %dx%d" % (w, h))
    if (w, h) != (640, 480):
        print("[WARN] 不是 640x480，与 camera_board.ini 的内参不匹配")
    return cap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  "..", "images", "000.jpg"))
    ap.add_argument("--n", type=int, default=1, help="连存几张，文件名自动加序号")
    ap.add_argument("--delay", type=float, default=1.0, help="两张之间的间隔秒数")
    ap.add_argument("--preview", action="store_true", help="预览模式：空格存图，q 退出")
    args = ap.parse_args()

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    cap = open_cam(args.cam)
    stem, ext = os.path.splitext(args.out)
    if not ext:
        ext = ".jpg"

    saved = 0
    try:
        if args.preview:
            print("预览：空格存图，q 退出")
            while True:
                ok, frame = cap.read()
                if not ok:
                    continue
                cv2.imshow("grab", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord(" "):
                    path = "%s_%03d%s" % (stem, saved, ext)
                    cv2.imwrite(path, frame)
                    print("已存 %s" % path)
                    saved += 1
                elif key == ord("q"):
                    break
        else:
            for i in range(args.n):
                ok, frame = cap.read()
                if not ok or frame is None:
                    print("[WARN] 第 %d 帧读取失败，跳过" % i)
                    continue
                path = args.out if args.n == 1 else "%s_%03d%s" % (stem, i, ext)
                cv2.imwrite(path, frame)
                print("已存 %s  %dx%d" % (path, frame.shape[1], frame.shape[0]))
                saved += 1
                if i + 1 < args.n:
                    time.sleep(args.delay)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()
    print("共存 %d 张" % saved)


if __name__ == "__main__":
    main()
