#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
手眼标定 —— 采集数据质检报告（只读，不改任何数据）
=====================================================================
作用:
    把 images/ 里每一张已采集的图，用与 handeye_capture.py 完全相同的
    检测链路（tagdetect.py：多档预处理 + 中心点 PnP）重新算一遍，逐张打印
    tag 数、tag 中位边长、重投影误差、板到相机的距离，并按
    handeye_config.py 第 6 节的判据给出「能不能解算」的结论。

    用来回答两个问题：
      1. 这批图有没有解算价值（tag 太少 / 太小 / 太糊，一眼看出差在哪一项）
      2. 为什么 solve 出的 T_ee_cam 不合理（是数据差还是姿态多样性不足）

运行:
    cd 07_手眼标定/capture_handeye
    python3 debug_tags.py
    python3 debug_tags.py --limit 5          # 只查前 5 张

输出:
    终端：检测后端 + 逐张质量表 + 汇总统计 + 标注图路径
    _debug_tags.png ：把检出角点/中心画在图上（在脚本目录，不污染 images/）

风险:
    无 —— 只读图片，不连机械臂、不写 coords.json
=====================================================================
"""

import argparse
import collections
import glob
import os

import cv2
import numpy as np

import handeye_config as cfg
import tagdetect


def image_stats(gray):
    """
    统计亮度分布，用来判断是否过暗 / 过曝。

    输入:
        gray : 灰度图
    输出:
        文本，形如 'mean=176 dark=3.2% over=0.8%'
    """
    total = float(gray.size)
    dark = float(np.count_nonzero(gray < 40)) / total * 100.0
    over = float(np.count_nonzero(gray > 240)) / total * 100.0
    return "mean={0:5.1f}  dark={1:4.1f}%  over={2:4.1f}%".format(
        float(gray.mean()), dark, over)


def save_annotated(gray, pose, path):
    """
    把检出角点与中心画到图上并存盘，肉眼确认框是否真的套在 tag 上。

    输入:
        gray : 原灰度图
        pose : tagdetect.board_pose() 的结果（用其 corners / centers）
        path : 输出路径
    输出:
        bool，是否写成功
    说明:
        不调用 cv2.aruco.drawDetectedMarkers —— 走 apriltag 后端时没有 aruco 模块，
        而且角点排列顺序各后端不同，自己画多边形更稳。
    """
    canvas = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    for corners in pose["corners"]:
        pts = np.asarray(corners, dtype=np.float64).reshape(4, 2)
        poly = np.round(pts).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(canvas, [poly], True, (0, 255, 0), 1, cv2.LINE_AA)

    for center in pose["centers"]:
        c = np.round(np.asarray(center)).astype(int)
        cv2.drawMarker(canvas, (int(c[0]), int(c[1])), (0, 0, 255),
                       cv2.MARKER_CROSS, 5, 1)

    cv2.putText(canvas, "tags {0}  edge {1:.0f}px  {2}".format(
        pose["n_tag"], pose["edge_px"], pose["variant"]),
        (8, canvas.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX,
        0.5, (0, 255, 255), 1, cv2.LINE_AA)
    return tagdetect.save_image(path, canvas)


def report_one(path, detect, tag_points, idx):
    """
    对一张图做质检并打印一行结果。

    输入:
        path       : 图片路径
        detect     : tagdetect.make_detector() 的返回值
        tag_points : cfg.aprilgrid_object_points()
        idx        : 序号（与 coords.json 对应）
    输出:
        dict，字段 ok / codes / warns / 指标；读图失败时返回 None
    """
    gray = tagdetect.load_gray(path)
    if gray is None:
        print("[{0:03d}] 读图失败: {1}".format(idx, path))
        return None

    res = tagdetect.evaluate(gray, detect, tag_points)
    verdict = "PASS" if res["ok"] else "FAIL"

    print("[{0:03d}] {1}  tags {2:2d}/{3}  edge {4:5.1f}px  reproj {5:5.2f}px  "
          "dist {6:4.2f}m  ({7})".format(
              idx, verdict, res["n_tag"], cfg.TAG_COLS * cfg.TAG_ROWS,
              res["edge_px"], res["reproj_px"], res["dist_m"], res["variant"]))
    for reason in res["reasons"]:
        print("        ✗ " + reason)
    for text in res["warns"]:
        print("        ! " + text)

    res["path"] = path
    res["stats"] = image_stats(gray)
    return res


def print_summary(results):
    """
    打印汇总：通过率、失败原因分布、按原因给出的处置建议。

    输入:
        results : report_one() 的返回值列表（已剔除 None）
    输出:
        无
    """
    ok_n = sum(1 for r in results if r["ok"])
    print("\n--- 汇总 ---")
    print("共 {0} 张，可用 {1} 张，不可用 {2} 张".format(
        len(results), ok_n, len(results) - ok_n))

    if ok_n:
        edges = [r["edge_px"] for r in results if r["ok"]]
        reproj = [r["reproj_px"] for r in results if r["ok"]]
        print("可用样本：边长中位 {0:.1f}px（最小 {1:.1f}），"
              "重投影中位 {2:.2f}px（最大 {3:.2f}）".format(
                  float(np.median(edges)), min(edges),
                  float(np.median(reproj)), max(reproj)))

    counter = collections.Counter()
    for r in results:
        counter.update(r["codes"])
    if counter:
        print("硬性不通过项分布: " + "  ".join(
            "{0}×{1}".format(k, v) for k, v in counter.most_common()))

    warn_counter = collections.Counter()
    for r in results:
        for text in r["warns"]:
            warn_counter[text.split("（")[0].split(" ")[0]] += 1
    if warn_counter:
        print("质量提示分布: " + "  ".join(
            "{0}×{1}".format(k, v) for k, v in warn_counter.most_common()))

    if not counter:
        if warn_counter:
            print("→ 全部可解算，但质量偏低（上表 ! 行），"
                  "解出的 T_ee_cam 平移可能有几毫米误差，可先跑 solve 看离散度")
        else:
            print("→ 全部可用，直接跑 python3 handeye_solve.py")
        return

    top = counter.most_common(1)[0][0]
    advice = {
        "noded": "一个 tag 都没检出。按顺序排查：\n"
                 "     1) 确认标定板编码族与 BLACK_BORDER 匹配，双格黑边使用 cpp 或 aruco。\n"
                 "     2) 相机离板太远或板面反光/发糊：靠近到 30~40cm，板子正对相机，\n"
                 "        撕掉表面的透明膜，避开顶灯直射改侧光\n"
                 "     3) 打印时缩放过：用卡尺量 tag 黑边外沿，把 TAG_SIZE 改成实测值",
        "tags": "检出 tag 数不到解算下限：板子有一部分出画或被遮挡，"
                "把 6x6 板完整框进画面（占画幅 80% 左右）。",
        "border": "有 tag 角点被画幅切掉：板子摆得太靠边，往画面中心挪。",
        "reproj": "重投影误差大：画面发糊或有反光，停稳再拍、"
                  "避开顶灯直射；若镜头是定焦且焦点在 20cm，需靠近拍摄。",
        "depth": "板子距离异常：确认板面与相机基本正对、距离在 10~120cm。",
        "novel": "位姿高度重复：换姿态时要绕不同轴转 10° 以上，"
                 "或平移 20mm 以上。",
    }
    print("→ 主要问题: {0}".format(top))
    print("  " + advice.get(top, "按上面逐条的原因调整后重采。"))


def parse_args():
    """
    解析命令行参数。

    输出:
        argparse.Namespace，含 limit（最多检查几张，0 表示全部）
    """
    parser = argparse.ArgumentParser(description="手眼标定采集数据质检报告")
    parser.add_argument("--limit", type=int, default=0,
                        help="最多检查多少张，默认 0 表示全部")
    return parser.parse_args()


def main():
    """
    对 images/ 下所有图跑质检，打印表格、汇总，并输出一张标注图。

    输出:
        无
    """
    args = parse_args()

    paths = sorted(glob.glob(os.path.join(glob.escape(cfg.DATA_DIR), "*.jpg")))
    if args.limit > 0:
        paths = paths[:args.limit]
    if not paths:
        raise RuntimeError("images/ 里没有 jpg，先跑 handeye_capture.py")

    detect = tagdetect.make_detector()
    tag_points = cfg.aprilgrid_object_points()

    print("OpenCV {0}  检测后端 {1}  共 {2} 张待检".format(
        cv2.__version__, tagdetect.BACKEND, len(paths)))
    print("硬门槛: tags ≥{0}  重投影 ≤{1:.1f}px  距离 {2:.2f}~{3:.2f}m | "
          "质量参考: tags ≥{4}  边长 ≥{5:.0f}px\n".format(
              cfg.MIN_TAGS, cfg.MAX_REPROJ_PX, cfg.MIN_BOARD_DIST_M,
              cfg.MAX_BOARD_DIST_M, cfg.MIN_TAGS_GOOD, cfg.MIN_TAG_EDGE_GOOD_PX))

    results = []
    best = None

    for idx, path in enumerate(paths):
        res = report_one(path, detect, tag_points, idx)
        if res is None:
            continue
        results.append(res)
        # 留一张 tag 最多的图做标注，便于肉眼复核
        if best is None or res["n_tag"] > best["n_tag"]:
            best = res

    print_summary(results)

    if best is not None and best["corners"]:
        gray = tagdetect.load_gray(best["path"])
        out = os.path.join(cfg.WORK_DIR, "_debug_tags.png")
        if gray is not None and save_annotated(gray, best, out):
            print("\n标注图: {0}（来自 {1}）".format(
                out, os.path.basename(best["path"])))
    else:
        print("\n一张都没检出角点，无标注图可出。")


if __name__ == "__main__":
    main()
