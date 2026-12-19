#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
myCobot 280 M5 手眼标定 —— 求解（eye-in-hand）
=====================================================================
作用:
    读取 images/ 下的图片和 coords.json，用已知内参检测 AprilGrid，
    solvePnP 得到板在相机下的位姿，再用 cv2.calibrateHandEye 求
    T_ee_cam（相机相对末端法兰的固定安装关系）。

前置条件:
    handeye_capture.py 已跑完，images/ 里有成对的图片和 coords.json
    至少 3 组数据，建议 10 组以上

运行:
    cd 07_手眼标定/capture_handeye
    python3 handeye_solve.py

输出:
    终端打印：每张图的检测质量 + 每种算法/每种 RPY 约定的一致性
    handeye_result.json：最优解的 T_ee_cam

说明:
    检测、多档预处理、PnP 全部走 tagdetect.py，与采集端同一套代码，
    所以采集时判合格的图这里一定能解出位姿，不会出现两边判据不一致。
    myCobot 的 [rx, ry, rz] 是欧拉角，但固件间顺序不统一。
    这里把 ZYX 和 XYZ 两种约定都跑一遍，用「标定板在基座下应保持不动」
    这一物理约束来挑，不靠猜。
=====================================================================
"""

import glob
import json
import os

import cv2
import numpy as np

import handeye_config as cfg
import tagdetect


# --------------------------------------------------------------------------
# 检测与位姿估计（实现在 tagdetect.py，采集与求解共用）
# --------------------------------------------------------------------------

def make_detector():
    """
    创建 AprilTag 检测器。

    输出:
        function(gray) -> (corners, ids, rejected)
    异常:
        RuntimeError: 没装 opencv-contrib / 字典名不对
    """
    return tagdetect.make_detector()


def estimate_target_pose(gray, detect, tag_points):
    """
    用一帧图像估计标定板在相机坐标系下的位姿，多档预处理依次尝试。

    输入:
        gray       : 灰度图
        detect     : make_detector() 返回的检测函数
        tag_points : aprilgrid_object_points() 的结果
    输出:
        (T_cam_target 或 None, 参与计算的 tag 个数, 生效的预处理名)
    说明:
        这里不做阈值门限，只取位姿：能进 images/ 的图在采集时已过质检。
    """
    pose = tagdetect.board_pose(gray, detect, tag_points)
    return pose["T"], pose["n_tag"], pose["variant"]


# --------------------------------------------------------------------------
# 求解与评估
# --------------------------------------------------------------------------

def board_spread_mm(T_ee_cam, T_base_ee_list, T_cam_tag_list):
    """
    用一致性检验评估一个候选解。

    原理:
        标定板在整轮采集里是不动的，所以对每组数据算出的
        T_base_tag = T_base_ee @ T_ee_cam @ T_cam_tag
        平移部分应当几乎相同。离散度越小，解越可信。

    输入:
        T_ee_cam        : 4x4，候选的相机->末端变换
        T_base_ee_list  : list of 4x4
        T_cam_tag_list  : list of 4x4
    输出:
        (平移各轴标准差 [mm] 的 3 元组, 平移标准差范数 [mm])
    """
    trans = []
    for T_base_ee, T_cam_tag in zip(T_base_ee_list, T_cam_tag_list):
        T_base_tag = T_base_ee @ T_ee_cam @ T_cam_tag
        trans.append(T_base_tag[:3, 3])

    trans = np.array(trans) * 1000.0
    std = trans.std(axis=0)
    return std, float(np.linalg.norm(std))


def solve_handeye(T_cam_tag_list):
    """
    跑遍多种算法 x 2 种 RPY 约定，返回按一致性排序的结果。

    输入:
        T_cam_tag_list : list of 4x4，由 solvePnP 得到
    输出:
        list of dict，字段 method / rpy_order / T_ee_cam / std_mm / score
    """
    methods = [
        ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
        ("PARK", cv2.CALIB_HAND_EYE_PARK),
        ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
        ("ANDREFF", cv2.CALIB_HAND_EYE_ANDREFF),
        ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
    ]

    results = []

    for rpy_order in ("ZYX", "XYZ"):
        # 位姿按 RPY 约定重新转一次
        base_ee = [cfg.coords_to_matrix(c, rpy_order) for c in COORDS]
        R_g2b = [T[:3, :3] for T in base_ee]
        t_g2b = [T[:3, 3].reshape(3, 1) for T in base_ee]
        R_t2c = [T[:3, :3] for T in T_cam_tag_list]
        t_t2c = [T[:3, 3].reshape(3, 1) for T in T_cam_tag_list]

        for name, flag in methods:
            try:
                R_c2g, t_c2g = cv2.calibrateHandEye(
                    R_g2b, t_g2b, R_t2c, t_t2c, method=flag)
            except cv2.error:
                continue

            T_ee_cam = np.eye(4)
            T_ee_cam[:3, :3] = R_c2g
            T_ee_cam[:3, 3] = t_c2g.reshape(3)

            std, score = board_spread_mm(T_ee_cam, base_ee, T_cam_tag_list)
            if not np.isfinite(score) or not np.isfinite(T_ee_cam).all():
                continue
            results.append({
                "method": name,
                "rpy_order": rpy_order,
                "T_ee_cam": T_ee_cam,
                "std_mm": std.tolist(),
                "score": score,
            })

    results.sort(key=lambda r: r["score"])
    return results


def describe(T):
    """
    把 4x4 变换展开成便于阅读的平移(mm)与欧拉角(度)。

    输入:
        T : 4x4 ndarray
    输出:
        dict
    """
    t = T[:3, 3] * 1000.0
    rx, ry, rz = np.asarray(cv2.RQDecomp3x3(T[:3, :3])[0]).reshape(3)
    return {
        "translation_mm": [round(float(v), 2) for v in t],
        "euler_deg": [round(float(v), 2) for v in (rx, ry, rz)],
    }


# --------------------------------------------------------------------------
# 主流程
# --------------------------------------------------------------------------

COORDS = []


def main():
    global COORDS

    if not os.path.isfile(cfg.COORDS_JSON):
        raise RuntimeError("找不到 {0}，请先跑 handeye_capture.py".format(
            cfg.COORDS_JSON))

    with open(cfg.COORDS_JSON, "r", encoding="utf-8") as f:
        COORDS = json.load(f)

    img_paths = sorted(glob.glob(os.path.join(glob.escape(cfg.DATA_DIR), "*.jpg")))
    if len(img_paths) != len(COORDS):
        raise RuntimeError(
            "图片数 {0} 与位姿数 {1} 不一致，数据目录被改动过？".format(
                len(img_paths), len(COORDS)))

    if len(img_paths) < 3:
        raise RuntimeError("至少需要 3 组数据，当前 {0} 组".format(len(img_paths)))

    print("读入 {0} 组数据，开始估计标定板位姿\n".format(len(img_paths)))

    detect = make_detector()
    tag_points = cfg.aprilgrid_object_points()

    T_cam_tag_list = []
    valid_coords = []

    for idx, path in enumerate(img_paths):
        img = tagdetect.load_gray(path)
        if img is None:
            print("[{0:03d}] 读图失败，跳过".format(idx))
            continue

        pose = tagdetect.board_pose(img, detect, tag_points)
        T = pose["T"]
        if T is None:
            print("[{0:03d}] 未检测到有效标定板（最多 tag 数 {1}，最后一档 {2}）"
                  "，跳过".format(idx, pose["n_tag"], pose["variant"]))
            continue

        T_cam_tag_list.append(T)
        valid_coords.append(COORDS[idx])
        print("[{0:03d}] OK  tag数={1} ({2})  边长 {3:.0f}px  重投影 {4:.2f}px  "
              "t_cam_tag=[{5:.3f} {6:.3f} {7:.3f}] m".format(
                  idx, pose["n_tag"], pose["variant"], pose["edge_px"],
                  pose["reproj_px"], T[0, 3], T[1, 3], T[2, 3]))

    if len(T_cam_tag_list) < 3:
        raise RuntimeError(
            "有效数据只有 {0} 组，不够解算。请检查 board、光照、tag 字典。".format(
                len(T_cam_tag_list)))

    # 用有效数据覆盖全局 COORDS，保持与 T_cam_tag_list 对齐
    COORDS = valid_coords

    print("\n参与解算的数据: {0} 组".format(len(T_cam_tag_list)))
    print("运行 calibrateHandEye（4~5 种算法 x 2 种 RPY 约定）...\n")

    results = solve_handeye(T_cam_tag_list)
    if not results:
        raise RuntimeError("所有算法都失败，数据可能退化（没有足够的旋转变化）")

    print("{0:<12} {1:<8} {2:<10} {3}".format("方法", "RPY约定", "离散度(mm)", "评价"))
    print("-" * 60)
    for r in results:
        flag = "优" if r is results[0] else ""
        print("{0:<12} {1:<8} {2:<10.3f} {3}".format(
            r["method"], r["rpy_order"], r["score"], flag))

    best = results[0]
    info = describe(best["T_ee_cam"])

    print("\n最优解: {0} / {1}".format(best["method"], best["rpy_order"]))
    print("T_ee_cam 平移 (mm): {0}".format(info["translation_mm"]))
    print("T_ee_cam 欧拉角 (度): {0}".format(info["euler_deg"]))
    print("标定板位置离散度 (mm): {0}".format(
        [round(v, 3) for v in best["std_mm"]]))

    # 合理性检查：相机卡在末端上，平移应在几十到一百多毫米
    norm = float(np.linalg.norm(best["T_ee_cam"][:3, 3]) * 1000.0)
    if norm < 10:
        print("\n[警告] 平移只有 {0:.1f} mm，相机不可能装在法兰中心，"
              "大概率是坐标系或数据有问题".format(norm))
    elif norm > 300:
        print("\n[警告] 平移达 {0:.1f} mm，超出末端结构尺寸，"
              "大概率是 RPY 约定错误".format(norm))
    else:
        print("\n[OK] 平移量 {0:.1f} mm 在合理范围".format(norm))

    out = {
        "method": best["method"],
        "solver": tagdetect.BACKEND + " + cv2.calibrateHandEye",
        "board_spread_norm_mm": round(best["score"], 4),
        "rpy_order": best["rpy_order"],
        "T_ee_cam": best["T_ee_cam"].tolist(),
        "translation_mm": info["translation_mm"],
        "euler_deg": info["euler_deg"],
        "board_spread_mm": [round(v, 4) for v in best["std_mm"]],
        "num_samples": len(T_cam_tag_list),
        "all_candidates": [
            {"method": r["method"], "rpy_order": r["rpy_order"],
             "score": round(r["score"], 4)} for r in results
        ],
    }

    with open(cfg.RESULT_JSON, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)

    print("\n结果已保存: {0}".format(cfg.RESULT_JSON))


if __name__ == "__main__":
    main()
