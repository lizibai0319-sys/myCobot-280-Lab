#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
myCobot 280 M5 手眼标定 —— 公共配置

本文件是整套流程的唯一参数入口，采集脚本和求解脚本都从这里 import。
标定相机内参后，只需要改本文件顶部那几行，别的脚本不用动。

数据来源：
  - K / D 来自 kalibr calibrate_cameras 的输出（camchain-*.yaml）
  - 标定板参数来自 kalibr 用的 aprilgrid.yaml
"""

import os
import numpy as np

# ==================== 1. 相机内参（填这里） ====================
# kalibr 输出：projection = [fx, fy, cx, cy]   distortion = [k1, k2, p1, p2]
FX, FY = 509.25329062718095, 509.4112155103022
CX, CY = 341.2827170647622, 268.80152373128885

K = np.array([[FX, 0.0, CX],
              [0.0, FY, CY],
              [0.0, 0.0, 1.0]], dtype=np.float64)

# OpenCV 的畸变向量固定 5 个 (k1, k2, p1, p2, k3)，
# kalibr 的 pinhole-radtan 只给前 4 个，末尾补 0，顺序一致不需要换位。
D = np.array([0.09568514484150918, -0.148163250730156, -0.005532597738662705, -0.006227495974056532, 0.0],
             dtype=np.float64)

# 内参对应的图像分辨率。必须与标定 bag 里的分辨率完全一致，
# 否则 fx/fy/cx/cy 全部作废。从 camchain-*.yaml 的 resolution 字段抄过来。
CALIB_WIDTH, CALIB_HEIGHT = 640, 480

# ==================== 2. AprilGrid 标定板 ====================
TAG_COLS = 6          # 每行 tag 个数
TAG_ROWS = 6          # 每列 tag 个数

# 尺寸必须实测，不能照抄 kalibr 的 aprilgrid.yaml（那份 0.062/0.212 是模板）。
# 实测方法：直接量一个 tag 黑框外沿的边长 = TAG_SIZE；
#          空隙（相邻两 tag 黑框之间，不含间隙里的黑方块）= TAG_SIZE * TAG_SPACING。
# 本例：整块打印图案（最外圈黑方块的外沿）≈ 170 mm，
#       图上量得 tag 57 px / 空隙 17 px → TAG_SPACING = 17/57 ≈ 0.30。
#   kalibr 生成器在 tag 四角画的黑方块边长 = TAG_SPACING * TAG_SIZE，
#   所以整块外沿 = TAG_SIZE * (6 + 7 * TAG_SPACING)   ← 外圈多出 1 个间隙
#   → TAG_SIZE = 170 / (6 + 7*0.30) = 21.0 mm
# 填错的后果：检测完全正常、结果看起来也合理，但 T_ee_cam 的平移整体跑偏
#   （TAG_SIZE 错 k 倍 → 平移错 k 倍；TAG_SPACING 错 → 角度/尺度轻微畸变）。
TAG_SIZE = 0.021      # 单个 tag 黑框外沿边长 [m]
TAG_SPACING = 0.30    # 空隙 / tagSize（kalibr 里的 tagSpacing，无量纲）

# kalibr 的 aprilgrid 使用 apriltag 36h11 编码
ARUCO_DICT_NAME = "DICT_APRILTAG_36h11"
BLACK_BORDER = 2  # 与 camera_board.ini 中的 black_border 一致

# ==================== 3. 目录与文件 ====================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
# 采集输出目录：与本脚本同级的 images/（图片 + coords.json 都放这里）
# 便携菜单单独保存新采集的数据，防止与随包样本混合。
WORK_DIR = os.environ.get("MYCOBOT_HANDEYE_DIR", BASE_DIR)
DATA_DIR = os.path.join(WORK_DIR, "images")
COORDS_JSON = os.path.join(DATA_DIR, "coords.json")
RESULT_JSON = os.path.join(WORK_DIR, "handeye_result.json")

# ==================== 4. 采集参数 ====================
CAM_INDEX = 0
MOVE_SPEED = 30        # send_coords 的速度（旧的自动位姿采集用，现保留）
SETTLE_TIME = 1.0      # 停稳后静置时间，等振动完全停下再拍
SERIAL_PORT = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")
BAUD = 115200

# 键盘点动（handeye_capture.py 用）
JOG_STEP = 2.0              # 每按一次键的角度增量 [度]
JOG_SPEED = 30              # 点动下发速度 1~100
JOG_MIN_INTERVAL = 0.08     # 最小下发间隔 [s]，按住键连发时保护串口
# 每轴软限位 [度]，与 03 和 06 一致。
JOINT_LIMITS = [(-165, 165), (-137, 137), (-147, 147),
                (-147, 147), (-152, 157), (-165, 165)]

# ==================== 6. 样本质检阈值 ====================
# 分两级，别混在一起：
#   硬门槛（MIN_TAGS / MAX_REPROJ_PX / 距离）—— 不满足就解不出可信位姿，
#       采集端直接丢弃，不写图片、不追加 coords.json。
#   质量参考（*_GOOD）—— 不达标只是精度会下降，照样保存，终端给个提示。
#       早期调试如果连质量参考都当门槛，会一张都存不下来，反而没法推进。
# 判据只在 tagdetect.py 里实现一次，采集/求解/诊断三处自动一致。

# --- 硬门槛 ---
MIN_TAGS = 4               # 解位姿的最少 tag 数（每个中心 1 对点，4 对起解）
BORDER_MARGIN_PX = 2       # 角点离画幅边界的最小余量 [px]
MAX_REPROJ_PX = 3.0        # 中心点重投影 RMS 上限 [px]
MIN_BOARD_DIST_M = 0.10    # 板子到相机的最小距离 [m]
MAX_BOARD_DIST_M = 1.20    # 板子到相机的最大距离 [m]

# --- 质量参考（只提示，不拦）---
MIN_TAGS_GOOD = 12         # 36 个里至少检到这么多，位姿才稳
# tagSize 21 mm 时，20~22 cm 上只能到 50~55 px，门槛定 45（定 60 会一直黄灯）
MIN_TAG_EDGE_GOOD_PX = 45.0  # tag 中位边长 [px]
MAX_REPROJ_GOOD_PX = 1.5   # 重投影期望值 [px]

# 姿态多样性：与每一条已存样本相比，旋转差和平移差都小于阈值就判废
# （这是硬门槛：位姿重复会让手眼方程欠定，解出来的数一定是乱的）
MIN_POSE_ROT_DEG = 3.0     # 最小旋转变化 [度]
MIN_POSE_TRANS_MM = 8.0    # 最小平移变化 [mm]

# ==================== 5. 位姿扰动表 ====================
# 以当前手动摆好的位姿为基准，做 (dx, dy, dz, drx, dry, drz) 扰动。
# 单位：平移 mm，角度 度。
# 设计原则：
#   - 旋转要绕两个以上不同的轴变化，否则手眼方程解不出旋转
#   - 单轴倾角控制在 8 度以内，避免标定板移出视野
#   - drz 可以给到 15 度，因为绕光轴旋转不改变板在画面中的位置
OFFSETS = [
    (  0,   0,   0,   0,   0,   0),   # 基准位姿，必须保留
    (  0,   0,   0,   8,   0,   0),
    (  0,   0,   0,  -8,   0,   0),
    (  0,   0,   0,   0,   8,   0),
    (  0,   0,   0,   0,  -8,   0),
    (  0,   0,   0,   0,   0,  15),
    (  0,   0,   0,   0,   0, -15),
    ( 25,   0,   0,   6,   6,   0),
    (-25,   0,   0,  -6,  -6,   0),
    (  0,  25,   0,   6,   0,   6),
    (  0, -25,   0,  -6,   0,  -6),
    ( 20, -20, -15,   5,  -5,  10),
    (-20,  20,  15,  -5,   5, -10),
    ( 15,  15,   0,  -6,   6,   0),
    (-15, -15,   0,   6,  -6,   0),
]

# Z 轴合法范围（myCobot 280，超出会抛 MyCobot280DataException）
Z_MIN, Z_MAX = 60.0, 430.0


# ==================== 工具函数 ====================

def rpy_to_matrix(rx, ry, rz, order="ZYX"):
    """
    把 myCobot 的 RPY 欧拉角（度）转成旋转矩阵。

    输入:
        rx, ry, rz : 度
        order      : "ZYX" 表示 R = Rz @ Ry @ Rx（内旋 RPY，最常见）
                     "XYZ" 表示 R = Rx @ Ry @ Rz
    输出:
        3x3 ndarray
    """
    ax, ay, az = np.deg2rad([rx, ry, rz])

    Rx = np.array([[1, 0, 0],
                   [0, np.cos(ax), -np.sin(ax)],
                   [0, np.sin(ax), np.cos(ax)]])
    Ry = np.array([[np.cos(ay), 0, np.sin(ay)],
                   [0, 1, 0],
                   [-np.sin(ay), 0, np.cos(ay)]])
    Rz = np.array([[np.cos(az), -np.sin(az), 0],
                   [np.sin(az), np.cos(az), 0],
                   [0, 0, 1]])

    if order == "ZYX":
        return Rz @ Ry @ Rx
    if order == "XYZ":
        return Rx @ Ry @ Rz
    raise ValueError("order 只能是 'ZYX' 或 'XYZ'")


def coords_to_matrix(coords, rpy_order="ZYX"):
    """
    把 get_coords() 的 6 元组转成 4x4 齐次变换 T_base_ee（基座 -> 末端法兰）。

    输入:
        coords    : [x, y, z, rx, ry, rz]，mm 与度
        rpy_order : 传给 rpy_to_matrix
    输出:
        4x4 ndarray，平移单位为米
    注意:
        末端坐标系沿用 myCobot 工具系/法兰系；相机坐标系由 solvePnP 给出，
        约定为 Xc 沿图像 u 向右、Yc 沿图像 v 向下、Zc 沿光轴向前（OpenCV 相机系），
        因此 T_ee_cam 满足 p_ee = T_ee_cam @ p_cam，可直接用于 08/09/10/11 的 XY 补偿。
    """
    x, y, z, rx, ry, rz = coords
    T = np.eye(4)
    T[:3, :3] = rpy_to_matrix(rx, ry, rz, rpy_order)
    T[:3, 3] = np.array([x, y, z], dtype=np.float64) / 1000.0
    return T


def aprilgrid_object_points():
    """
    计算 AprilGrid 每个 tag 的 4 个角点在板坐标系下的坐标。

    板坐标系约定（与 kalibr 一致）：
        原点 = 左上角第一个 tag 的左上角
        x 轴向右（沿列方向）
        y 轴向下（沿行方向）
        z 轴垂直板面向外
    tag 编号 = row * TAG_COLS + col，行优先。

    输出:
        dict {tag_id: [TL, TR, BR, BL]}，每个角点是 3x1 ndarray，单位米
    """
    step = TAG_SIZE * (1.0 + TAG_SPACING)   # 相邻 tag 起点的间距
    points = {}

    for row in range(TAG_ROWS):
        for col in range(TAG_COLS):
            tag_id = row * TAG_COLS + col
            x0 = col * step
            y0 = row * step
            s = TAG_SIZE
            points[tag_id] = [
                np.array([x0,     y0,     0.0]),
                np.array([x0 + s, y0,     0.0]),
                np.array([x0 + s, y0 + s, 0.0]),
                np.array([x0,     y0 + s, 0.0]),
            ]

    return points


def build_pose_list(base_coords):
    """
    以当前位姿为基准，生成采集用的位姿列表。

    输入:
        base_coords : get_coords() 返回的 6 元组
    输出:
        list[list[float]]，每项 6 个值（mm 与度）
    """
    x, y, z, rx, ry, rz = base_coords
    poses = []

    for dx, dy, dz, drx, dry, drz in OFFSETS:
        px = x + dx
        py = y + dy
        pz = min(max(z + dz, Z_MIN), Z_MAX)
        poses.append([
            round(px, 2), round(py, 2), round(pz, 2),
            round(rx + drx, 2), round(ry + dry, 2), round(rz + drz, 2),
        ])

    return poses
