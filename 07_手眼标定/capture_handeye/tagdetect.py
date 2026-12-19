#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
myCobot 280 M5 手眼标定 —— AprilTag 检测与质检（采集 / 求解 / 诊断共用）
=====================================================================
作用:
    把「检测 tag -> 解板位姿 -> 算质量指标 -> 判定能不能用」收敛到一处，
    handeye_capture.py / handeye_solve.py / debug_tags.py 都 import 本模块。
    判据只在 handeye_config.py 第 6 节定义一次，三处自动一致。

检测后端按标定板黑边选择。项目的 kalibr 板使用两格黑边，优先使用
    编译好的 cpp，其次是设置了 markerBorderBits 的 cv2.aruco。
    若使用单格黑边板，设置 BLACK_BORDER = 1 后优先使用 pupil_apriltags。

为什么位姿用「tag 中心」而不是「角点」:
    不同后端返回的 4 个角点排列顺序不一样（有顺时针也有逆时针），
    用角点做 PnP 一旦顺序猜错，会解出一个重投影很小但姿态翻转的错误位姿，
    而且看不出来。tag 中心对排列顺序免疫，36 个中心铺满整块板，
    几何分布比单个 tag 的 4 个角点好得多，位姿精度足够手眼标定用。

多档预处理:
    tag < 50 px 时任何解码器都吃力。原图检不到就放大 2x/3x，
    必要时叠 CLAHE 提局部对比度；检到后角点/中心除回原尺度。

运行（独立的检测自检，不连机械臂、不写任何文件）:
    cd 07_手眼标定/capture_handeye
    python3 tagdetect.py                    # 检查 images/ 下所有图
    python3 tagdetect.py 某张图.jpg          # 只测指定图
=====================================================================
"""

import glob
import json
import os
import subprocess
import tempfile

import cv2
import numpy as np

import handeye_config as cfg


# AprilGrid 用的编码族（kalibr 的 aprilgrid.yaml 就是 36h11）
TAG_FAMILY = "tag36h11"

# make_detector() 选定后写在这里，界面/终端把它打出来，便于判断走的哪条路
BACKEND = "未初始化"

# 多档检测：先原图（快），检不到再放大、再套 CLAHE。
# 顺序即优先级，第一个能解出位姿的档位直接返回。
DETECT_VARIANTS = [
    ("raw", 1.0, False),
    ("x2", 2.0, False),
    ("x2+clahe", 2.0, True),
    ("x3+clahe", 3.0, True),
]


# --------------------------------------------------------------------------
# 首选后端：C++ 的 pose 程序（ethz_apriltag2，kalibr 同款检测 + PnP）
# --------------------------------------------------------------------------
# 相对路径：07_手眼标定/apriltag_handeye（在工程目录里 bash setup.sh 编译）
# 本脚本在 07_手眼标定/capture_handeye 下，向上一级就是 07_手眼标定
CPP_POSE_REL = os.path.join("apriltag_handeye", "build", "pose")


def load_gray(path):
    """支持 Windows 中文目录。读图失败时与 imread 一样返回 None。"""
    try:
        return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    except (OSError, cv2.error):
        return None


def save_image(path, image):
    """按目标扩展名编码，由 Python 处理 Unicode 路径。"""
    ok, buf = cv2.imencode(os.path.splitext(path)[1], image)
    if ok:
        buf.tofile(path)
    return ok


def find_cpp_pose():
    """
    定位 C++ 的 pose 可执行文件。

    输出:
        路径字符串；没编译 / 不可执行时返回 None
    说明:
        环境变量 HAND_EYE_POSE_BIN 可覆盖；否则只找与本目录同级的
        apriltag_handeye/build/pose（相对脚本位置定位，整个仓库搬家后仍然有效）。
    """
    handeye_root = os.path.dirname(cfg.BASE_DIR)
    cands = [
        os.environ.get("HAND_EYE_POSE_BIN", ""),
        os.path.join(handeye_root, CPP_POSE_REL + (".exe" if os.name == "nt" else "")),
    ]
    for path in cands:
        if path and os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return None


def _cpp_pose_gray(exe, gray):
    """
    把一帧灰度图交给 C++ pose 解位姿 + 质检，返回解析后的 JSON dict。

    输入:
        exe  : find_cpp_pose() 的返回值
        gray : 灰度图
    输出:
        dict 或 None（调用 / 解析失败）
    """
    fd, tmp = tempfile.mkstemp(prefix="ah_", suffix=".png")
    os.close(fd)
    try:
        if not save_image(tmp, gray):
            return None
        # --min-tags 1 / --max-rms 1000：让 C++ 只负责「解位姿」，
        # 合格判据统一由本文件 evaluate() 按 handeye_config 的阈值执行。
        proc = subprocess.run(
            [exe, "--json", "--quiet", "--min-tags", "1",
             "--max-rms", "1000", tmp],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        text = proc.stdout.decode("utf-8", "replace").strip()
        if not text:
            return None
        return json.loads(text.splitlines()[-1])
    except Exception:
        return None
    finally:
        try:
            os.remove(tmp)
        except OSError:
            pass


def _backend_cpp():
    """
    C++ 检测后端：ethz_apriltag2（kalibr 同款检测）+ solvePnP。

    输出:
        (run 函数 或 None, 说明文字)
    说明:
        返回的 run 只带 _cpp_exe 属性做标记，真正的调用走 board_pose()
        里的专用通道 _cpp_board_pose()：C++ 一次调用就把检测和位姿都算完了，
        不再经过「角点/中心 -> Python solvePnP」那套流程。
    """
    exe = find_cpp_pose()
    if exe is None:
        return None, ("cpp pose 未编译"
                      "（07_手眼标定/apriltag_handeye/build/pose 不存在）")

    def run(gray):
        raise RuntimeError("cpp 后端请在 board_pose 中走专用通道")

    run._cpp_exe = exe
    return run, "cpp ethz_apriltag2 (kalibr 同款)"


def _cpp_board_pose(gray, exe):
    """
    走 C++ pose 后端算板位姿，返回与 board_pose() 同结构的 dict。

    输入:
        gray : 灰度图
        exe  : C++ pose 可执行文件路径
    输出:
        dict: T / n_tag / reproj_px / edge_px / variant / centers /
              corners / ids / size
    """
    h, w = gray.shape[:2]
    none = {"T": None, "n_tag": 0, "reproj_px": float("inf"),
            "edge_px": 0.0, "variant": "cpp", "centers": [],
            "corners": [], "ids": [], "size": (w, h)}
    j = _cpp_pose_gray(exe, gray)
    if j is None:
        return none

    tags = j.get("tags") or []
    corners = [np.asarray(t["p"], dtype=np.float64).reshape(4, 2)
               for t in tags]
    centers = [np.array([t["cx"], t["cy"]], dtype=np.float64) for t in tags]
    ids = [int(t["id"]) for t in tags]

    T = None
    # pose 解失败时 T 是单位阵、range=0，用 range>0 判有没有真解出位姿
    if float(j.get("range", 0.0)) > 0.0:
        T = np.asarray(j["T"], dtype=np.float64).reshape(4, 4)

    return {
        "T": T,
        "n_tag": int(j.get("n", 0)),
        "reproj_px": float(j.get("rms", float("inf"))),
        "edge_px": tag_edges_px(corners),
        "variant": "cpp",
        "centers": centers,
        "corners": corners,
        "ids": ids,
        "size": (w, h),
    }


# --------------------------------------------------------------------------
# 检测后端（三选一，自动降级）
# --------------------------------------------------------------------------

def _backend_pupil_apriltags():
    """
    AprilTag 3 官方 C 库的 Python 绑定（首选，与 kalibr 同一套检测）。

    输出:
        (detect 函数 或 None, 说明文字)
    说明:
        detect(gray) -> (centers, ids, corners)
        quad_decimate=1.0 表示不做降采样，小 tag 全靠这一项保命。
    """
    try:
        from pupil_apriltags import Detector
    except Exception as exc:                       # 没装 / 装坏了
        return None, "pupil_apriltags 不可用（{0}）".format(exc)

    try:
        det = Detector(families=TAG_FAMILY, nthreads=2, quad_decimate=1.0,
                       quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25,
                       debug=0)
    except Exception as exc:
        return None, "pupil_apriltags 初始化失败（{0}）".format(exc)

    def run(gray):
        """对一帧灰度图检测，返回 (中心点列表, id 列表, 角点列表)。"""
        found = det.detect(gray)
        centers = [np.asarray(d.center, dtype=np.float64).reshape(2) for d in found]
        corners = [np.asarray(d.corners, dtype=np.float64).reshape(4, 2)
                   for d in found]
        ids = [int(d.tag_id) for d in found]
        return centers, ids, corners

    return run, "pupil_apriltags / AprilTag3"


def _backend_apriltag_py():
    """
    swatbotics 的 apritag 包（AprilTag 3 的另一套绑定）。

    输出:
        (detect 函数 或 None, 说明文字)
    """
    try:
        import apriltag
    except Exception as exc:
        return None, "apriltag 不可用（{0}）".format(exc)

    try:
        det = apriltag.Detector(apriltag.DetectorOptions(families=TAG_FAMILY))
    except Exception as exc:
        return None, "apriltag 初始化失败（{0}）".format(exc)

    def run(gray):
        """对一帧灰度图检测，返回 (中心点列表, id 列表, 角点列表)。"""
        found = det.detect(gray)
        centers = [np.asarray(d["center"], dtype=np.float64).reshape(2)
                   for d in found]
        corners = [np.asarray(d["corners"], dtype=np.float64).reshape(4, 2)
                   for d in found]
        ids = [int(d["id"]) for d in found]
        return centers, ids, corners

    return run, "apriltag / AprilTag3"


def make_aruco_params():
    """
    构造 cv2.aruco 的检测参数（针对「小 tag + 边缘发软」调宽）。

    输出:
        DetectorParameters 实例
    说明:
        默认参数在 tag 只有 50 px、边缘被镜头/压缩糊开时，四边形拟合的多边形
        近似误差会超过 5%（polygonalApproxAccuracyRate 的默认值），整片判废。
        这里把近似容差放到 8%、最小周长放到 1%、并加大自适应阈值窗口，
        误检交给 id 范围与
        重投影误差两道闸拦。
    """
    if hasattr(cv2.aruco, "DetectorParameters"):
        params = cv2.aruco.DetectorParameters()
    else:
        params = cv2.aruco.DetectorParameters_create()

    params.markerBorderBits = cfg.BLACK_BORDER
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 41
    params.adaptiveThreshWinSizeStep = 8
    params.adaptiveThreshConstant = 7
    params.minMarkerPerimeterRate = 0.01
    params.maxMarkerPerimeterRate = 4.0
    params.polygonalApproxAccuracyRate = 0.08
    params.minCornerDistanceRate = 0.01
    params.minMarkerDistanceRate = 0.125
    params.minDistanceToBorder = 1
    params.errorCorrectionRate = 0.8
    try:
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        params.cornerRefinementMaxIterations = 50
        params.cornerRefinementMinAccuracy = 0.05
    except AttributeError:
        pass
    return params


def aruco_detect(dictionary, params):
    """兼容 OpenCV 新旧两套 ArUco API。"""
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, params).detectMarkers
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def _backend_aruco():
    """
    OpenCV 自带的 aruco 检测，支持双格黑边。

    输出:
        (detect 函数 或 None, 说明文字)
    """
    if not hasattr(cv2, "aruco"):
        return None, "cv2.aruco 不存在（未装 opencv-contrib）"

    dict_id = getattr(cv2.aruco, cfg.ARUCO_DICT_NAME, None)
    if dict_id is None:
        return None, "当前 OpenCV 没有 {0}".format(cfg.ARUCO_DICT_NAME)

    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    params = make_aruco_params()
    detect = aruco_detect(aruco_dict, params)

    def run(gray):
        """对一帧灰度图检测，返回 (中心点列表, id 列表, 角点列表)。"""
        corners, ids, _ = detect(gray)
        if ids is None or len(ids) == 0:
            return [], [], []
        # 不同阈值下可能重复识别同一标记，每个编号只参与一次求解。
        unique = {}
        for tag_id, quad in zip(ids.flatten(), corners):
            if 0 <= tag_id < cfg.TAG_ROWS * cfg.TAG_COLS:
                unique.setdefault(int(tag_id), np.asarray(quad, dtype=np.float64).reshape(4, 2))
        pts = list(unique.values())
        centers = [p.mean(axis=0) for p in pts]
        return centers, list(unique), pts

    return run, "cv2.aruco / {0}".format(cfg.ARUCO_DICT_NAME)


def make_detector(prefer=None):
    """
    按优先级挑一个可用的检测后端。

    输入:
        prefer : 强制指定的后端名（"cpp" / "pupil" / "apriltag" / "aruco"），
                 None 按黑边宽度自动选择
    输出:
        function(gray) -> (centers, ids, corners)
        centers: list[np.ndarray(2,)]  tag 中心像素坐标（原图尺度）
        ids    : list[int]             检测到的 tag id
        corners: list[np.ndarray(4,2)] 角点（顺序随后端不同，位姿不使用）
    异常:
        RuntimeError: 所有后端都不可用
    """
    global BACKEND

    table = {
        "cpp": _backend_cpp,
        "pupil": _backend_pupil_apriltags,
        "apriltag": _backend_apriltag_py,
        "aruco": _backend_aruco,
    }
    # 随附的 kalibr 板有两格黑边，pupil 默认按一格解码，会得到零个标记。
    if prefer in table:
        order = [table[prefer]]
    elif cfg.BLACK_BORDER == 2:
        order = [_backend_cpp, _backend_aruco, _backend_pupil_apriltags, _backend_apriltag_py]
    else:
        order = [_backend_pupil_apriltags, _backend_apriltag_py, _backend_aruco]

    notes = []
    for factory in order:
        run, info = factory()
        if run is not None:
            BACKEND = info
            return run
        notes.append(info)

    raise RuntimeError(
        "没有可用的 AprilTag 检测后端：\n  {0}\n"
        "首选：在 07_手眼标定/apriltag_handeye 里执行 bash setup.sh 编译 "
        "C++ 检测（kalibr 同款 ethz_apriltag2）\n"
        "或：pip3 install pupil-apriltags".format("\n  ".join(notes)))


# --------------------------------------------------------------------------
# 预处理与多档检测
# --------------------------------------------------------------------------

def preprocess(gray, scale, use_clahe):
    """
    一帧预处理：可选 CLAHE 增强局部对比度 + 可选放大。

    输入:
        gray      : 灰度图
        scale     : 放大倍数，1.0 表示不改
        use_clahe : 是否做 CLAHE（对光照不均、深灰 tag 有效）
    输出:
        处理后的灰度图
    """
    img = gray
    if use_clahe:
        img = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)).apply(gray)
    if scale != 1.0:
        img = cv2.resize(img, None, fx=scale, fy=scale,
                         interpolation=cv2.INTER_CUBIC)
    return img


def detect_once(gray, detect, scale, use_clahe):
    """
    在指定预处理下检测，并把中心/角点坐标换算回原图尺度。

    输入:
        gray      : 灰度图
        detect    : make_detector() 返回的检测函数
        scale     : 放大倍数
        use_clahe : 是否 CLAHE
    输出:
        (centers, ids, corners)，没检到时三项都是空列表
    """
    centers, ids, corners = detect(preprocess(gray, scale, use_clahe))
    if not ids:
        return [], [], []

    if scale != 1.0:
        centers = [np.asarray(c, dtype=np.float64).reshape(2) / scale
                   for c in centers]
        corners = [(np.asarray(c, dtype=np.float64).reshape(4, 2) / scale)
                   for c in corners]
    return centers, ids, corners


def tag_edges_px(corners):
    """
    所有检出 tag 的四条边长中位数（像素），仅用于质量提示。

    输入:
        corners : 每项 4x2 的角点数组（原图尺度）
    输出:
        float，中位边长；无 tag 时 0.0
    说明:
        边长对 4 个点的排列顺序免疫（只是换个求和顺序），
        所以不同后端给出的角点顺序不同也不影响这个指标。
    """
    lengths = []
    for c in corners:
        pts = np.asarray(c, dtype=np.float64).reshape(4, 2)
        for i in range(4):
            lengths.append(float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])))
    if not lengths:
        return 0.0
    return float(np.median(lengths))


# --------------------------------------------------------------------------
# 位姿
# --------------------------------------------------------------------------

def solve_pnp_centers(centers, ids, tag_points):
    """
    用 tag 中心点解标定板在相机坐标系下的位姿。

    输入:
        centers    : tag 中心像素坐标列表
        ids        : 对应的 tag id 列表
        tag_points : cfg.aprilgrid_object_points() 的结果
    输出:
        (T_cam_tag 4x4 或 None, 参与计算的 tag 个数, 重投影 RMS [px])
    说明:
        每个 tag 贡献 1 对「板坐标中心 -> 像素中心」，对后端角点顺序
        免疫；36 个中心铺满整块板，平面 PnP 的条件数很好。
        少于 4 个 tag（4 个点）解不出位姿，返回 None。
        坐标系：像素 (u, v) = (列, 行)，u 向右、v 向下；
        solvePnP 输出的 T_cam_tag 使用 OpenCV 相机系（Xc 沿 u 向右、
        Yc 沿 v 向下、Zc 沿光轴向前），与 cv::calibrateHandEye 一致。
    """
    obj_pts = []
    img_pts = []

    for center, tag_id in zip(centers, ids):
        tag_id = int(tag_id)
        if tag_id not in tag_points:
            continue                            # 不属于这块板的编号，丢弃
        # tag 的板坐标中心 = 4 个角点的均值
        obj_pts.append(np.mean(
            np.asarray(tag_points[tag_id], dtype=np.float64), axis=0))
        img_pts.append(np.asarray(center, dtype=np.float64).reshape(2))

    n_tag = len(obj_pts)
    if n_tag < 4:
        return None, n_tag, float("inf")

    obj = np.asarray(obj_pts, dtype=np.float64).reshape(-1, 1, 3)
    img = np.asarray(img_pts, dtype=np.float64).reshape(-1, 1, 2)

    # SQPNP 要 OpenCV 4.5+；4.2 退化为迭代法（平面点也稳定）
    flags = (cv2.SOLVEPNP_SQPNP if hasattr(cv2, "SOLVEPNP_SQPNP")
             else cv2.SOLVEPNP_ITERATIVE)
    try:
        ok, rvec, tvec = cv2.solvePnP(obj, img, cfg.K, cfg.D, flags=flags)
    except cv2.error:
        return None, n_tag, float("inf")
    if not ok:
        return None, n_tag, float("inf")

    # LM 细化，把重投影压到真实水平（否则初值偏乐观）
    try:
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, cfg.K, cfg.D, rvec, tvec)
    except (AttributeError, cv2.error):
        pass

    proj, _ = cv2.projectPoints(obj, rvec, tvec, cfg.K, cfg.D)
    diff = proj.reshape(-1, 2) - img.reshape(-1, 2)
    reproj = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))

    R, _ = cv2.Rodrigues(rvec)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec).reshape(3)

    # 板子跑到相机背后或远得离谱，说明 PnP 解异常
    if T[2, 3] <= 0.0 or np.linalg.norm(T[:3, 3]) > 2.5:
        return None, n_tag, reproj

    return T, n_tag, reproj


def board_pose(gray, detect, tag_points, max_variants=None):
    """
    多档预处理依次尝试，返回标定板位姿与检测信息。

    输入:
        gray         : 灰度图
        detect       : make_detector() 的返回值
        tag_points   : cfg.aprilgrid_object_points()
        max_variants : 只用前 N 档预处理，None 表示全部
                       （放大 3x 较耗 CPU，界面预览时可限制）
    输出:
        dict: T / n_tag / reproj_px / edge_px / variant / centers /
              corners / ids / size
    说明:
        第一个能解出位姿的档位立即返回；全失败时返回「检出 tag 最多」
        的那档，便于告诉用户到底卡在哪一步。
    """
    h, w = gray.shape[:2]

    # C++ 后端：一次调用把检测 + PnP + 重投影都算完，直接返回
    exe = getattr(detect, "_cpp_exe", None)
    if exe is not None:
        return _cpp_board_pose(gray, exe)

    best = {"T": None, "n_tag": 0, "reproj_px": float("inf"),
            "edge_px": 0.0, "variant": "none", "centers": [],
            "corners": [], "ids": [], "size": (w, h)}

    variants = DETECT_VARIANTS
    if max_variants is not None:
        variants = DETECT_VARIANTS[:max_variants]

    for name, scale, use_clahe in variants:
        centers, ids, corners = detect_once(gray, detect, scale, use_clahe)
        if not ids:
            continue

        T, n_tag, reproj = solve_pnp_centers(centers, ids, tag_points)
        cand = {
            "T": T, "n_tag": n_tag, "reproj_px": reproj,
            "edge_px": tag_edges_px(corners), "variant": name,
            "centers": centers, "corners": corners, "ids": ids,
            "size": (w, h),
        }

        if T is not None:
            return cand
        if cand["n_tag"] > best["n_tag"]:
            best = cand

    return best


# --------------------------------------------------------------------------
# 质检
# --------------------------------------------------------------------------

def check_border(corners, width, height, margin=None):
    """
    检查所有角点与画幅边界的距离是否留够余量（切边说明板子出画了）。

    输入:
        corners : 每项 4x2 角点
        width   : 图像宽
        height  : 图像高
        margin  : 边界余量 [px]，默认取 cfg.BORDER_MARGIN_PX
    输出:
        bool，True 表示全部在边界内
    """
    if not corners:
        return False
    margin = cfg.BORDER_MARGIN_PX if margin is None else margin

    for c in corners:
        pts = np.asarray(c, dtype=np.float64).reshape(-1, 2)
        if (pts[:, 0].min() < margin or pts[:, 1].min() < margin
                or pts[:, 0].max() > width - margin
                or pts[:, 1].max() > height - margin):
            return False
    return True


def rotation_angle_deg(Ra, Rb):
    """
    两个旋转矩阵之间的夹角（度）。

    输入:
        Ra, Rb : 3x3 旋转矩阵
    输出:
        float，[0, 180]
    """
    cos = (np.trace(np.asarray(Ra).T @ np.asarray(Rb)) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0))))


def pose_novelty(coords_new, coords_list):
    """
    新位姿与已存样本的最小差异（旋转差 / 平移差）。

    输入:
        coords_new  : [x, y, z, rx, ry, rz]，mm 与度
        coords_list : list[list]，已保存的位姿
    输出:
        (min_rot_deg, min_trans_mm)；空列表时返回 (inf, inf)
    说明:
        手眼方程靠相对运动约束旋转，新位姿与已存样本几乎相同的话，
        这组数据只会让方程更病态。这里用末端位姿差作代理指标。
    """
    if not coords_list:
        return float("inf"), float("inf")

    T_new = cfg.coords_to_matrix(coords_new, "ZYX")
    min_rot = float("inf")
    min_trans = float("inf")

    for c in coords_list:
        T_old = cfg.coords_to_matrix(c, "ZYX")
        min_rot = min(min_rot,
                      rotation_angle_deg(T_new[:3, :3], T_old[:3, :3]))
        min_trans = min(min_trans,
                        float(np.linalg.norm(T_new[:3, 3] - T_old[:3, 3]) * 1000.0))

    return min_rot, min_trans


# 不通过项短码 -> 终端中文说明（overlay 只画短提示，中文走终端）
FAIL_TEXT = {
    "noded": "一个 tag 都没检出（板子没进画面 / 太糊 / 反光 / 距离太远）",
    "tags": "检出 tag 少于解算下限",
    "border": "有 tag 角点被画幅切掉",
    "reproj": "重投影误差过大（画面发糊、反光或 id 误读）",
    "depth": "板子距离异常（位姿解发散）",
    "novel": "与已存样本位姿过于接近",
}


def evaluate(gray, detect, tag_points, coords=None, saved_coords=None,
             max_variants=None):
    """
    对一帧做完整质检：能否作为一条手眼样本。

    输入:
        gray         : 灰度图
        detect       : make_detector() 的返回值
        tag_points   : cfg.aprilgrid_object_points()
        coords       : 当前末端位姿，None 表示跳过多样性检查
        saved_coords : 已保存的位姿列表，用于多样性检查
        max_variants : 只用前 N 档预处理，None 表示全部
    输出:
        dict: ok（能否使用）/ codes + reasons（硬性不通过项）/
              warns（不影响使用、但精度会下降的提示）/
              n_tag / edge_px / reproj_px / dist_m / variant /
              centers / corners / ids / T
    说明:
        硬性判据（codes）不满足就没法得到可信位姿，图直接丢弃；
        质量提示（warns）只是告诉你精度在掉，仍然保存 —— 早期调试
        阶段卡在这一步会让你一张都存不下来，反而没法推进。
    """
    pose = board_pose(gray, detect, tag_points, max_variants=max_variants)
    T = pose["T"]

    res = {
        "ok": False,
        "codes": [],
        "reasons": [],
        "warns": [],
        "n_tag": pose["n_tag"],
        "edge_px": pose["edge_px"],
        "reproj_px": pose["reproj_px"],
        "dist_m": float(np.linalg.norm(T[:3, 3])) if T is not None else 0.0,
        "variant": pose["variant"],
        "T": T,
        "centers": pose["centers"],
        "corners": pose["corners"],
        "ids": pose["ids"],
    }

    def fail(code, detail):
        """记录一条硬性不通过项。"""
        res["codes"].append(code)
        res["reasons"].append("{0}：{1}".format(FAIL_TEXT[code], detail))

    def warn(text):
        """记录一条质量提示（不影响保存）。"""
        res["warns"].append(text)

    if not pose["ids"]:
        fail("noded", "多档预处理都不返回 tag。先确认板子在画面里，"
                      "再靠近到 30~40cm；画面发糊或反光也会导致全灭")
    else:
        if pose["n_tag"] < cfg.MIN_TAGS:
            fail("tags", "当前 {0} 个 < {1} 个（最少要 {1} 个才能解位姿）".format(
                pose["n_tag"], cfg.MIN_TAGS))
        if T is None:
            fail("depth", "solvePnP 未收敛")
        else:
            if not check_border(pose["corners"], *pose["size"]):
                fail("border", "有角点离边界 < {0} px，把板子往画面中心挪".format(
                    cfg.BORDER_MARGIN_PX))
            if pose["reproj_px"] > cfg.MAX_REPROJ_PX:
                fail("reproj", "{0:.2f} px > {1:.2f} px（画面糊 / 反光 / "
                               "id 误读）".format(
                                   pose["reproj_px"], cfg.MAX_REPROJ_PX))
            if not (cfg.MIN_BOARD_DIST_M <= res["dist_m"] <= cfg.MAX_BOARD_DIST_M):
                fail("depth", "距离 {0:.2f} m 不在 {1:.2f}~{2:.2f} m".format(
                    res["dist_m"], cfg.MIN_BOARD_DIST_M, cfg.MAX_BOARD_DIST_M))

        # 质量提示：不影响保存，但精度会掉
        if pose["n_tag"] < cfg.MIN_TAGS_GOOD:
            warn("tag 数 {0} < {1}（板子没完全进画面，位姿精度下降）".format(
                pose["n_tag"], cfg.MIN_TAGS_GOOD))
        if pose["edge_px"] < cfg.MIN_TAG_EDGE_GOOD_PX:
            warn("tag 边长 {0:.0f}px < {1:.0f}px（再靠近些更稳）".format(
                pose["edge_px"], cfg.MIN_TAG_EDGE_GOOD_PX))
        if T is not None and pose["reproj_px"] > cfg.MAX_REPROJ_GOOD_PX:
            warn("重投影 {0:.2f}px > {1:.2f}px（有点糊）".format(
                pose["reproj_px"], cfg.MAX_REPROJ_GOOD_PX))

    # 姿态多样性：与每条已存样本都比较，转不动又挪不远就拦下
    if coords is not None and saved_coords:
        min_rot, min_trans = pose_novelty(coords, saved_coords)
        res["min_rot_deg"] = min_rot
        res["min_trans_mm"] = min_trans
        if min_rot < cfg.MIN_POSE_ROT_DEG and min_trans < cfg.MIN_POSE_TRANS_MM:
            fail("novel", "与已存样本旋转差 {0:.1f}° / 平移差 {1:.0f} mm "
                          "都过小，换个姿态".format(min_rot, min_trans))

    res["ok"] = not res["codes"]
    return res


# --------------------------------------------------------------------------
# 独立自检（不连机械臂、不写文件）
# --------------------------------------------------------------------------

def main():
    """
    对指定图片（默认 images/*.jpg）跑一遍检测，打印后端与各项指标。

    输出:
        无（只打印）
    """
    import sys

    detect = make_detector()
    tag_points = cfg.aprilgrid_object_points()
    print("[后端] {0}".format(BACKEND))
    print("[判据] 硬: tags ≥{0}  重投影 ≤{1:.1f}px  距离 {2:.2f}~{3:.2f}m | "
          "质量参考: tags ≥{4}  边长 ≥{5:.0f}px".format(
              cfg.MIN_TAGS, cfg.MAX_REPROJ_PX, cfg.MIN_BOARD_DIST_M,
              cfg.MAX_BOARD_DIST_M, cfg.MIN_TAGS_GOOD, cfg.MIN_TAG_EDGE_GOOD_PX))

    paths = sys.argv[1:] or sorted(
        glob.glob(os.path.join(glob.escape(cfg.DATA_DIR), "*.jpg")))
    if not paths:
        print("没有待检图片。用法: python3 tagdetect.py 某张图.jpg")
        return

    print("共 {0} 张\n".format(len(paths)))
    for idx, path in enumerate(paths):
        gray = load_gray(path)
        if gray is None:
            print("[{0:03d}] 读图失败 {1}".format(idx, path))
            continue
        res = evaluate(gray, detect, tag_points)
        print("[{0:03d}] {1}  tags {2:2d}/{3}  edge {4:5.1f}px  "
              "reproj {5:5.2f}px  dist {6:4.2f}m  ({7})  {8}x{9}".format(
                  idx, "PASS" if res["ok"] else "FAIL", res["n_tag"],
                  cfg.TAG_COLS * cfg.TAG_ROWS, res["edge_px"],
                  res["reproj_px"], res["dist_m"], res["variant"],
                  gray.shape[1], gray.shape[0]))
        if res["ids"]:
            print("        ids: {0}".format(sorted(int(i) for i in res["ids"])))
        for reason in res["reasons"]:
            print("        ✗ " + reason)
        for text in res["warns"]:
            print("        ! " + text)


if __name__ == "__main__":
    main()
