# 07_手眼标定（eye-in-hand）

这套流程求的是：**相机装在机械臂末端时，相机坐标系相对末端法兰坐标系的固定变换 `T_ee_cam`**（`p_ee = T_ee_cam @ p_cam`）。  
标定结果最后会写进 08/09/10/11 各目录的 `calibration.json`，供视觉对中、抓取时把“相机看到的物体位置”换算成“机械臂该走到的位置”。

- 标定板：AprilGrid，**6×6 个 tag36h11**，单个 tag 黑框外沿边长 `TAG_SIZE=0.021 m`（21 mm），空隙比例 `TAG_SPACING=0.30`，整块外沿约 170 mm。
- 相机：分辨率固定 **640×480**，内参来自 kalibr（`pinhole + radtan`）。
- 现有数据：`capture_handeye/images/000.jpg … 020.jpg` 共 21 组，`capture_handeye/images/coords.json` 是与图片一一对应的末端位姿；标定结果在 `capture_handeye/handeye_result.json`（当前平移约 `(-31.0, +32.5, +2.9) mm`，板位置离散度约 `1.36 mm`）。

## Windows 便携包

双击根目录 START.cmd，在 07 中选择所需操作。使用文字菜单时双击 MENU.cmd，选 13 检测相机中的板，14 点动采集，15 质检，16 求解。菜单按本项目的双格黑边标定板设置 OpenCV ArUco，已有相机内参可用时无需编译。新数据在 `capture_handeye/portable_data/images`，求解结果在 `capture_handeye/portable_data/handeye_result.json`。菜单 T 用随包的 21 组样本在临时目录试算。它不会覆盖已有结果。更新实验目录的参数请按第 6 步核对单位和数据。

下文为 Linux/WSL 的命令行流程，含 kalibr 和 C++ 工程。

## 目录说明

| 路径 | 作用 |
|---|---|
| `capture_handeye/` | **Python 主流程**：采集、求解、检测质检 |
| `capture_handeye/handeye_config.py` | 唯一参数入口：相机内参、AprilGrid 尺寸、质检阈值、路径 |
| `capture_handeye/handeye_capture.py` | 键盘点动 + 相机预览 + 按 `c` 拍照采集 |
| `capture_handeye/handeye_solve.py` | 读 `images/ + coords.json`，解 `T_ee_cam`，写 `handeye_result.json` |
| `capture_handeye/tagdetect.py` | 检测/PnP/质检公共模块（采集、求解共用） |
| `capture_handeye/images/` | 样本图片与 `coords.json`（采集输出） |
| `capture_handeye/handeye_result.json` | 手眼标定结果（求解输出） |
| `capture_handeye/probe_detect.py` | 检测后端与编码族体检（不连机械臂） |
| `capture_handeye/debug_tags.py` | 对已采集图片逐张质检（只读） |
| `apriltag_handeye/` | **C++ 检测/位姿/求解工程**（ethz_apriltag2 + OpenCV） |
| `apriltag_handeye/setup.sh` | 一键编译，生成 `build/detect`、`build/pose`、`build/solve` |
| `apriltag_handeye/config/camera_board.ini` | C++ 用的内参与标定板参数（需与 `handeye_config.py` 一致） |
| `apriltag_handeye/thirdparty/ethz_apriltag2/` | 已自带的 AprilTag 检测源码，不依赖 ROS |

> **路径说明**：整个仓库可以放在任意位置，下面所有命令都**在仓库根目录（`manipulator_experiments/`）下用相对路径执行**。  
> `tagdetect.py` 按脚本自身位置向上一级找 `apriltag_handeye/build/pose`；也可以用环境变量 `HAND_EYE_POSE_BIN=/path/to/pose` 覆盖（只有把可执行文件放到仓库外时才需要）。C++ 程序默认按可执行文件相对路径找 `../config/camera_board.ini`，整个目录搬家后仍能自动找到配置。

## 前置准备

在 WSL（Ubuntu 20.04）里操作。下文命令均**在仓库根目录（`manipulator_experiments/`）下**执行。机械臂上电、底座屏幕 `Atom:ok`，相机 `/dev/video0` 可见，串口没被 ROS/其他程序占用。

```bash
# 依赖安装与当前目录无关，在任意位置执行即可

# C++ 编译依赖（只编译一次）
sudo apt update
sudo apt install -y build-essential cmake libopencv-dev libeigen3-dev

# Python 依赖
pip3 install pymycobot opencv-python numpy
# 可选兜底检测后端（C++ 没编译时用；有预编译 wheel）
pip3 install pupil-apriltags
```

标定板要**平放在桌面并固定，全程不能动**；相机和末端支架在采集期间也不能碰。准备一块光照均匀、不反光的桌面，板子完整进入画面。

## 第 1 步：编译 C++ 工程（推荐）

```bash
cd 07_手眼标定/apriltag_handeye
bash setup.sh
```

脚本会检查 `thirdparty/ethz_apriltag2`（已经自带，会跳过拷贝；如果真的不存在，才需要 `kalibr_ws` 里的源码），然后执行 cmake + make，生成：

```text
apriltag_handeye/build/detect    # 只做 tag 检测
apriltag_handeye/build/pose      # 检测 + PnP 位姿（Python 采集/求解默认调用它）
apriltag_handeye/build/solve     # 独立 C++ 求解（可选）
```

试一张已有图片（确认编译和配置正常）：

```bash
cd 07_手眼标定/apriltag_handeye
./build/detect ../capture_handeye/images/000.jpg
./build/pose   ../capture_handeye/images/000.jpg
```

> 不编译也可以跑：`tagdetect.py` 会按 `cpp -> cv2.aruco -> pupil_apriltags -> apriltag` 自动降级，但首选推荐 `cpp`（与 kalibr 同一套 `ethz_apriltag2`，小 tag 检出率最高）。

## 第 2 步：确认相机内参与标定板参数

如果**相机、镜头、分辨率、标定板都没换**，这一步可以跳过（现有值已填好）。换过任何一项就要改两处，并保持两边完全一致：

1. `capture_handeye/handeye_config.py` 顶部：
   - `FX, FY, CX, CY`、畸变 `D`（来自 kalibr `camchain-*.yaml` 的 `projection`、`distortion`）
   - `CALIB_WIDTH, CALIB_HEIGHT = 640, 480`
   - `TAG_COLS, TAG_ROWS = 6, 6`
   - `TAG_SIZE = 0.021`（单位 m，量一个 tag 黑框外沿，不是整块板）
   - `TAG_SPACING = 0.30`（空隙 / tagSize）
2. `apriltag_handeye/config/camera_board.ini`：把同样的 `fx/fy/cx/cy`、`k1/k2/p1/p2/k3`、`width/height`、`cols/rows`、`tag_size/tag_spacing/black_border` 抄过去。

> 相机内参怎么来的：用 kalibr 的 `calibrate_cameras`（pinhole-radtan）标定相机，取输出的 `camchain-*.yaml`。  
> `TAG_SIZE` 填错会直接让 `T_ee_cam` 平移整体按比例错，并且表面看起来一切正常，务必拿尺子量实物。

## 第 3 步：体检检测链路（不连机械臂）

```bash
cd 07_手眼标定/capture_handeye

python3 probe_detect.py --cam 0      # 抓一帧相机图，打印可用后端与各编码族检出数
python3 tagdetect.py                 # 用当前后端检查 images/ 下所有历史图片
```

期望看到：

```text
cpp pose 路径: .../07_手眼标定/apriltag_handeye/build/pose
实际选中后端: cpp ethz_apriltag2 (kalibr 同款)
```

- 如果提示 `cpp pose 未编译`：回第 1 步执行 `bash setup.sh`；或者临时安装 `pupil-apriltags`，用 `--backend pupil` 也能采集，但精度/检出率不如 C++。
- `probe_detect.py` 会在 `capture_handeye/probe/` 存 `frame.png`、`frame_gray.png`，可供离线排查。
- 若 `tagdetect.py` 打印出来的 tag 数太少/边长为 0/重投影超限，先调光照、距离和板子位置，不要急着采。

## 第 4 步：采集样本

```bash
cd 07_手眼标定/capture_handeye
python3 -u handeye_capture.py --port /dev/ttyACM0 --cam 0
# Windows 串口示例：--port COM5
```

操作方式（先点一下图像窗口让它获得键盘焦点）：

| 按键 | 作用 |
|---|---|
| `q / a` | J1 增大 / 减小 |
| `w / s` | J2 增大 / 减小 |
| `e / d` | J3 增大 / 减小 |
| `r / f` | J4 增大 / 减小 |
| `t / g` | J5 增大 / 减小 |
| `y / h` | J6 增大 / 减小 |
| `c` | 拍照保存（先质检，合格才写盘） |
| `p` | 打印当前角度/坐标/错误码 |
| `?` | 打印按键表 |
| `ESC` | 退出（自动停止机械臂） |

采集要点：

- 画面左下角显示 **绿色 `READY`** 再按 `c`；红色 `NOT READY` 会告诉你差在哪一项（例如 tag 太少、tag 太小、重投影太大），这种帧**不会写盘**，也不写入 `coords.json`。
- 至少采 **10~15 组**，建议 **20 组以上**；现有数据为 21 组。
- 必须**绕两个以上不同轴**改变姿态（不要只平移或只绕光轴转），否则手眼方程解不出旋转。
- 板子要完整、清晰在画面里，倾斜不要超过约 60°；距离控制在 `0.10~1.20 m`（`handeye_config.py` 的硬门槛），tag 中位边长尽量 ≥45 px。
- 每张合格样本保存为 `images/000.jpg`、`001.jpg`…，位姿追加到 `images/coords.json`；采集期间**绝对不要碰板子或相机支架**。
- 重跑脚本会自动续编号（例如已有 21 组则从 `021.jpg` 开始）；想重新采就先把 `images/` 里的 `*.jpg` 和 `coords.json` 一起清空。
- `--step` 控制每次按键转多少度（默认 2.0°），`--speed` 控制点动速度（默认 30）。

## 第 5 步：求解 `T_ee_cam`

两种方式任选其一（结果格式兼容）：

```bash
cd 07_手眼标定/capture_handeye

# 方式 A：Python 求解（读 images/ + coords.json，用公共检测模块）
python3 -u handeye_solve.py

# 方式 B：C++ 求解（用 build/solve，自动找 ../config/camera_board.ini）
# 在 07_手眼标定/capture_handeye 目录下执行
../apriltag_handeye/build/solve --images images
```

默认输出到 `capture_handeye/handeye_result.json`。程序会：

1. 对每张图检测 AprilGrid，用 tag 中心 PnP 求板在相机下的位姿；
2. 读 `coords.json` 的 `[x,y,z,rx,ry,rz]`，按 `ZYX` 和 `XYZ` 两种 RPY 约定分别构造末端位姿；
3. 跑 TSAI/PARK/HORAUD/ANDREFF/DANIILIDIS 五种手眼算法；
4. 用物理约束“**标定板在基座坐标系下不动**”给每个候选打分：`T_base_tag = T_base_ee @ T_ee_cam @ T_cam_tag`，平移离散度越小越好；
5. 输出最优解和候选表。

怎么看结果：

- 表格里 `ZYX` 的几种算法应该很接近（当前 TSAI 的离散度约 `1.36 mm`），`XYZ` 明显大很多，说明 RPY 约定选对了；
- 平移模长应在 **10~300 mm** 内（当前约 45 mm）；`<10 mm` 或 `>300 mm` 程序会警告，通常是 RPY 约定、内参/板尺寸或数据有问题；
- 离散度最好在 **2 mm 以内**；超过 2 mm 优先回第 4 步补采更多姿态/更好的视角，而不是硬用。

可选质检：

```bash
cd 07_手眼标定/capture_handeye
python3 debug_tags.py                 # 逐张打印 tag 数、边长、重投影、板距离
python3 tagdetect.py                  # 只看检测结果
```

- 图片数必须和 `coords.json` 条数一致；不要手动删 `images/` 里的某几张图，否则求解会报数量不一致。
- 若 `board spread` 偏大：检查是否碰过板/相机、`TAG_SIZE/TAG_SPACING` 是否量错、内参是否和当前相机/分辨率一致、姿态变化是否不够。

## 第 6 步：把结果写进 08/09/10/11 的 `calibration.json`

`handeye_result.json` 里的 `T_ee_cam` 单位是 **米（m）**，而各课题的 `calibration.json` 要求 `handeye.T_ee_cam_mm` 单位是 **毫米（mm）**。注意换算，不要直接把米制矩阵抄进去。

每个课题目录（`08_抓得准_比例尺/`、`09_传得稳_偏移/`、`10_动得顺_增益/`、`11_抓取金桔/`）都有一份自包含的 `calibration.json`：

```json
{
  "camera": {
    "width": 640, "height": 480,
    "fx": ..., "fy": ..., "cx": ..., "cy": ...,
    "K": [[...]], "distortion": [k1, k2, p1, p2, k3]
  },
  "handeye": {
    "solver": "...",
    "method": "TSAI",
    "rpy_order": "ZYX",
    "convention": "眼在手上：p_ee = T_ee_cam @ p_cam；单位 mm ...",
    "T_ee_cam_mm": [[...], [...], [...], [0,0,0,1]],
    "translation_mm": [x, y, z],
    "euler_deg": [rx, ry, rz],
    "board_spread_mm": [sx, sy, sz],
    "num_samples": 21,
    "all_candidates": [...]
  }
}
```

更新方法（四个课题保持一致）：

1. 打开 `capture_handeye/handeye_result.json`，复制 `method`、`rpy_order`、`translation_mm`、`euler_deg`、`board_spread_mm`、`num_samples`、`all_candidates`；如果有 `solver` 也复制。
2. 生成 `T_ee_cam_mm`：旋转部分照抄 `T_ee_cam` 左上 3×3；**平移列乘 1000**（或直接取 `translation_mm` 填到 `T[0][3]`、`T[1][3]`、`T[2][3]`），最后一行补 `[0, 0, 0, 1]`。
3. 相机内参没变就保留原 `camera` 段；如果内参改过，四个文件里的 `camera` 也要同步成新的 K/D（与 `handeye_config.py` 一致）。
4. 改完可以做一次加载检查：

```bash
cd 08_抓得准_比例尺
python3 -c "import json; c=json.load(open('calibration.json')); print(c['handeye']['translation_mm'])"
```

核对输出是否约等于新结果的 `translation_mm`，并确认矩阵平移列已从米变成毫米（例如 `-0.031 -> -31.0`）。

## 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `cpp pose 未编译` / 自动用了 `cv2.aruco` | 没编译 C++ 或路径不对：执行 `cd 07_手眼标定/apriltag_handeye && bash setup.sh`；确认 `build/pose` 存在 |
| 提示 `没有可用的 AprilTag 检测后端` | C++ 未编译且没装 Python 绑定：先编译 C++，或 `pip3 install pupil-apriltags` |
| 画面里板子清楚但 `tags 0/36` | 先检查标定板编码族和 BLACK_BORDER，双格黑边用 cpp 或 aruco，或跑 `python3 probe_detect.py` 查各后端/编码族 |
| 采集时一直红色 `NOT READY` | 看红字原因：tag 太少（靠近/调光照/让板完整入画）、tag 太小（靠近或放大视角）、重投影大（提高清晰度）、超出距离范围（0.1~1.2 m） |
| 求解提示图片数和 `coords.json` 不一致 | 中途手动删过图或换过文件；清空 `images/`（图片和 `coords.json` 一起）后重采 |
| `board spread` 很大 / 平移明显不合理 | 板或相机移动过、`TAG_SIZE/TAG_SPACING` 填错、内参分辨率不对、或采集姿态变化不够（至少绕两个轴） |
| 结果平移只有几十毫米但不准 | 确认 `T_ee_cam_mm` 单位是 mm；确认改的是四个课题目录里的 `calibration.json` 而不是只改了一份 |
| 想确认 C++ 生成了哪些程序 | `ls 07_手眼标定/apriltag_handeye/build/{detect,pose,solve}` |

## 安全提醒

- 运行 `handeye_capture.py` 时机械臂会随按键实际动作；先清场，手放在电源旁，异常直接断电。
- 点动速度先小一点（`--step 1 --speed 20`），确认方向没问题再继续。
- 相机 USB、机械臂串口在采集期间不要拔插；采集过程中不要碰标定板、相机支架和机械臂末端。
- 标定期间不需要、也不会抓取任何物体。
