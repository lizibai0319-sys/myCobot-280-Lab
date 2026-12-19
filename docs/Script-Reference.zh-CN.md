# myCobot 280 M5 实验脚本参考

面向需要阅读或修改源码的开发者。直接使用离线包时，请先看[下载与启动指南](../README.md)和包内说明。以下命令按仓库根目录或对应实验子目录执行。直接运行实验脚本会跳过控制台的动作确认与部分启动检查，真实设备可能立即运动。

## Linux / Windows 通用说明（01–06）

- **串口**：01–06 的机械臂脚本默认 `/dev/ttyACM0`（Linux/WSL），无需改代码即可在 Windows 用——设环境变量 `MYCOBOT_PORT=COMx` 即可，例如 PowerShell：`$env:MYCOBOT_PORT="COM5"; python -u test_move.py`；bash：`MYCOBOT_PORT=COM5 python -u test_move.py`。`03/keyboard_teleop.py` 和 `06/jog_capture.py` 另支持 `--port COM5`。
- **相机**：`05/test_camera.py` 在 Linux/WSL 用 `/dev/video0|1` + `CAP_V4L2`，Windows 用索引 `0|1` + `CAP_DSHOW`；`06/jog_capture.py` 已做同样分支。
- **键盘单键读取**：`03/keyboard_teleop.py` 在 Linux 用 `termios/tty`，Windows 用 `msvcrt`，同一份代码两边都能跑。
- **07 手眼标定** 的 Python 采集、检测、求解支持 Windows。原 C++ 工程和 kalibr 内参标定仍需 Linux/WSL，详见该目录 README。

## 01_基础与诊断
| 脚本 | 用途 |
|---|---|
| `check_status.py` | 串口层 + 协议层两层诊断，判断通信到底断在哪一层 |
| `reset_home.py` | 软归零复位（运动到 `[0,0,0,0,0,0]`，不改标定），打印角度/坐标/错误码 |

## 02_仅机械臂_基础
| 脚本 | 用途 |
|---|---|
| `send_angle.py` | 单关节转动 + 读取各关节角度上下限 |
| `test_move.py` | 通信检查 → 归零 → 六关节小幅摆动 → 回零 |
| `test_flat.py` | 规范模板：归零 → Z 下降 150mm → 回位，含 `safe_execute`（清错误码/读错误码） |

## 03_仅机械臂_进阶
| 脚本 | 用途 |
|---|---|
| `test_advanced.py` | 四个 demo：读坐标 / 坐标平移 / 同步等待 / 运动模式（插补 vs 刷新） |
| `test_step.py` | 步进式运动：resume/pause 分段放行，定时检查是否到位 |
| `test_dance.py` | 两姿态往复摆动 + 灯光变色（演示用） |

## 04_仅夹爪
| 脚本 | 用途 |
|---|---|
| `test_claw.py` | 夹爪张开/闭合，再按 0~100 逐级设夹爪值 |

## 05_仅相机
| 脚本 | 用途 |
|---|---|
| `test_camera.py` | 探测 `/dev/video0`、`/dev/video1`，找到能出图的节点并存图 |
| `camera_test.jpg` | 相机自检输出的样张 |

## 06_相机与夹爪
| 脚本 | 用途 |
|---|---|
| `jog_capture.py` | 键盘点动机械臂（q/a…y/h 控 J1–J6）+ 相机实时预览 + 按 c 拍照存 `images/`（同时把位姿追加到 `images/jog_capture.csv`），只能 Ctrl+C 退出 |

## 07_手眼标定
完整流程见 `07_手眼标定/README.md`（编译 C++、采集、求解、结果写入 08–11 的 `calibration.json`）。

| 路径 | 用途 |
|---|---|
| `07_手眼标定/README.md` | 标定完整步骤（推荐先看） |
| `07_手眼标定/capture_handeye/handeye_capture.py` | 键盘点动 + 相机预览 + 按 c 质检后采集（检测/位姿默认调同类目录 `apriltag_handeye/build/pose`） |
| `07_手眼标定/capture_handeye/handeye_solve.py` | 读 `images/ + coords.json`，用 `tagdetect` 检测/PnP + `cv2.calibrateHandEye` 求 `T_ee_cam`，写 `handeye_result.json` |
| `07_手眼标定/capture_handeye/tagdetect.py` / `handeye_config.py` | 检测后端封装（双格黑边板优先 cpp，其次 aruco）、内参/板参数/质检阈值 |
| `07_手眼标定/capture_handeye/probe_detect.py` / `debug_tags.py` | 检测链路体检、采集图片质检脚本 |
| `07_手眼标定/apriltag_handeye/` | C++ 工程：`bash setup.sh` 编译 `build/detect`、`build/pose`、`build/solve`；配置在 `config/camera_board.ini` |

## 08/09/10/11 课题脚本（按课题分目录，运动控制共用同级 lab_control 目录）
| 目录 | 课题 | 脚本 / 状态 |
|---|---|---|
| `08_抓得准_比例尺/` | 抓得准：多高度比例尺 k | `scale_k.py`（`probe` / `measure` / `analyze`），详见目录内 README |
| `09_传得稳_偏移/` | 传得稳：视觉偏移 0/1/3/5 mm 对抓取成功率 | `offset_place.py`（`probe` / `measure` / `analyze`），详见目录内 README |
| `10_动得顺_增益/` | 动得顺：视觉对中增益档位 / mode 的收敛过程 | `gain_converge.py`（`probe` / `measure` / `analyze`），详见目录内 README |
| `11_抓取金桔/` | 抓取金桔：视觉对中 + 夹爪抓取成功率 | `grasp_kumquat.py`（`probe` / `measure` / `analyze`），详见目录内 README |

- 每个目录内都有 `common.py`（机械臂连接/移动、相机、目标检测）、`calibration.json`（相机内参 + 手眼）、公共 8 列 CSV 读写；08/09 检测绿色方块（HSV），11 检测金桔（RGB）。
- 11 从 09 复用对中/抓取/统计流程，夹爪判据自动识别开合方向（修复了 09 中“夹到反被判没碰到”的问题）。
- 命名规则：目录、文件、函数一律按**课题/任务**命名，不用学生姓名。

## 08/09/10/11 常用指令

前置：先按系统跑一键环境脚本——**Linux/WSL 用 `bash setup_env_linux.sh`，Windows 开发环境用 `powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -Venv`**（详见下方「分平台硬件准备」）；也可以手动 `pip install "pymycobot==4.0.8" opencv-python numpy pyserial`。在仓库根目录执行下面命令（每段开头 `cd` 到对应目录）。WSL 默认串口 `/dev/ttyACM0`、相机 `--cam 0`；**Windows 加 `--port COMx`**（如 `COM5`），相机不对换 `--cam 1`。`probe` 只检查/演示、不写数据；`measure` 写 CSV；`analyze` 不接硬件、只读数据出报告。数据一律**追加写**，想重测就把对应 CSV 改名或删掉（或 `--csv` 换新文件）。

```bash
# ========== 08 抓得准：不同高度/方向的像素比例尺 k ==========
cd 08_抓得准_比例尺

python3 -u scale_k.py probe --move                    # 体检：自动到观察位，放绿色方块，看检测/方向
python3 -u scale_k.py measure --trials 4 --csv data/scale_k_pilot.csv
python3 -u scale_k.py analyze --csv data/scale_k_pilot.csv   # 预实验：4 高度 × 2 方向 × 4 次 = 32 次
python3 -u scale_k.py measure                         # 正式：默认 4 高度 × 2 方向 × 12 次 = 96 次
python3 -u scale_k.py analyze                         # 读 data/scale_k.csv 出结果


# ========== 09 传得稳：视觉偏移 0/1/3/5 mm 对抓取成功率 ==========
cd ../09_传得稳_偏移
python3 -u offset_place.py inspect            # 只读诊断与试算
python3 -u offset_place.py observe            # 实机会动，只到观察位，夹爪保持原状

python3 -u offset_place.py probe                      # 自检（不抓取、不下降）；先放好绿色方块再回车
python3 -u offset_place.py measure --offsets 0 --trials 8              # 预实验：只做 0 偏移基线
python3 -u offset_place.py measure --offsets 1,3,5 --trials 10         # 正式：每档 10 次（基线已做时）
python3 -u offset_place.py measure --offsets 0,1,3,5 --trials 10       # 或 4 档一起做
python3 -u offset_place.py analyze                    # 成功率、95% CI、失败类型构成


# ========== 10 动得顺：对中增益 × 运动模式 的收敛过程 ==========
cd ../10_动得顺_增益

python3 -u gain_converge.py probe                     # 体检：粗测 k + 演示一次对中，不写数据
python3 -u gain_converge.py probe --mode 0 --align-gain 0.4
python3 -u gain_converge.py measure                   # 正式：默认 增益0.4/0.8 × mode0/1 × 5 次 = 20 次
python3 -u gain_converge.py measure --gains 0.4,0.8,1.2 --modes 1 --trials 5   # 加一档看超调
python3 -u gain_converge.py measure --gains 0.4 --modes 1 --trials 8          # 只做一组预实验
python3 -u gain_converge.py analyze                   # 分组指标 + 收敛曲线 + 报告


# ========== 11 抓取金桔：视觉对中 + 夹爪抓取 ==========
cd ../11_抓取金桔

python3 -u grasp_kumquat.py probe                     # 只检测/对准演示，不抓取（放好金桔后回车或按 x 开始）
python3 -u grasp_kumquat.py measure --trials 8        # 正式抓取：默认 0 偏移、8 次；每档开始前回车
python3 -u grasp_kumquat.py measure --offsets 0,3,5 --trials 10   # 金桔也做偏移对比
python3 -u grasp_kumquat.py measure --stop-on-success --trials 20 # 成功一次就停，失败继续最多 20 次
python3 -u grasp_kumquat.py manual                    # 不规定起始位：键盘点动（q/a…y/h），按 x 自动抓一次，保持 5 s
python3 -u grasp_kumquat.py manual --hold-time 5      # 同上，明确保持 5 秒
python3 -u grasp_kumquat.py analyze                   # 成功率和失败类型统计
```

- **交互通用**：启动后先到观察位并暂停，按提示把目标放好；终端按**回车**继续、输入 `q` 回车取消（预览窗按回车/空格开始、`q` 跳过；按键只认当前有焦点的窗口）。11 的 `measure` 还可直接在画面里按 **`x`**：金桔在视野内任意位置即可，程序自动对中到画面中心后直接开始抓取（跳过首轮物体/偏移确认）。
- **08/09/10** 识别绿色方块（HSV），**11** 识别金桔（RGB）；**10** 只做对中移动，不下降、不夹取。
- **11 手动模式**：不先回观察位，用 `q/a、w/s、e/d、r/f、t/g、y/h` 点动 J1–J6（`p` 打印、`?` 提示），金桔在视野内后按 **`x`** 交回自动控制（回正时保持相机 XY 不变，避免金桔被甩出画面），随后自动对中、抓取、抬高保持 `--hold-time` 秒。
- `Ctrl+C` 随时停止；真实抓取前清场、手放电源旁，先跑 `probe` 确认抓取高度（`--grasp-z`，默认 111.7 需现场确认）再跑 `measure`。

## 坐标系约定（08/09/10/11 通用）

- **图像坐标系**：`u` 是横向（列索引，从左到右、向右为正，0..639），`v` 是纵向（行索引，从上到下、向下为正，0..479）。二者就是 OpenCV 的 `(x, y)`，数组索引为 `img[v, u]`；检测函数返回的 `(u, v)` 取自 `minAreaRect` 中心 `(x, y)`，顺序没有交换。
- **相机光学坐标系**：`Xc` 沿 `u` 向右、`Yc` 沿 `v` 向下、`Zc` 沿光轴向前（指向被拍物体），与 OpenCV `solvePnP` / `calibrateHandEye` 的相机系约定一致。`calibration.json` 中的 `T_ee_cam` 满足 `p_ee = T_ee_cam @ p_cam`（单位 mm）。
- **本机默认安装与姿态（`rx/ry/rz = 180/0/45`）**：光轴朝下（`Zc ≈ -Z_base`），相机 `Xc ≈ -Y_base`、`Yc ≈ -X_base`。因此：**基座 +X 移动对应图像 `v` 方向，基座 +Y 移动对应图像 `u` 方向**（不是 X↔u、Y↔v）；具体正负号由各脚本每次 `calibrate_view` 实测（当前安装为 `+X → v+`、`+Y → u+`）。
- **变量含义**：`du = u - cx` 是横向/列误差（`cx` 对应 `u`），`dv = v - cy` 是纵向/行误差（`cy` 对应 `v`）；`kx/ky` 的 **X/Y 指基座轴**：`kx` 是基座 X 方向 mm/px（由图像 `v` 方向变化 `dv` 测得），`ky` 是基座 Y 方向 mm/px（由图像 `u` 方向变化 `du` 测得）；`sx/sy` 是这两个方向的正负号。不要把 `kx/ky` 读成“图像 x/y 方向”。
- **画面十字**：预览窗黄十字是画面几何中心 `(320, 240)`，只用于显示；对中闭环的目标是标定主点 `(cx, cy) = (341.28, 268.80)`（`u↔cx`、`v↔cy`），所以对准后红点会略偏离黄十字，这是正常的。

## 分平台硬件准备（pip 之外必须做的）

一键脚本按系统二选一（都在仓库根目录跑，**已锁 `pymycobot==4.0.8`**，与代码行为一致）：

| 系统 | 一键装依赖 | 只体检不装 | 备注 |
|---|---|---|---|
| **Linux / WSL** | `bash setup_env_linux.sh` | `bash setup_env_linux.sh --check-only` | 若只有 Python 3.12/3.13，用 `PYTHON=python3.10 bash setup_env_linux.sh` 指定解释器 |
| **Windows 开发环境** | `powershell -ExecutionPolicy Bypass -File setup_env_win.ps1 -Venv` | 同上加 `-CheckOnly` | 优先用 `py -3.10/-3.11`；也可用 `$env:PYTHON="C:\Python310\python.exe"` 指定 |

> **两个脚本都不能双击直接跑，必须按上表用命令启动**：Windows 的 `.ps1` 直接双击/裸 `powershell -File` 会被执行策略拦住（"禁止运行脚本"），`-ExecutionPolicy Bypass` 只作用于当前进程、不永久改系统设置；Linux 脚本要进真正的 Linux/WSL 终端执行，在 Windows 的 Git Bash 里跑会在第 1 步报非 Linux 退出。体检可先加 `--check-only` / `-CheckOnly`，只查环境不装包。

两个脚本都只装 Python 依赖、都不改仓库已有脚本；**驱动、权限、USB 透传 pip 装不了**，按你的环境做下面对应的一栏：

| 环境 | 串口（机械臂） | 相机 |
|---|---|---|
| **原生 Linux** | 一般免驱；`sudo usermod -aG dialout,video $USER` 后重开终端；`ls /dev/ttyACM*` 确认 | 同上加 `video` 组；`ls /dev/video*` 确认 |
| **WSL（常用）** | 需从 Windows 透传（见下方三步）；进 WSL 后同样要 `dialout` 组 | 同样要 `usbipd attach` 透传 + `video` 组 |
| **Windows** | 装 CH340/CP210x 驱动，设备管理器看 `COMx`，用 `--port COMx` 或 `$env:MYCOBOT_PORT="COM5"` | UVC 免驱；认错换 `--cam 1` |
| **Mac** | 装 CH340/CP210x 驱动，设备名 `/dev/cu.usbmodem*`，用 `--port` 指定 | 系统设置 → 隐私与安全性 → 相机，给终端授权 |

**WSL 的 USB 透传（串口和相机都要做，最容易漏）**——在 Windows 管理员 PowerShell 里：

```powershell
winget install --interactive --exact dorssel.usbipd-win   # 装一次
usbipd list                                                  # 记下设备 BUSID
usbipd bind --busid <BUSID>                                  # 每台设备一次
usbipd attach --wsl --busid <BUSID>                          # 每次重开 WSL 后要重新 attach
```

附加后在 WSL 里 `ls /dev/ttyACM*`、`ls /dev/video*` 应能看到设备；用户组 `sudo usermod -aG dialout,video $USER`（一次即可，重开终端生效）。

**通用确认**：机械臂上电、底座屏幕停在 `Atom:ok`、串口没被 ROS/其他程序占用。自检命令 `python -u 01_基础与诊断/check_status.py`。手眼标定流程见 `07_手眼标定/README.md`。

## 运行须知
- 通信诊断只读。通过 GUI 或菜单启动运动任务时会先检查控制器状态，必要时尝试解除暂停和清错。各脚本的控制方式以源码为准。
- 真实动作前清场、手放电源旁，异常直接断电。

## 代码注释约定
每个脚本统一按以下格式写注释，改代码时请保持：
1. **文件头 docstring**：作用、前置条件、运行命令、风险（有没有运动、是否改标定）。
2. **每个函数 docstring**：写清"干什么"，并列出 `参数`、`返回`、必要时写 `异常` 和 `注意`（如异步接口必须 sleep）。
3. **关键行内注释**：只解释容易踩坑的点（异步等待、Z 轴限位、V4L2 后端等），不写废话。
4. **全部函数化**：不再整段平铺，入口统一 `main()` + `if __name__ == "__main__"`。
5. 调试输出统一走 `log()` 并带 `flush=True`，避免缓冲导致"看不到输出"。
