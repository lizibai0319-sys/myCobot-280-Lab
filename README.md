# myCobot 280 Lab

独立操作单  ·  [08 比例尺](docs/lab-08.md)  ·  [09 偏移抓取](docs/lab-09.md)  ·  [10 增益对中](docs/lab-10.md)

08、09、10 分别独立采集。采集结果只保存原始 CSV，详细操作及续跑见 [08–11 独立实验指南](docs/update-09.md)。

A desktop workspace for **myCobot 280 M5** robotics and computer vision experiments. Explore six-axis motion with a simulated controller, pair camera images with robot poses, solve hand–eye calibration from 21 included samples, and record grasping trials.

The console and experiment prompts are in **Simplified Chinese**. Each download includes an English guide with the matching Chinese button labels and a Chinese quick start.

## 08–10 论文资料下载

**[下载论文与图表学生分发包（ZIP，约 1.6 MB）](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/download/paper-kit-08-10/paper-kit-08-10.zip)**　·　[查看分发说明](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/tag/paper-kit-08-10)

解压后按项目编号打开论文框架。每个项目附实机拍摄清单、AI 分析提示词、3 张历史数据图和 1 份 Excel 透视工作簿。请保留同级的「图表」文件夹。

## Download

Choose **one ZIP** for your computer. Each release includes its own Python runtime and offline dependencies. The GitHub **Code → Download ZIP** option contains source files only.

| Computer | Offline package | English guide | SHA-256 |
|---|---|---|---|
| Apple silicon Mac · macOS 13+ | [Download arm64](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/latest/download/myCobot-macOS-arm64.zip) | [Apple silicon](docs/macOS-arm64.md) | [Verify](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/latest/download/myCobot-macOS-arm64.sha256) |
| Intel Mac · macOS 13+ | [Download x86_64](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/latest/download/myCobot-macOS-x86_64.zip) | [Intel](docs/macOS-x86_64.md) | [Verify](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/latest/download/myCobot-macOS-x86_64.sha256) |
| Windows 10 or 11 · x64 | [Download Windows x64](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/latest/download/myCobot-Windows-x64.zip) | [Windows](docs/Windows-x64.md) | [Verify](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/latest/download/myCobot-Windows-x64.sha256) |

On a Mac, check **Apple menu → About This Mac**. Choose arm64 for an Apple M-series chip and x86_64 for an Intel processor. Both Mac distributions are unsigned and have not been notarized by Apple.

## First run without a robot

1. Extract the full archive to a writable local folder. Keep the application, numbered experiment folders and runtime together.
2. **Windows** — Open `MENU.cmd`, enter **T** for the software check, then quit with **Q** and launch `START.cmd`.
3. **macOS** — Open `CHECK.command` and let the first-run setup finish. It installs the bundled dependencies inside the extracted folder. Launch `START.command` and leave Terminal open.
4. Choose **06 · 点动与拍照** and click **模拟运行** (Simulate). Click **+ Q** for joint 1, then press **A**. The joint should return to its starting angle. Press **C** to capture a temporary test frame and **Esc** to end the simulation.
5. Choose **07 · 手眼标定 → 随包样本验证** to solve the included dataset. A successful run reports **21/21** samples. Your own captures stay separate.

![The Chinese control panel running experiment 06 with a simulated grid, joint controls and capture log](docs/console.png)

## Experiment map

**Experiments 08–11** share the motion controller in `lab_control/`. Keep this directory alongside the numbered folders. Use the [08–11 upgrade guide](docs/update-09.md) to update an existing v1.0.0 installation. Automatic operations verify the observation pose before opening the camera. The camera-only option in 08 and manual positioning in 11 have their own startup paths.

**Experiment 09** has two diagnostic options. **只读诊断与试算** reads the controller state and checks the observation pose without moving. **只到观察位** moves only the arm, with no camera or gripper commands. **偏移抓取实验** starts a full trial after the observation pose has been verified. Its defaults are speed 10, one trial and zero offset. The [update guide](docs/update-09.md) explains how to keep calibration and trial data.

A controller can acknowledge a motion command while the measured pose stays unchanged. In that case 09 requests a stop after three seconds without resending the target. A user-run test confirmed arrival at observation but later lost position feedback during a horizontal probe. A complete physical trial remains unverified. If a stop is unconfirmed, keep clear and use the physical cutoff if motion may continue.

| Group | Experiment | What to look for |
|---|---|---|
| 01 | Diagnostics and homing | Read six joint angles or deliberately command a return to zero. |
| 02 | Basic motion | Compare single-joint, coordinated and vertical moves. |
| 03 | Advanced motion | Jog individual joints, run segmented movements and observe the LED sequence. |
| 04 | Adaptive gripper | Check opening, closing and intermediate positions. |
| 05 | Camera | Identify the correct video feed and save a test frame. |
| 06 | Jog and capture | Record images with six joint angles and a Cartesian pose. |
| 07 | Hand–eye calibration | Inspect the AprilGrid, capture poses, check detections and solve the camera transform. |
| 08 | Pixel scale | Measure how the pixel-to-millimeter ratio changes with height. |
| 09 | Placement offset | Compare grasp results across deliberate offsets. |
| 10 | Alignment gain | Compare convergence and trajectories across gains and motion modes. |
| 11 | Kumquat grasping | Align, grasp and evaluate trials, with optional manual positioning. |

Groups **01–06** support simulation. Group **07** includes a sample dataset. Groups **08–11** save raw CSV files in separate run folders.

## Before using hardware

- Connect external power and a USB data cable. Check for `Atom:ok`, then select **刷新设备** (Refresh). Choose the robot’s `COM` port on Windows or `/dev/cu.*` device on macOS.
- Run **01 → 通信诊断** for a read-only test. **软归零** moves the arm. Confirm the camera view in **05** before any vision-guided operation.
- Secure the base and clear the full sweep of the arm and cables. Remain outside the workspace with a physical power cutoff within reach. Read each motion preview before confirming. Even a detection test can move the arm.
- After confirmation, the software checks controller status and may clear an error or release a pause. Recovery can resume an earlier movement. Investigate recurring faults before retrying.
- **Esc** requests a software stop. Use the physical cutoff if communication fails or movement is unexpected. Simulations cannot establish clearance or reachability.

Only run gripper tasks with the correct end effector attached. Treat the supplied camera parameters, mounting transform and heights as examples. Verify them on your own equipment before motion.

## Data and calibration

Use **打开任务目录** to open the selected experiment folder. Back up your results and configuration before upgrading.

| Output | Location relative to the extracted folder |
|---|---|
| Latest camera test | `05_仅相机/camera_test.jpg` |
| Jog images and pose log | `06_相机与夹爪/images/` and `jog_capture.csv` inside it |
| New calibration captures and solution | `07_手眼标定/capture_handeye/portable_data/` |
| Raw trial CSVs | `data/runs/<run ID>/` inside the corresponding 08–11 folder |

A new hand–eye solution does not overwrite the separate `calibration.json` files used by experiments 08–11. Review the result before applying it.

## Build from source

For development, clone the repository with Git. Run the following commands from its root. Initial builds need network access for pinned dependencies. The build scripts place release archives and checksum files in `outputs/`.

**Windows x64** — Run `START.cmd` once to prepare the embedded runtime, then close the console. In PowerShell run

```powershell
.\runtime\python.exe -B -X utf8 windows\simulate.py
.\runtime\python.exe -B -X utf8 tests\test_09.py
.\runtime\python.exe -B -X utf8 tests\test_09_worker.py
.\runtime\python.exe -B -X utf8 tests\test_labs.py
.\runtime\python.exe -B -X utf8 tests\test_labs.py --defaults
.\runtime\python.exe -B -X utf8 windows\package.py
.\runtime\python.exe -B -X utf8 windows\test_release.py
```

**macOS packages** — Use Python 3.11 or later with Git. Choose the target architecture. The packaging script uses separate lock files and verifies downloaded artifacts against pinned hashes.

```bash
python3 macos/package.py arm64
python3 macos/package.py x86_64
```

The shared Qt console, task definitions and worker live in `windows/` in the source tree. Mac releases place those modules in `console/`. See the [Chinese script reference](docs/Script-Reference.zh-CN.md) for command-line experiments and coordinate conventions.

## Verification scope

The Windows release was extracted and tested on Windows x64 with the bundled runtime. The default 08–11 settings completed 125 simulated trials (96 scale measurements, 1 block grasp, 20 gain comparisons and 8 fruit trials). Offline 08–11 checks covered image scale, pick and place, gain comparison, manual handoff, fault handling and CSV recovery using simulated devices. Full physical runs of 08–11 remain unverified. Other checks covered the GUI, simulated control, controller recovery, sample calibration and experiment command-line help. The two Mac archives were checked for dependency compatibility, Mach-O architectures, executable permissions and shell syntax. See the [native Intel and Apple silicon checks](https://github.com/lizibai0319-sys/myCobot-280-Lab/actions/workflows/macos-offline.yml) for first launch, simulation and CSV verification. Camera authorization and physical USB communication require local verification.

[All releases](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases) · [Report an issue](https://github.com/lizibai0319-sys/myCobot-280-Lab/issues)
