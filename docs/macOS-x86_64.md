# myCobot 280 Lab for macOS on Intel

08、09、10 各自按包内的 `docs/lab-08.md`、`docs/lab-09.md`、`docs/lab-10.md` 操作。

08、09、10 分别独立采集。采集结果只保存原始 CSV，详细操作及续跑见 [08–11 独立实验指南](docs/update-09.md)。

**macOS 13 or later** · x86_64 · Python 3.11.18 · AVFoundation

## Launch and check

1. Open **Apple menu → About This Mac**. A **Processor** field listing Intel identifies this build. On an Apple M-series Mac, download the arm64 release instead.
2. Download `myCobot-macOS-x86_64.zip` and its matching `.sha256` from the [release page](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases). If both files are in Downloads, verify them in Terminal.
   ```bash
   cd ~/Downloads
   shasum -a 256 -c myCobot-macOS-x86_64.sha256
   ```
   The check should print `OK`. If it fails, discard the damaged copy and download both files from the same release.
3. Double-click the ZIP in Finder. Open the extracted `myCobot-macOS-x86_64` folder on a writable local disk with 2 GB free. Keep the `macos`, `console` and numbered folders together.
4. Double-click **CHECK.command** once. Leave Terminal open while it unpacks Python and installs the bundled packages locally. It then checks the software, calibration samples, simulations and GUI. No Homebrew installation or internet access is required. Wait for the checks to finish before opening another launcher.
5. Double-click **START.command** to open the console. Keep Terminal open and the Mac awake while a task is active. **MENU.command** offers a text menu with **T** for self-check, **L** for devices, **D** for serial help and **Q** to quit.

## Try the controls without hardware

The interface is in Simplified Chinese. Leave the robot disconnected for this exercise.

1. Select **06 · 点动与拍照** and click **模拟运行** (Simulate). The preview should show a grid labeled `SIMULATION / NO CAMERA`.
2. With the console focused, click **+ Q** for J1, then press **A**. With the default step, the first joint moves from 0° to 2° and back on screen.
3. Press **C**. Look for **已保存** in the log. Simulation saves to a temporary directory and discards the image when the run ends.
4. Press **Esc** to end the simulation. In **07 · 手眼标定**, choose **随包样本验证** and run it. The bundled dataset should produce **21/21** valid samples.

**F5 runs the selected task.** Use the dedicated simulation button for virtual devices. Simulations test program flow and cannot establish clearance, reachability, or calibration quality.

## Connect the robot and camera

1. Secure the base, keep cables clear of the entire sweep, and keep a physical power cutoff within reach. Connect the external power supply and a USB data cable. Check for `Atom:ok` on the base.
2. Click **刷新设备** (Refresh). Choose the robot’s `/dev/cu.*` port, such as `/dev/cu.usbserial…` or `/dev/cu.wchusbserial…`. Keep the original capitalization when typing the full path in the menu.
3. Select **01 → 通信诊断** (read-only communication test) and click **运行任务**. A successful reply lists six joint angles. **软归零** in the same group moves all six joints toward zero.
4. Select the end-effector camera. Run **05 → 拍摄测试照** and inspect the picture before using any vision-guided task. Refresh and repeat this check after unplugging a camera.
5. Read the motion preview before selecting **启动实机** (Start hardware). Confirm only when the workspace is clear and an operator is present. The **02** single-joint demo targets **J5 = −110°** and stays there. Even detection tasks in **09–11** can move the arm.

On confirmed motion tasks, the controller check may clear a stored error and release a pause. Recovery can resume a previous movement. It does not automatically send the joints home. If a fault returns, stop and investigate it before retrying. **Esc** requests a software stop. If communication fails or movement is unexpected, use the physical cutoff.

## Controls and saved data

| Action | How to use it |
|---|---|
| Jog J1 through J6 | Use the on-screen buttons or the pairs Q/A, W/S, E/D, R/F, T/G and Y/H. Use an English input layout. |
| Check position or capture | P reads status. C saves a sample in 06 or 07. For 07 wait for READY. |
| Hand control back to automation | X homes the arm in 03 jog mode. In 11 manual mode X starts automatic alignment and grasping. |
| Continue or stop | Enter confirms a pending prompt. Esc requests a stop in the GUI. Use Ctrl+C in a running terminal experiment. |

- **04** requires a connected adaptive gripper. Skip gripper operations in **09** and **11** if you only have a camera.
- **05** overwrites `05_仅相机/camera_test.jpg`. **06** adds images and joint/pose rows to `06_相机与夹爪/images/` and its `jog_capture.csv`.
- **07** saves new captures under `07_手眼标定/capture_handeye/portable_data/`. The solve writes `handeye_result.json` there. Review it before updating any downstream configuration.
- **08–11** cover scale, placement offset, alignment gain and kumquat grasping. Each experiment reads its own `calibration.json`. Verify camera mounting, resolution, table height and grasp height for your setup. Each run saves raw CSV files under `data/runs/<run ID>/`.

Back up your captures, results and configuration files before installing an update. Extract each release into its own directory.

## Mac troubleshooting

- **Launch blocked** — This distribution is unsigned and has not been notarized by Apple. Verify the download and follow your Mac’s security policy. If a third-party extractor lost executable permissions, extract the original ZIP with Finder.
- **No serial port** — Check System Information → USB, the data cable and power. Close any serial monitor. If the USB adapter appears without a corresponding serial port, obtain a Intel-compatible macOS driver for its chipset from the manufacturer. System drivers are separate from the offline Python packages.
- **Blank camera** — In System Settings → Privacy & Security → Camera, allow access for the launching terminal application. Quit and reopen it, close other camera applications and retry 05.
- **Wrong architecture** — Use the arm64 archive on Apple silicon, even when Terminal runs through Rosetta. Intel Macs require this x86_64 archive and macOS 13 or later. Keep each build in a separate directory.

The archive, native library architectures and dependency set were checked on the build host. Run CHECK.command to test the native runtime, GUI, simulated trials and CSV recovery. The [macOS checks on GitHub](https://github.com/lizibai0319-sys/myCobot-280-Lab/actions/workflows/macos-offline.yml) use simulated devices. Camera authorization, physical USB communication and arm motion require local verification.

## Experiment 09 startup

Select **只读诊断与试算** for a read-only report and inverse kinematics check. It requires only the robot serial connection. **只到观察位** moves the arm to the observation pose without using a camera or gripper. From home, expect the arm to bend and the wrist to rotate substantially. Check the entire path and cable slack before confirming. Keep the gripper empty and a physical cutoff accessible.

**偏移抓取实验** starts a full trial. Defaults are speed 10, one trial and zero offset. Verify the actual grasp height first. After the arm settles, check the preview and confirm the block placement before gripper calibration. If the controller acknowledges a command but the arm stays still, the program requests a stop after three seconds. Do not repeatedly retry. Keep the log showing the planned and measured positions for troubleshooting.

## Experiments 08–11

Keep the shared `lab_control` folder next to the numbered folders. Automatic trials check the observation pose before opening the camera. A communication or positioning fault cancels the remaining moves. Inspect any held object before attempting recovery.

- **08** uses a green block to measure image scale at different heights. **绿色目标检测** uses the camera only. For **采集比例尺**, verify clearance at the lowest height, especially with a gripper attached.
- **09** tests grasping with different lateral offsets. See the startup instructions above.
- **10** compares alignment gains and joint or linear control with a green block. It does not grasp.
- **11** uses orange fruit. **手动定位抓取** starts in manual mode. X requests the switch to automatic grasping after checking the last jog. **金桔抓取实验** starts at the observation pose. Verify grasp height first.

Use **恢复 CSV** to restore missing CSV files from saved trials without connecting to hardware.
