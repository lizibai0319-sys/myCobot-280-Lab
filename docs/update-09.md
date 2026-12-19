# Experiments 08–11 update · v1.0.1

For new installations, download the full ZIP for your platform. For **v1.0.0**, use [myCobot-08-11-update-v1.0.1.zip](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/download/v1.0.1/myCobot-08-11-update-v1.0.1.zip). The update contains Python code and this guide. It contains no calibration, images or trial data.

1. End any task, close the console and back up your installation.
2. Extract the patch. Copy its **lab_control** folder next to your existing numbered folders. Copy both .py files from each patch folder (08, 09, 10 and 11) into the matching installed folder.
3. Copy the three .py files in **ui** into **windows** on Windows or **console** on Mac. Replace matching files only. Do not replace entire folders.
4. Restart the console. In 09, choose **只读诊断与试算** to inspect power, pause, servo state, planned and measured values, joint limits and the observation solution. This check does not clear faults, resume or move the arm. If your USB serial port is missing, check the controller display and the base USB data connection first.

### Choosing an experiment

- **08** measures image scale from a green target. Only the camera is used for **绿色目标检测**. Check clearance at the lowest height before starting measurements.
- **09** measures how deliberate offsets affect grasping. Start with the read-only option above.
- **10** compares gains and movement modes while aligning to a green target. It does not use the gripper.
- **11** uses orange fruit. The manual operation waits for jog input and X before automatic grasping. The other two hardware operations move to observation first.
- Select **离线分析** after collection in each experiment to generate reports from that folder's data.

### Experiment 09

**只到观察位** moves only the arm. Before confirming, secure the base, empty the gripper, check the full path and cable slack, stay outside the working area and keep a physical cutoff in reach. From home the arm bends forward and the wrist rotates substantially. The default target is XYZ (220, 0, 190) mm and RPY (180, 0, 45) degrees. The controller is set to interpolation mode. Check the measured pose and the **观察位已到位** log.

**偏移抓取实验** runs a complete trial. Verify your table, camera calibration and grasp height first. Defaults are speed 10, one trial and zero offset. The camera opens after the arm settles. Confirm the green block from outside the workspace. The gripper opens, closes and reopens for calibration before the X/Y probes. Follow the object and offset prompts. **对中与空夹测试** checks alignment without descending to grasp.

If a command is acknowledged but the pose does not change, the program requests a stop after three seconds. Save the log. A communication or motion fault aborts the batch without an automatic return or release. Esc requests a software stop. This update has passed offline tests. The controller reached observation in a user-run test, then lost pose feedback during the X probe. The subsequent stop was unconfirmed. The new handling has been tested offline, not through a complete physical trial.

After a single missing pose during motion, the controller state must be valid before one new read. Missing feedback is never counted as arrival. If the log shows **停止未确认**, keep clear and use a physical cutoff if the robot may still be moving. Do not restart until the machine is stationary and communication has been checked.

## 中文更新方法

1. 结束任务，关闭控制台，备份原安装目录。解压小补丁。
2. 把 **lab_control** 文件夹复制到原安装目录，与编号目录并列。将补丁 08、09、10、11 四个目录中各自的 **2 个 .py 文件** 复制到原对应目录。把 **ui** 内的 **3 个 .py 文件** 全部复制到 Windows 版的 **windows** 或 Mac 版的 **console**。只替换同名文件，保留原文件夹、标定和数据。
3. 重启控制台，在 09 选「只读诊断与试算」。此项不清错、不解除暂停、不运动。若找不到 USB 串口，先核实底座显示和 USB 数据连接。
4. 「只到观察位」会驱动六轴，不操作相机和夹爪。确认底座固定、夹爪空载、线缆和整段路径无干涉，人在活动范围外且随时能断电。从零位出发，大臂会向前弯、腕部会明显转动。默认位置 (220, 0, 190) mm，姿态 (180, 0, 45)°。程序会切到插补模式。请核对「观察位已到位」和实测值。
5. 完整抓取选「偏移抓取实验」，默认速度参数 10、零偏移、一次。先核实相机、标定、桌面和抓取高度。机械臂停稳后开相机，确认绿色方块和工作区后再点「继续」。随后进行空夹标定、X/Y 粗测、物体和偏移确认、对中、抓取、提升、放回。「对中与空夹测试」不下降抓取。

若控制器应答后 3 秒仍无实测位移，程序会请求停止。请保留日志，避免连续重试。通信或运动异常时不自动开爪或返回。Esc 是软件停止请求。实机已到过观察位，但 X 粗测时出现过位姿丢失和停止未确认。新版已离线验证，完整实机抓取尚未验证。若出现「停止未确认」，请远离运动范围，必要时立即使用现场急停或安全断电。确认设备静止并排查通信前请勿再次启动。


08 的「绿色目标检测」只用相机。采集时先确认最低高度下夹爪和桌面不会接触。10 比较关节、直线两种运动模式下的对中增益。11 用金桔，手动模式点动后按 X 才交给自动抓取。四项分别通过「离线分析」生成结果。请核对设备安装和实际标定，模拟验证不代表实机已经到位。
