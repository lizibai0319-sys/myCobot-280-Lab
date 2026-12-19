# Experiment 09 update · v1.0.1

For new installations, download the full ZIP for your platform. For **v1.0.0**, use [myCobot-09-update-v1.0.1.zip](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/download/v1.0.1/myCobot-09-update-v1.0.1.zip). The update contains Python code and this guide. It contains no calibration, images or trial data.

1. End any task, close the console and back up your installation.
2. Extract the patch. Copy **all five .py files** from its **09_传得稳_偏移** folder into your existing folder of the same name.
3. Copy the three .py files in **ui** into **windows** on Windows or **console** on Mac. Replace matching files only. Do not replace entire folders.
4. Restart the console. In 09, choose **只读诊断与试算** to inspect power, pause, servo state, planned and measured values, joint limits and the observation solution. This check does not clear faults, resume or move the arm. If your USB serial port is missing, check the controller display and the base USB data connection first.

**只到观察位** moves only the arm. Before confirming, secure the base, empty the gripper, check the full path and cable slack, stay outside the working area and keep a physical cutoff in reach. From home the arm bends forward and the wrist rotates substantially. The default target is XYZ (220, 0, 190) mm and RPY (180, 0, 45) degrees. The controller is set to interpolation mode. Check the measured pose and the **观察位已到位** log.

**偏移抓取实验** runs a complete trial. Verify your table, camera calibration and grasp height first. Defaults are speed 10, one trial and zero offset. The camera opens after the arm settles. Confirm the green block from outside the workspace. The gripper opens, closes and reopens for calibration before the X/Y probes. Follow the object and offset prompts. **对中与空夹测试** checks alignment without descending to grasp.

If a command is acknowledged but the pose does not change, the program requests a stop after three seconds. Save the log. A communication or motion fault aborts the batch without an automatic return or release. Esc requests a software stop. This update has passed offline tests. Physical operation on the affected controller remains unverified.

## 中文更新方法

1. 结束任务，关闭控制台，备份原安装目录。解压小补丁。
2. 把补丁 **09_传得稳_偏移** 内的 **5 个 .py 文件** 全部复制到原同名目录。把 **ui** 内的 **3 个 .py 文件** 全部复制到 Windows 版的 **windows** 或 Mac 版的 **console**。只替换同名文件，保留原文件夹、标定和数据。
3. 重启控制台，在 09 选「只读诊断与试算」。此项不清错、不解除暂停、不运动。若找不到 USB 串口，先核实底座显示和 USB 数据连接。
4. 「只到观察位」会驱动六轴，不操作相机和夹爪。确认底座固定、夹爪空载、线缆和整段路径无干涉，人在活动范围外且随时能断电。从零位出发，大臂会向前弯、腕部会明显转动。默认位置 (220, 0, 190) mm，姿态 (180, 0, 45)°。程序会切到插补模式。请核对「观察位已到位」和实测值。
5. 完整抓取选「偏移抓取实验」，默认速度参数 10、零偏移、一次。先核实相机、标定、桌面和抓取高度。机械臂停稳后开相机，确认绿色方块和工作区后再点「继续」。随后进行空夹标定、X/Y 粗测、物体和偏移确认、对中、抓取、提升、放回。「对中与空夹测试」不下降抓取。

若控制器应答后 3 秒仍无实测位移，程序会请求停止。请保留日志，避免连续重试。通信或运动异常时不自动开爪或返回。Esc 是软件停止请求。已通过离线测试，尚未在故障实机上验证恢复运动。
