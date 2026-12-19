# Experiment 09 update · v1.0.1

For a fresh install, use the full ZIP for your platform. Existing **v1.0.0** installations on Mac and Windows can use the small **myCobot-09-update-v1.0.1.zip** from [the release](https://github.com/lizibai0319-sys/myCobot-280-Lab/releases/tag/v1.0.1).

1. End the current task and close the console. Keep a backup of your original 09 folder.
2. Extract the update ZIP. Copy only **common.py** and **offset_place.py** into the existing **09_传得稳_偏移** folder alongside **calibration.json**. Replace both scripts together. Leave all other folders and configuration files in place.
3. Restart the console. Check the camera in 05. Confirm an empty adaptive gripper is attached and that the entire path is clear before accepting any move.
4. Choose 09. **对中与空夹测试** checks alignment only. **偏移抓取实验** runs complete grasp trials. Check the actual grasp height before trying one trial at offset 0.

The first motion targets the observation pose, by default XYZ (220, 0, 190) mm and RPY (180, 0, 45) degrees in joint mode. Watch for **观察位已到位**. Only then does the camera open. With the green block visible and the workspace clear, choose **继续**. The gripper will open, close and reopen for calibration. The arm then probes X and Y. Follow the object and offset prompts before grasping.

If the controller reports a fault, positioning fails or the task is interrupted, automatic motion stops. The program does not send a return move or open the gripper during fault cleanup. Check the physical setup before restarting. Esc requests a software stop. Keep a physical cutoff within reach.

## 中文更新方法

1. 结束任务并关闭控制台。备份原 09 文件夹，解压小补丁。
2. 只把 **common.py** 和 **offset_place.py** 一起复制到现有的 **09_传得稳_偏移** 文件夹，替换同名文件。不要替换整个文件夹，也不要改动 calibration.json、data 或 result。无需管理员权限。
3. 重启控制台，用 05 确认末端相机。先确认自适应夹爪空载，清空整个运动范围，人在范围外并能随时断电。
4. 选 09 的 **偏移抓取实验** 进行完整抓取。先核对实际抓取高度，建议先选偏移组 0、每组次数 1。「对中与空夹测试」不会下降抓取。
5. 确认后先到观察位，默认位置 (220, 0, 190) mm，姿态 (180, 0, 45)°。看到「观察位已到位」后相机才启动。按提示放好方块，手离开工作区后再点「继续」。空夹标定和 X、Y 粗测后，还需按提示确认物体和偏移。

位置超时、控制器异常或中断时停止，不自动张爪或返回观察位。若仍握着物体，请先检查现场。Esc 是软件停止请求，通信失效时使用现场急停或断电。
