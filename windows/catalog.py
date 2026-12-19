"""控制台的任务、设备、动作预告及常用参数。脚本入口与命令行菜单共用。"""
from dataclasses import dataclass
import math
from launcher import TASKS, script_path

GROUPS = [
    "基础与诊断", "机械臂基础", "机械臂进阶", "夹爪控制", "相机测试", "点动与拍照",
    "手眼标定", "抓得准 · 比例尺", "传得稳 · 偏移", "动得顺 · 增益", "抓取金桔",
]
JOINTS = ["底座", "肩部", "肘部", "腕部俯仰", "腕部转动", "末端"]
KEYS = ("qa","ws","ed","rf","tg","yh")
FIELDS = {
    "step": ("点动步长 °", "2", 0.1, 5), "jog-step": ("点动步长 °", "2", 0.1, 5),
    "speed": ("运动速度", "20", 1, 50), "trials": ("每组次数", "1", 1, 100),
    "grasp-z": ("抓取高度 mm", "111.7", 60, 180),
    "obs-z": ("观察高度 mm", "190", 60, 215),
    "heights": ("高度组 mm", "90,120,150,180", 60, 205),
    "offsets": ("偏移组 mm", "0,1,3,5", 0, 15),
    "align-gain": ("对中增益", "0.8", 0.05, 1.5),
    "gains": ("增益组", "0.4,0.8", 0.05, 1.5),
    "modes": ("运动模式组", "0,1", 0, 1), "mode": ("运动模式", "1", 0, 1),
    "min-tags": ("最少标记数", "4", 4, 36),
}
@dataclass(frozen=True)
class Action:
    key: str
    title: str
    hint: str
    command: str = ""
    fields: str = ""

    @property
    def group(self):
        return TASKS[self.key][1]

    @property
    def path(self):
        return script_path(self.group, TASKS[self.key][2])

    @property
    def devices(self):
        if self.command == "inspect":
            return "S"
        if self.command == "observe":
            return "R"
        if self.command in ("export","sample"):
            return ""
        if self.group == "08" and self.command == "probe":
            return "C"
        return TASKS[self.key][3]

    @property
    def jog(self):
        return self.key in ("7","12","14") or self.command == "manual"

    @property
    def moving(self):
        return "R" in self.devices

    @property
    def claw(self):
        return self.key == "11" or (self.group in ("09","11") and self.moving and self.command != "observe")

    def defaults(self):
        values = {f: FIELDS[f][1] for f in self.fields.split()}
        if "trials" in values:
            values["trials"] = {"08":"12","09":"1","10":"5","11":"8"}[self.group]
        if self.group >= "08" and "speed" in values:
            values["speed"] = "10"
        if self.group in ("09","11") and "offsets" in values:
            values["offsets"] = "0"
        return values

    def arguments(self, params):
        args = self.command.split() if self.command != "sample" else []
        for f in self.fields.split():
            label, _, low, high = FIELDS[f]
            parts = [x.strip() for x in params[f].replace("，",",").split(",")]
            try:
                if f not in ("heights","offsets","modes","gains") and len(parts) != 1:
                    raise ValueError
                parse = int if f in ("trials","speed","mode","modes","min-tags") else float
                values = [parse(x) for x in parts]
                if len(parts)>32 or not all(math.isfinite(x) and low<=x<=high for x in values):
                    raise ValueError
            except ValueError:
                raise ValueError(f"请检查「{label}」，范围 {low} – {high}，分组用逗号隔开。") from None
            args.extend(["--"+f, ",".join(parts)])
        if "obs-z" in params and "grasp-z" in params and float(params["obs-z"]) <= float(params["grasp-z"]) + 30:
            raise ValueError("观察高度需要比抓取高度高出 30 mm 以上。")
        if params.get("_batch") and self.command in ("measure", "export"):
            args.extend(["--resume" if self.command=="measure" else "--batch", params["_batch"]])
        if self.command in ("manual","measure") and self.group in ("09","11"):
            if float(params["grasp-z"]) + 60 > float(params["obs-z"]):
                raise ValueError("观察高度应覆盖抓取高度加 60 mm 抬升距离。")
        return args


CSV_RECOVERY = "从已保存的试验记录补全本实验缺失的 CSV。无需连接设备。"
ACTIONS = [
    Action("1","通信诊断","读取六个关节的实际角度，检查 USB 串口和控制器应答。机械臂保持静止。"),
    Action("3","软归零","六轴转向 0°，机械臂应恢复竖直。零点标定不会改变。"),
    Action("4","单关节转动","第 5 关节转到 −110°，腕部大幅偏转。随后显示六轴限位，停在目标姿态。"),
    Action("5","六轴联动","先回零，J1–J5 转到 30°，J6 转到 20°，整体倾斜后回零。"),
    Action("6","垂直下降","先回零，末端下降 150 mm，肘部明显弯曲，再回起点。检查下方空间。"),
    Action("7","键盘与鼠标点动","启动后用每轴的加减按钮或 Q/A 至 Y/H 点动。每按一次只改变一轴。X 回零，P 读状态。",fields="step speed"),
    Action("8","进阶运动演示","依次回零、Z 下降 30 mm 并返回、J2 转 20°、Z 下降 20 mm、X 平移 20 mm。穿插归零。"),
    Action("9","分段步进","先回零，再分段弯折至 J2 约 115°、J3 约 −143°、J6 约 138°。到位停留，注意线缆。"),
    Action("10","摆动与灯光","先回零并大幅弯臂，再以速度 80 在两姿态间摆动约 30 秒，蓝绿灯交替。结束停在最后姿态。"),
    Action("11","开合与分级测试","须装自适应夹爪。先张开再闭合，随后按 0–100 分级变化。无有效读数将取消。"),
    Action("2","拍摄测试照","从指定相机抓取一帧，更新本任务的 camera_test.jpg。画面应清晰、无绿屏。"),
    Action("12","实时点动与拍照","末端随选定关节转动，预览画面同步变化。按 C 保存照片及当前位姿，按 P 读取状态。",fields="step speed"),
    Action("13","标定板检测","面向 6×6 双格黑边标定板，检查标记数量和重投影误差。只使用相机。"),
    Action("14","点动采集样本","逐轴点动改变姿态。预览出现 READY 后按 C 采集，合格样本写入 portable_data。",fields="step speed min-tags"),
    Action("15","新样本质检","检查 portable_data 内新拍的标定图像，并输出标注图。"),
    Action("16","求解手眼关系","读取新图像与位姿，生成 handeye_result.json。不会覆写 08–11 的标定。"),
    Action("16","随包样本验证","用 21 组随包样本离线求解，并检查实验依赖。结果写入临时目录。","sample"),
    Action("17","绿色目标检测","只用相机检查绿色方块。移动方块时，画面应显示跟随目标的标记。按 Q 退出。","probe"),
    Action("17","移至观察位检测","机械臂移向观察位并尝试张开夹爪，画面显示目标检测标记。","probe --move","speed"),
    Action("17","采集比例尺","先到观察位，检测到夹爪后张开。机械臂依次到达多个高度，并沿 X、Y 移动测量像素比例。请核对桌面高度。","measure","heights trials speed"),
    Action("17","恢复 CSV",CSV_RECOVERY,"export"),
    Action("18","对中与空夹测试","先以关节模式前往 X 220、Y 0 和设定的观察高度，夹爪保持原状。停稳后开相机，确认后测空夹并对中，不下降抓取。","probe","obs-z speed"),
    Action("18","偏移抓取实验","先以关节模式前往 X 220、Y 0 和设定的观察高度，夹爪保持原状。停稳后开相机。确认后测空夹、对中、下降、合爪、提升并放回。先核对实际抓取高度。","measure","offsets trials grasp-z obs-z speed"),
    Action("18","恢复 CSV",CSV_RECOVERY,"export"),
    Action("19","单次对中","移到观察位后小幅探测，再按指定增益和模式对中绿色方块。模式 0 关节，1 直线。","probe","align-gain mode speed"),
    Action("19","增益收敛实验","按增益和运动模式分组重复对中，记录误差变化与轨迹。","measure","gains modes trials speed"),
    Action("19","恢复 CSV",CSV_RECOVERY,"export"),
    Action("20","金桔对中测试","移到观察位后进行空夹开合标定和金桔对中，不下降抓取。请先完成桌面高度和手眼标定。","probe","obs-z speed"),
    Action("20","手动定位抓取","在当前姿态打开夹爪，再手动点动。按 X 后回正到观察高度，空夹标定、对中、下降、闭合、提升并放回。","manual","jog-step grasp-z obs-z speed"),
    Action("20","金桔抓取实验","先到观察位，确认后标定夹爪、对中、下降、合爪、提升、保持并放回。先核对抓取高度。","measure","offsets trials grasp-z obs-z speed"),
    Action("20","恢复 CSV",CSV_RECOVERY,"export"),
    # Keep existing worker indices stable for consoles opened before the update.
    Action("18","只读诊断与试算","读取电源、暂停、伺服、规划角和实测位姿，检查观察位逆解与限位。不会清错、解除暂停或驱动机械臂。","inspect","obs-z"),
    Action("18","只到观察位","仅控制六轴到 X 220、Y 0 和设定高度。从零位出发，大臂会向前弯，腕部会大幅旋转。确认空载和线缆余量。保持目标位，不开相机、不动夹爪。","observe","obs-z speed"),
]

