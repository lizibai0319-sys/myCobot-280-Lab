"""Windows 和 macOS 的便携入口，支持 GUI、文字菜单和离线自检。"""
import contextlib
import io
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import traceback

ROOT = Path(__file__).resolve().parents[1]
MAC = sys.platform == "darwin"
# 每个入口都显式声明需要的硬件。probe 在 09–11 中也会移动机械臂。
# 编号 -> 说明、目录前缀、脚本、设备 (R 机械臂，C 相机，S 串口只读)
TASKS = {
    "1": ("机械臂通信诊断（只读）", "01", "check_status", "S"),
    "2": ("相机拍一张测试照", "05", "test_camera", "C"),
    "3": ("软归零", "01", "reset_home", "R"),
    "4": ("单关节转动", "02", "send_angle", "R"),
    "5": ("六关节摆动", "02", "test_move", "R"),
    "6": ("垂直下降与回位", "02", "test_flat", "R"),
    "7": ("键盘遥控", "03", "keyboard_teleop", "R"),
    "8": ("进阶运动演示", "03", "test_advanced", "R"),
    "9": ("步进运动", "03", "test_step", "R"),
    "10": ("摆动与灯光", "03", "test_dance", "R"),
    "11": ("夹爪开合", "04", "test_claw", "R"),
    "12": ("点动与拍照", "06", "jog_capture", "RC"),
    "13": ("标定板检测", "07", "probe_detect", "C"),
    "14": ("手眼采集（新数据）", "07", "handeye_capture", "RC"),
    "15": ("检查新采集的图像", "07", "debug_tags", ""),
    "16": ("求解新手眼数据", "07", "handeye_solve", ""),
    "17": ("08  抓得准 · 比例尺", "08", "scale_k", "RC"),
    "18": ("09  传得稳 · 偏移", "09", "offset_place", "RC"),
    "19": ("10  动得顺 · 增益", "10", "gain_converge", "RC"),
    "20": ("11  抓取金桔", "11", "grasp_kumquat", "RC"),
}


def script_path(group, name):
    """按相对位置查找入口，兼容中文和空格。"""
    folder, = ROOT.glob(group + "_*")
    if group == "07":
        folder /= "capture_handeye"
    return folder / (name + ".py")


def serial_ports():
    from serial.tools.list_ports import comports
    ports = sorted(comports())
    if MAC:
        return [p for p in ports if p.device.startswith("/dev/cu.") and
                not p.device.lower().startswith(("/dev/cu.bluetooth", "/dev/cu.debug-console",
                                                 "/dev/cu.wlan-debug", "/dev/cu.airpods"))]
    return [p for p in ports if not p.hwid.upper().startswith("BTH")]


def camera_devices():
    import cv2
    from cv2_enumerate_cameras import enumerate_cameras
    backend = cv2.CAP_AVFOUNDATION if MAC else cv2.CAP_DSHOW
    return list(enumerate_cameras(backend))


def list_devices():
    """仅枚举设备名称，不打开串口或摄像头。"""
    ports = serial_ports()
    cameras = camera_devices()
    print("串口  " + ("  /  ".join(f"{p.device} {p.description}" for p in ports) or "未发现"))
    print("相机  " + ("  /  ".join(f"{c.index} {c.name}" for c in cameras) or "未发现"))


def choose(options, label, default=None):
    """显示选项。只有一个候选时自动选取，多个候选需手动指定。"""
    if not options:
        raise RuntimeError(f"找不到{label}。请检查 USB 数据线、驱动和系统权限。")
    if len(options) == 1:
        default = next(iter(options))
    if default is not None:
        print(f"{label}  {default}  {options[default]}")
        return default
    for key, value in options.items():
        print(f"  {key:>4}   {value}")
    while True:
        key = input(f"选择{label}（回车返回）> ").strip().upper()
        if not key:
            raise KeyboardInterrupt
        if key in options:
            return key


def select_port():
    """优先选择唯一已知 USB 转串口，忽略蓝牙虚拟串口。"""
    ports = serial_ports()
    known = {(0x1A86, 0x55D4), (0x1A86, 0x7523), (0x10C4, 0xEA60)}
    candidates = [p.device for p in ports if (p.vid, p.pid) in known]
    if not ports:
        raise RuntimeError("没有 USB 串口。检查底座数据线，缺少驱动时回主菜单选 D。")
    names = {p.device: p.description for p in ports}
    if len(candidates) == 1 and (len(ports) == 1 if MAC else sum(p.vid is not None for p in ports) == 1):
        return choose(names, "串口", candidates[0])
    # 没有识别到常见芯片时，即便只有 COM1 也不能假定它就是机械臂。
    print("请确认机械臂对应的端口，输入完整路径，保留大小写。" if MAC else
          "请确认机械臂对应的端口，输入完整串口号，例如 COM5。")
    for key, value in names.items():
        print(f"  {key}  {value}")
    selected = input("串口（回车取消）> ").strip()
    if not MAC:
        selected = selected.upper()
    if selected not in names:
        raise KeyboardInterrupt
    return selected


def select_camera():
    """按当前平台后端的实际索引选择相机。"""
    cameras = camera_devices()
    names = {str(c.index): c.name for c in cameras}
    return choose(names, "相机编号")


def run_task(key, args):
    """单独进程运行实验，隔离同名 common 模块和设备句柄。"""
    label, group, name, devices = TASKS[key]
    path = script_path(group, name)
    env = os.environ.copy()
    if group == "07":
        work = path.parent / "portable_data"
        env["MYCOBOT_HANDEYE_DIR"] = str(work)
        if key in ("15", "16") and not (work / "images" / "coords.json").is_file():
            raise RuntimeError("还没有新采集的数据，请先选 14。用随包样本测试请选 T。")
    if group >= "08":
        modes = {"1": "probe", "2": "measure", "3": "export"}
        print("1  检测演示     2  独立采集     3  恢复 CSV")
        if group == "09":
            print("4  只读诊断与试算     5  只到观察位（实机会动）")
            modes.update({"4": "inspect", "5": "observe"})
        if group == "11":
            print("4  手动点动抓取")
            modes["4"] = "manual"
        if group == "08":
            print("5  移到观察位后检测")
            modes["5"] = "probe"
        if not args:
            mode = input("选择模式（回车返回）> ").strip()
            if mode not in modes:
                return 0
            args = [modes[mode]] + (["--move"] if mode == "5" and group == "08" else [])
        if args[0] not in modes.values() and args[0] not in ("-h", "--help"):
            raise ValueError("请选择 probe、measure、export 或支持的 manual 模式。")
        if args[0] == "export" or "-h" in args or "--help" in args:
            devices = ""
        elif group == "09" and args[0] in ("inspect", "observe"):
            devices = "S" if args[0] == "inspect" else "R"
        elif group == "08" and args[0] == "probe" and set(args[1:]) <= {"--mask"}:
            devices = "C"
    elif args:
        raise ValueError("该菜单项无需额外参数。")

    if any(a.startswith(("--po", "--ca")) for a in args):
        raise ValueError("请通过菜单选择串口与相机，勿重复指定。")
    if "S" in devices or "R" in devices:
        env["MYCOBOT_PORT"] = select_port()
    if "C" in devices:
        camera = env["MYCOBOT_CAM"] = select_camera()
        if group >= "08":
            cam = next((c for c in camera_devices() if str(c.index) == camera), None)
            if cam is None:
                raise RuntimeError("相机列表发生变化，请重新选择")
            env["MYCOBOT_CAMERA_PATH"] = str(cam.path or cam.name)
        if group != "05":
            args = [*args, "--cam", camera]
    if "R" in devices:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from catalog import ACTIONS
        hint = next((a.hint for a in ACTIONS if a.key == key and
                     (not args or a.command.split() == args[:len(a.command.split())]) and a.moving), "")
        print(hint)
        print(f"\n{label} 将控制真实机械臂或夹爪。请确认端口、标定、工作区及运动范围。")
        if input("输入 YES 继续，其余输入取消 > ").strip() != "YES":
            return 0
        if group < "08":
            from task_worker import recover
            recover(env["MYCOBOT_PORT"], automatic=True)
        else:
            env["MYCOBOT_MENU"] = "1"
    if key == "1" and input("确认该串口连接的是 myCobot，回车读取角度，输入 Q 取消 > ").strip():
        return 0

    # 嵌入版 Python 的 ._pth 故意不读取系统路径，只为当前子进程添加实验目录。
    runner = ("import sys, runpy, os; sys.argv.pop(0); "
              "sys.path.insert(0, os.getcwd()); runpy.run_path(sys.argv[0], run_name='__main__')")
    print(f"\n运行 {path.name} {' '.join(args)}\n")
    return subprocess.call([sys.executable, "-B", "-X", "utf8", "-u", "-c", runner,
                            str(path), *args], cwd=path.parent, env=env)


def self_check():
    """无硬件自检。只在临时目录写测试结果，原始标定和采集数据保持不变。"""
    import cv2
    import numpy as np
    import serial
    from pymycobot import MyCobot280
    import cv2_enumerate_cameras
    from importlib.metadata import version
    print(f"Python {sys.version.split()[0]}   OpenCV {cv2.__version__}   NumPy {np.__version__}"
          f"   pymycobot {version('pymycobot')}   pyserial {serial.VERSION}")
    for _, group, name, _ in TASKS.values():
        path = script_path(group, name)
        sys.path.insert(0, str(path.parent))
        try:
            module = runpy.run_path(str(path))
            if group >= "08":
                module["common"].load_calibration()
                parser = module["build_parser"]()
                for mode in ["probe", "measure", "export"] + (["manual"] if group == "11" else []):
                    parser.parse_args([mode])
        finally:
            sys.path.pop(0)
            sys.modules.pop("common", None)
    print("[通过] 20 个脚本入口、4 份实验标定配置及实验参数")
    with tempfile.TemporaryDirectory(dir=ROOT, prefix="测试 ") as temp:
        from matplotlib.figure import Figure
        fig = Figure()
        fig.subplots().plot([0, 1], [1, 0])
        fig.savefig(Path(temp) / "绘图.png")
        print("[通过] 中文路径读写与离线绘图")
        sys.path.insert(0, str(script_path("07", "handeye_solve").parent))
        try:
            import handeye_solve as solver
            with contextlib.redirect_stdout(io.StringIO()):
                original = solver.cfg.RESULT_JSON
                solver.cfg.RESULT_JSON = str(Path(temp) / "sample.json")
                try:
                    solver.main()
                    sample = json.loads(Path(solver.cfg.RESULT_JSON).read_text(encoding="utf-8"))
                finally:
                    solver.cfg.RESULT_JSON = original
        finally:
            sys.path.pop(0)
        count = sample["num_samples"]
        spread = sample["board_spread_norm_mm"]
        if count != 21 or not 0 < spread < 3:
            raise RuntimeError(f"随包样本结果异常，{count} 组，离散度 {spread} mm。")
        print(f"[通过] 随包样本 {count}/21 组可解算，标定板位置离散度 {spread} mm")
    print("软件自检完成。未连接机械臂或打开相机。")


def install_driver():
    """仅用户选择时，由系统安装与 USB 设备匹配的签名驱动。"""
    if MAC:
        print("在「系统信息 → USB」确认设备，重新插拔后选 L 查找 /dev/cu.*。"
              "若只有 USB 设备而无串口，请按芯片型号向厂商获取匹配当前 Mac 的驱动。")
        return
    print("1  CH9102 / CH343       2  CH340 / CH341")
    driver = {"1": "ch343ser", "2": "ch341ser"}.get(input("选择芯片（回车返回）> ").strip())
    if driver:
        inf = Path(__file__).resolve().parent / "drivers" / driver / (driver + ".inf")
        if not inf.is_file():
            raise FileNotFoundError("缺少驱动，请完整解压离线包。")
        print("请在 Windows 管理员提示中确认安装，完成后重新插拔设备并选 L 查看。")
        os.startfile(str(Path(os.environ["SystemRoot"]) / "System32" / "pnputil.exe"),
                     "runas", f'/add-driver "{inf}" /install')


def dispatch(key, args):
    """执行单次菜单操作，出错时保留诊断信息。"""
    try:
        if key in ("T", "--CHECK"):
            self_check()
        elif key in ("L", "--DEVICES"):
            list_devices()
        elif key == "D":
            install_driver()
        elif key in TASKS:
            return run_task(key, args)
        else:
            raise ValueError("请输入菜单中的编号。")
        return 0
    except KeyboardInterrupt:
        print("\n已取消。")
        return 130
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"\n[提示] {exc}")
    except Exception:
        traceback.print_exc()
    return 1


def main():
    """命令行传编号直接启动，双击时循环显示菜单。"""
    os.environ["MPLBACKEND"] = "Agg"
    os.environ.pop("MYCOBOT_HANDEYE_DIR", None)
    if len(sys.argv) > 1:
        if sys.argv[1] != "--menu":
            return dispatch(sys.argv[1].upper(), sys.argv[2:])
    while True:
        print("\n  myCobot 280 M5    |    " + ("macOS" if MAC else "Windows") + " 便携实验室\n")
        for key, (label, _, _, _) in TASKS.items():
            print(f"  {key:>2}   {label}")
        print("\n   T   软件自检（无需设备）     L   查看串口与相机")
        print("   D   Mac 串口排查             Q   退出" if MAC else "   D   安装离线串口驱动         Q   退出")
        choice = input("\n输入编号或字母 > ").strip().upper()
        if choice == "Q":
            return 0
        if choice:
            code = dispatch(choice, [])
            if code:
                print(f"操作未完成（退出码 {code}）。")
            input("\n按回车返回菜单…")


if __name__ == "__main__":
    if sys.argv[1:] == ["--gui"]:
        try:
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from gui import main as show_gui
            sys.exit(show_gui())
        except Exception as exc:
            if MAC:
                traceback.print_exc()
                sys.exit("控制台启动失败，请完整解压。可用 MENU.command 查看文字菜单。")
            import ctypes
            ctypes.windll.user32.MessageBoxW(None,
                f"控制台启动失败\n{exc}\n\n请完整解压新版离线包。也可双击 MENU.cmd 进入文字菜单。", "机械臂实验室", 16)
            sys.exit(1)
    try:
        sys.exit(main())
    except (EOFError, KeyboardInterrupt):
        print("\n已退出。")
        sys.exit(0 if len(sys.argv) == 1 else 1)

