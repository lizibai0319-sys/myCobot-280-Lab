"""GUI 的独立实验进程。标准输入只接收按键和停止请求，脚本按任务表选择。"""
import base64
import builtins
import json
import math
import os
from pathlib import Path
import queue
import runpy
import sys
import tempfile
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from catalog import ACTIONS
import launcher

events = queue.Queue(maxsize=1)
cancel = threading.Event()
armed = threading.Event()
active = []
command_lock = threading.Lock()
last_frame = 0.
wire = sys.stdout


class Cancelled(BaseException):
    pass


def emit(kind, data):
    wire.write("\n@@GUI " + json.dumps([kind, data], ensure_ascii=False) + "\n")
    wire.flush()


def pipe_chunks():
    if os.name != "nt":
        while chunk := os.read(0, 2048):
            yield chunk
        return
    import ctypes
    import msvcrt
    from ctypes import wintypes
    pipe = wintypes.HANDLE(msvcrt.get_osfhandle(0))
    available = wintypes.DWORD()
    while ctypes.windll.kernel32.PeekNamedPipe(pipe, None, 0, None, ctypes.byref(available), None):
        if not available.value:
            cancel.wait(.02)
            continue
        chunk = os.read(0, min(available.value, 2048))
        if not chunk:
            return
        yield chunk


def watch():
    """GUI 关闭或管道断开也走停止流程，单次至多保留一个待处理键。"""
    buf = b""
    try:
        for chunk in pipe_chunks():
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if line == b"stop":
                    return
                if armed.is_set() and len(line)==1 and line in b"qawsedrftgyhcxp?+":
                    try:
                        events.put_nowait((time.monotonic(), line.decode()))
                    except queue.Full:
                        pass
    finally:
        cancel.set()
        for robot in list(active):
            try:
                with command_lock:
                    robot.stop()
            except Exception:
                pass


def check_stop():
    if cancel.is_set():
        raise Cancelled


def key_for(seconds):
    check_stop()
    try:
        when, key = events.get(timeout=max(.001, seconds))
        if time.monotonic()-when < .4:
            return "\r" if key=="+" else key
    except queue.Empty:
        pass
    check_stop()
    return ""


def read_prompt(prompt=""):
    print(prompt, flush=True)
    while True:
        key = key_for(.1)
        if key in ("q","x","\r"):
            return key.strip()


def display(title, frame, force=False):
    """限制预览帧率。图像仅在两个本机进程之间传递。"""
    global last_frame
    check_stop()
    if not force and time.monotonic() - last_frame < .075:
        return
    import cv2
    last_frame = time.monotonic()
    ok, image = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 84])
    if ok:
        emit("image", base64.b64encode(image).decode("ascii"))


ERROR_REASONS = {
    32: "运动学逆解无解",
    33: "直线运动无相邻解（常见于接近伸直奇异点或边界时执行直线移动）",
    34: "直线运动无相邻解",
}


def describe_error(err):
    if err in ERROR_REASONS:
        return f"{err}（{ERROR_REASONS[err]}）"
    if isinstance(err, int) and 1 <= err <= 6:
        return f"{err}（J{err} 关节超出限位）"
    if isinstance(err, int) and 16 <= err <= 19:
        return f"{err}（触发碰撞保护）"
    return str(err)


def check_controller(robot, require_ready):
    """诊断和运动共用只读查询，异常或未知状态都不能启动运动。"""
    power, moving, paused = robot.is_power_on(), robot.is_moving(), robot.is_paused()
    err = robot.get_error_information()
    print(f"[控制器] 上电 {power}  运动 {moving}  暂停 {paused}  错误码 {err}", flush=True)
    issues = []
    for label, value, normal, reason in (
        ("上电", power, 1, "机械臂未上电，请检查底座和外接电源"),
        ("运动", moving, 0, "机械臂仍在运动，请等待停稳"),
        ("暂停", paused, 0, "控制器已暂停。请先清场，再使用顶部的「解除暂停」"),
    ):
        if value not in (0, 1):
            issues.append(f"{label}状态回读异常（{value}），请检查通信")
        elif value != normal:
            issues.append(reason)
    if err != 0:
        issues.append(f"控制器错误码回读为 {describe_error(err)}，请先清场确认安全，再使用顶部「解除暂停」清除或重启控制器")
    if issues:
        detail = "。".join(issues)
        if require_ready:
            raise SystemExit("[未启动] " + detail)
        print("[提示] " + detail, flush=True)


def install_bridge(action):
    import cv2
    from pymycobot import MyCobot280
    from pymycobot.common import ProtocolCode as P

    cv2.imshow = display
    cv2.waitKey = lambda ms: ord(key_for(ms / 1000) or "\xff")
    for name in ("namedWindow","resizeWindow","destroyWindow","destroyAllWindows"):
        setattr(cv2, name, lambda *a, **kw: None)
    # 原实验使用 isatty() 决定是否等待确认。GUI 必须保留所有交互门槛。
    sys.stdin.isatty = lambda: True
    builtins.input = read_prompt
    # 管道只能由 watch 读取。03 直接取事件，08–11 使用 cv2.waitKey。
    sys.stdin.read_gui_key = key_for

    def sleep(seconds):
        if cancel.wait(max(0., seconds)):
            raise Cancelled
    time.sleep = sleep
    init = MyCobot280.__init__
    exchange = MyCobot280._mesg

    def connect(robot, *args, **kwargs):
        if not action.devices or not ("R" in action.devices or "S" in action.devices):
            raise RuntimeError("此操作不使用串口")
        check_stop()
        init(robot, *args, **kwargs)
        if action.group in ("08", "09", "10", "11"):
            robot.check_cancelled = check_stop
        if action.moving:
            check_stop()
            clear_pause(robot, quiet=True)
        if action.moving or action.key=="1":
            check_stop()
            check_controller(robot, action.moving)
        if action.moving:
            angles = robot.get_angles()
            if not isinstance(angles,list) or len(angles)!=6 or robot.get_error_information()!=0:
                raise RuntimeError("机械臂角度或错误状态异常，请先运行 01 诊断。")
            if action.claw:
                for attempt in range(3):
                    val = robot.get_gripper_value()
                    if type(val) is int and 0 <= val <= 100:
                        break
                    if attempt < 2:
                        time.sleep(.12)
                else:
                    raise RuntimeError(f"夹爪读数 {val} 无效，未启动动作。请检查夹爪。")
            if robot not in active:
                active.append(robot)
        check_stop()

    def message(robot, code, *args, **kw):
        if code != P.STOP:
            check_stop()
        if code == P.SEND_ANGLE:
            emit("motion", f"J{args[0]} 将转到 {args[1][0]/100:g}°")
        elif code == P.SEND_ANGLES:
            emit("motion", "六轴目标 °   " + "  /  ".join(f"{v/100:g}" for v in args[0]))
        elif code == P.SEND_COORDS:
            emit("motion", "末端目标 XYZ mm   " + "  /  ".join(f"{v/10:g}" for v in args[0][:3]))
        elif code in (P.SET_GRIPPER_VALUE, P.SET_GRIPPER_STATE):
            emit("motion", ("夹爪目标开度值 " + str(args[0])) if code == P.SET_GRIPPER_VALUE
                 else {0:"夹爪即将打开",1:"夹爪即将闭合"}.get(args[0],"夹爪状态变化"))
        if code != P.STOP:
            check_stop()
        result = exchange(robot,code,*args,**kw)
        if code == P.GET_ANGLES and isinstance(result,list) and len(result)==6:
            emit("angles",result)
        if code == P.GET_COORDS and isinstance(result,list) and len(result)==6:
            emit("coords",result)
        return result

    MyCobot280.__init__ = connect
    MyCobot280._mesg = message


def run(action, params, port, camera, simulation):
    """每次从登记的参数生成 argv，不接收任意命令或代码。"""
    os.environ.pop("MYCOBOT_HANDEYE_DIR", None)
    if simulation:
        if action.group > "06":
            raise ValueError("仅支持 01–06 的离线回归")
        import simulate
        if not action.jog:
            print("模拟回归使用临时文件和虚拟设备，按脚本默认参数自动演练。")
            with tempfile.TemporaryDirectory() as td:
                simulate.run(action.key, Path(td), emit)
                if action.key=="2":
                    import cv2
                    import numpy as np
                    frame=cv2.imdecode(np.fromfile(Path(td)/"相机.jpg",np.uint8),1)
                    cv2.putText(frame,"SIMULATION / TEST FRAME",(110,250),
                                cv2.FONT_HERSHEY_SIMPLEX,.9,(245,245,245),2,cv2.LINE_AA)
                    display("",frame,True)
            return
        simulate.interactive()
        print("点动练习使用虚拟设备和示意画面。照片只写入临时目录。")
    if action.command == "sample":
        launcher.self_check()
        return
    args = action.arguments(params)
    path = action.path
    os.chdir(path.parent)
    sys.path.insert(0, str(path.parent))
    if simulation:
        os.environ["MYCOBOT_PORT"]="SIMULATED"
        if action.key=="12":
            scratch = tempfile.TemporaryDirectory(prefix="模拟点动 ")
            args.extend(["--out-dir",scratch.name])
    elif "S" in action.devices or action.moving:
        if port not in [p.device for p in launcher.serial_ports()]:
            raise RuntimeError("串口不存在，请刷新设备并重新选择。")
        os.environ["MYCOBOT_PORT"] = port
    if not simulation and "C" in action.devices:
        if not any([c.index,c.name,c.path]==camera for c in launcher.camera_devices()):
            raise RuntimeError("相机列表已变化，请刷新后重新选择。")
        os.environ["MYCOBOT_CAM"] = str(camera[0])
        if action.group != "05":
            args.extend(["--cam",str(camera[0])])
    if action.group == "07":
        work = path.parent / "portable_data"
        os.environ["MYCOBOT_HANDEYE_DIR"] = str(work)
        if action.key in ("15","16") and not (work/"images"/"coords.json").is_file():
            raise RuntimeError("还没有新样本，请先进行点动采集，或选随包样本验证。")
    os.environ["MPLBACKEND"]="Agg"
    os.environ["MYCOBOT_GUI"]="1"
    sys.argv = [str(path),*args]
    install_bridge(action)
    check_stop()
    armed.set()
    emit("ready",True)
    try:
        runpy.run_path(str(path),run_name="__main__")
    except SystemExit as e:
        if e.code:
            raise
    finally:
        armed.clear()
    if action.key in ("2","13","15"):
        import cv2
        import numpy as np
        pic = {"2":"camera_test.jpg","13":"probe/frame.png","15":"portable_data/_debug_tags.png"}[action.key]
        if Path(pic).is_file():
            display("",cv2.imdecode(np.fromfile(pic,np.uint8),1),True)


def clear_pause(robot, quiet=False):
    """只允许从静止状态恢复或清除可恢复错误码，不重发实验目标。"""
    def sample():
        check_stop()
        state = (robot.is_power_on(), robot.is_moving(), robot.is_paused(),
                 robot.get_error_information())
        power, moving, paused, err = state
        if power != 1 or moving != 0 or paused not in (0, 1) or type(err) is not int or err < 0:
            raise RuntimeError(f"状态异常，上电、运动、暂停、错误码分别为 {state}")
        angles = robot.get_angles()
        if not isinstance(angles, list) or len(angles) != 6 or not all(
                isinstance(v, (int, float)) and math.isfinite(v) for v in angles):
            raise RuntimeError("六轴角度回读失败")
        return paused, err, angles

    paused, err, baseline = sample()
    if quiet and err not in (0, 32, 33, 34):
        raise RuntimeError(f"错误码 {describe_error(err)}，禁止自动清错。请先检查现场和设备")
    if not paused and err == 0:
        if not quiet:
            print("控制器未暂停且无错误码，没有发送停止、清错或恢复指令。", flush=True)
        return
    if robot not in active:
        active.append(robot)
    def verify():
        cur_paused, cur_err, angles = sample()
        if any(abs(a - b) > .5 for a, b in zip(angles, baseline)):
            raise RuntimeError("关节角变化超过 0.5°，请检查现场")
        return cur_paused, cur_err

    if paused:
        print("已暂停，先停止旧动作。预期六轴保持原位。", flush=True)
        check_stop()
        if robot.stop() != 1:
            raise RuntimeError("未收到停止确认，不发送恢复指令")
        time.sleep(.45)
        for _ in range(3):
            time.sleep(.12)
            paused, err = verify()
    if err != 0:
        print(f"检测到错误码 {describe_error(err)}，正在清除错误寄存器…", flush=True)
        check_stop()
        robot.clear_error_information()
        time.sleep(.15)
        paused, err = verify()
        if err != 0:
            raise RuntimeError(f"错误码 {describe_error(err)} 未能清除，请检查现场或重启控制器")
    if paused:
        print("已确认静止，准备解除暂停。若出现意外运动请立即断电。", flush=True)
        with command_lock:
            check_stop()
            if robot.resume() != 1:
                raise RuntimeError("恢复应答异常，请重新诊断")
        for _ in range(8):
            check_stop()
            if robot.is_moving() != 0:
                raise RuntimeError("恢复后无法确认静止，请检查现场")
            time.sleep(.06)
    for _ in range(3):
        cur_paused, cur_err = verify()
        if cur_paused != 0 or cur_err != 0:
            raise RuntimeError(f"控制器仍未恢复（暂停 {cur_paused}，错误码 {cur_err}）")
    print("复位与清错完成，连续三次确认静止、暂停 0、错误码 0。", flush=True)


def recover(port, automatic=False):
    from pymycobot import MyCobot280
    if not port or port not in [p.device for p in launcher.serial_ports()]:
        raise SystemExit("请刷新设备后重新选择机械臂串口。")
    check_stop()
    robot = MyCobot280(port,115200)
    try:
        clear_pause(robot, quiet=automatic)
    except BaseException:
        if robot in active:
            with command_lock:
                robot.stop()
        raise
    finally:
        if robot in active:
            active.remove(robot)
        robot.close()


def main():
    request = json.loads(sys.argv[1])
    if not request["simulation"] or ACTIONS[request["index"]].jog:
        threading.Thread(target=watch,daemon=True).start()
    try:
        if request.get("recovery"):
            if request["simulation"]:
                raise SystemExit("模拟模式不能解除实机暂停")
            try:
                recover(request["port"])
            except Exception as exc:
                print(f"[解除暂停未完成] {exc}。请检查现场并重新诊断。")
                return 1
        else:
            run(ACTIONS[request["index"]],request["params"],request["port"],
                request["camera"],request["simulation"])
    except Cancelled:
        return 130
    finally:
        for robot in active:
            try:
                if robot._serial_port.is_open:
                    if cancel.is_set() or sys.exc_info()[0] is not None:
                        robot.stop()
                    else:
                        robot.get_angles()
                        robot.get_coords()
                    robot.close()
            except (Exception, Cancelled):
                pass
    return 130 if cancel.is_set() else 0


if __name__ == "__main__":
    sys.exit(main())

