"""Shared serial boundary for the bundled pymycobot 4.0.8. No camera or GUI imports."""
from contextlib import contextmanager
import math
from functools import wraps
import os
import time
import threading

_stop_lock = threading.RLock()

BAUD = 115200
def default_port():
    return os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")


DEFAULT_PORT = default_port()


def _ack_timeouts():
    from pymycobot.common import ProtocolCode as P
    return {
        P.SEND_ANGLE: 0.6, P.SEND_COORD: 0.6, P.SET_GRIPPER_VALUE: 0.6,
        P.SEND_ANGLES: 0.6,
        P.SEND_COORDS: 0.6,
        P.SET_GRIPPER_STATE: 0.6,
        P.CLEAR_ERROR_INFO: 0.6,
        P.STOP: 0.8,
        P.PAUSE: 0.8,
        P.RESUME: 0.8,
        P.SET_FRESH_MODE: 0.6,
        P.GET_ANGLES: 0.5,
        P.GET_COORDS: 0.5,
        P.GET_ANGLES_PLAN: 0.5,
        P.GET_COORDS_PLAN: 0.5,
        P.IS_POWER_ON: 0.5,
        P.IS_PAUSED: 0.5,
        P.IS_MOVING: 0.5,
        P.IS_IN_POSITION: 0.5,
        P.GET_ERROR_INFO: 0.5,
        P.GET_FRESH_MODE: 0.5,
        P.IS_ALL_SERVO_ENABLE: 0.5,
        P.IS_FREE_MODE: 0.5,
        P.GET_GRIPPER_VALUE: 0.5,
    }


def log(message):
    print(message, flush=True)


def stop_robot(mc, retries=3, delay=0.15, force=False):
    """Serialize GUI and session shutdown. Ordinary cancellation cannot interrupt STOP."""
    with _stop_lock:
        if not force and getattr(mc, "_stop_confirmed", False) is True:
            return 1
        last = ""
        for attempt in range(max(1, retries)):
            try:
                ack = mc.stop()
                if ack == 1:
                    mc._stop_confirmed = True
                    return 1
                last = f"应答 {ack}"
            except Exception as exc:
                last = str(exc)
            if attempt + 1 < retries:
                threading.Event().wait(delay)
        raise RuntimeError(f"未收到停止确认（已尝试 {retries} 次：{last}）")


def single_exchange(mc, real_command, genre):
    """Inside SDK lock. One frame only, no implicit replay on ambiguous acknowledgement."""
    from pymycobot.common import ProtocolCode as P
    if genre != P.STOP:
        if hasattr(mc, "check_cancelled"):
            mc.check_cancelled()
        mc._stop_confirmed = False
    mc._serial_port.reset_input_buffer()
    mc._write(mc._flatten(real_command))
    if genre != P.STOP:
        log(f"[串口] 已写入 0x{genre:02X}，等待控制器应答")
    data = mc._read(genre)
    if not data or bytes(data) != bytes((0xFE, 0xFE, 3, genre, 1, 0xFA)):
        raise RuntimeError(f"未收到成功应答，执行状态未知。回包 {data!r}")
    return 1


def connect_robot(port, baud):
    # The SDK uses the concrete class name for model-specific limits.
    from pymycobot import MyCobot280 as SDK
    from pymycobot.common import ProtocolCode as P, read as sdk_read

    timeouts = _ack_timeouts()

    class MyCobot280(SDK):
        """Keep the SDK encoder, validation, GUI events and lock. Never replay a target."""

        def _read(self, genre, *args, **kwargs):
            # Windows default read timeout in pymycobot 4.0.8 is only 0.15s for MyCobot280.
            # Only inject timeout when calling the real serial reader so test doubles stay unchanged.
            if "timeout" not in kwargs and genre in timeouts and SDK._read is sdk_read:
                kwargs["timeout"] = timeouts[genre]
            return super()._read(genre, *args, **kwargs)

        def _res(self, real_command, has_reply, genre):
            if genre in (P.SEND_ANGLES, P.SEND_COORDS, P.SET_GRIPPER_STATE, P.STOP, P.RESUME, P.CLEAR_ERROR_INFO):
                return single_exchange(self, real_command, genre)
            return super()._res(real_command, has_reply, genre)

    return MyCobot280(port, baud)


@contextmanager
def session(args):
    """One connection per task. Read-only checks never stop, resume or clear errors."""
    log(f"[串口连接] {args.port} @ {args.baud}")
    mc = connect_robot(args.port, args.baud)
    try:
        if os.environ.get("MYCOBOT_MENU") == "1" and args.cmd != "inspect":
            recover_stationary(mc, quiet=True)
        yield mc
    except BaseException:
        if args.cmd != "inspect":
            try:
                stop_robot(mc)
                log("[停止] 控制器已应答，已取消后续动作（myCobot 280 停止后可能保持暂停=1）")
            except Exception as exc:
                log(f"[警告] 停止未确认，请立即检查现场并在必要时断电。{exc}")
        raise
    finally:
        mc.close()


def vector(values, label):
    if (not isinstance(values, (list, tuple)) or len(values) != 6 or
            not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
        raise RuntimeError(f"{label}无效：{values}")
    return list(values)


def read_value(fn, label, delays=(0.20, 0.35, 0.60, 0.80)):
    """Retry a read-only query only on transient comm glitches (-1/None)."""
    val = None
    for attempt in range(len(delays) + 1):
        val = fn()
        if not (val is None or (type(val) is int and val == -1)):
            return val
        if attempt < len(delays):
            log(f"[通信提示] {label} 回读瞬时异常（{val}），重试 {attempt + 1}/{len(delays)}")
            time.sleep(delays[attempt])
    return val


def read_vector(fn, label, delays=(0.20, 0.35, 0.60, 0.80)):
    """Retry a read-only 6-element vector query only on transient -1/None glitches."""
    return vector(read_value(fn, label, delays), label)


def read_coords(mc):
    return read_vector(mc.get_coords, "实测位姿")


def motion_state(mc):
    """Fail immediately on real safety states; retry transient comm glitches (-1/None)."""
    delays = (0.20, 0.35, 0.60, 0.80)
    for attempt in range(len(delays) + 1):
        power, paused = mc.is_power_on(), mc.is_paused()
        moving, error = mc.is_moving(), mc.get_error_information()
        # Real fault / pause / power-off states must never be retried.
        if power == 0 or paused == 1 or (type(error) is int and error > 0):
            raise RuntimeError(f"上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}。请检查控制器")
        if power == 1 and paused == 0 and moving in (0, 1) and error == 0:
            return moving
        if attempt < len(delays):
            log(f"[通信提示] 状态回读瞬时异常（上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}），"
                f"重试 {attempt + 1}/{len(delays)}")
            time.sleep(delays[attempt])
            continue
        raise RuntimeError(f"上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}。请检查控制器通信")


def _check_flag(label, fn, expected, fault_msg):
    """Fail immediately on a real wrong state; retry transient comm glitches (-1/None)."""
    val = read_value(fn, label)
    if val == expected:
        return val
    if val in (-1, None):
        raise RuntimeError(f"{fault_msg}（{label} 回读异常={val}）")
    raise RuntimeError(f"{fault_msg}（{label}={val}）")


def _servo_diag(mc):
    detail = []
    per = getattr(mc, "is_servo_enable", None)
    if callable(per):
        try:
            states = {i: per(i) for i in range(1, 7)}
            bad = [f"J{i}={v}" for i, v in states.items() if v != 1]
            detail.append("异常关节 " + ",".join(bad) if bad else f"单轴 {states}")
        except Exception:
            pass
    temps = getattr(mc, "get_servo_temps", None)
    if callable(temps):
        try:
            t = temps()
            if isinstance(t, list) and len(t) == 6:
                detail.append(f"温度 {t}°C")
        except Exception:
            pass
    return "；".join(detail)


def _check_servo_enable(mc):
    """Confirm transient 0/-1 from IS_ALL_SERVO_ENABLE before aborting; persistent 0 always stops."""
    delays = (0.20, 0.40, 0.60)
    val = mc.is_all_servo_enable()
    if val == 1:
        return 1
    for attempt, delay in enumerate(delays, 1):
        log(f"[通信提示] 六轴使能回读 {val}（可能是内部舵机总线瞬时忙），复核 {attempt}/{len(delays)}")
        time.sleep(delay)
        val = mc.is_all_servo_enable()
        if val == 1:
            time.sleep(0.08)
            second = mc.is_all_servo_enable()
            if second == 1:
                log("[通信提示] 六轴使能已连续两次复核为 1，继续执行")
                return 1
            val = second
    diag = _servo_diag(mc)
    suffix = f"；{diag}" if diag else ""
    raise RuntimeError(f"请检查六轴使能和拖动模式（六轴使能={val}{suffix}）")


def check_ready(mc):
    if motion_state(mc):
        raise RuntimeError("机械臂仍在运动，未发送新目标")
    _check_servo_enable(mc)
    _check_flag("拖动模式", mc.is_free_mode, 0, "请检查六轴使能和拖动模式")
    _check_flag("末端类型", mc.get_end_type, 0, "需要基座坐标系和法兰末端，请检查控制器设置")
    _check_flag("参考系", mc.get_reference_frame, 0, "需要基座坐标系和法兰末端，请检查控制器设置")


def prepare_robot(mc):
    check_ready(mc)
    mode = read_value(mc.get_fresh_mode, "刷新模式")
    if mode == 1:
        mc.set_fresh_mode(0)
        mode = read_value(mc.get_fresh_mode, "刷新模式")
    if mode != 0:
        raise RuntimeError(f"无法确认插补模式，回读 {mode}，未发送目标")
    log("[控制器] 已确认上电、静止、六轴使能、插补模式 0")


def report(mc):
    """Include the controller plan separately from the actual measured pose."""
    log(f"[诊断] 上电 {mc.is_power_on()}，暂停 {mc.is_paused()}，运动 {mc.is_moving()}，"
        f"错误码 {mc.get_error_information()}，刷新模式 {mc.get_fresh_mode()}")
    log(f"[诊断] 六轴使能 {mc.is_all_servo_enable()}，拖动 {mc.is_free_mode()}，"
        f"参考系 {mc.get_reference_frame()}，末端类型 {mc.get_end_type()}")
    log(f"[实测] 关节 {read_vector(mc.get_angles, '实测关节')}，末端 {read_coords(mc)}")
    log(f"[规划] 关节 {mc.get_angles_plan()}，末端 {mc.get_coords_plan()}")

def controlled(function):
    """Own one connection for a physical command. Never connect for the 08 camera-only probe."""
    @wraps(function)
    def execute(args):
        try:
            if args.cmd == "probe" and getattr(args, "move", True) is False:
                return function(args, None)
            if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v, float)):
                raise ValueError("参数必须是有限数值")
            with session(args) as mc:
                result = function(args, mc)
                if result:
                    raise RuntimeError("本次任务已取消或未完成")
                return 0
        except KeyboardInterrupt:
            log("[中断] 已取消后续动作")
            return 130
        except Exception as exc:
            log(f"[错误] {exc}")
            return 1
    return execute


def recover_stationary(robot, quiet=False, check_stop=lambda: None, register=lambda: None,
                       command_lock=None, send_stop=stop_robot):
    """只允许从静止状态恢复或清除可恢复错误码，不重发实验目标。"""
    command_lock = command_lock or threading.RLock()
    def sample():
        delays = (0.20, 0.35, 0.60, 0.80)
        for attempt in range(len(delays) + 1):
            check_stop()
            state = (robot.is_power_on(), robot.is_moving(), robot.is_paused(),
                     robot.get_error_information())
            power, moving, paused, err = state
            if type(err) is int and err not in (0, -1, 32, 33, 34):
                raise RuntimeError(f"错误码 {err}，禁止自动清错。请检查现场和设备")
            # Real unsafe states fail immediately without retry; let caller print specific error-code message.
            if power == 0 or moving == 1:
                raise RuntimeError(f"状态异常，上电、运动、暂停、错误码分别为 {state}")
            if power == 1 and moving == 0 and paused in (0, 1) and type(err) is int and err >= 0:
                break
            if attempt < len(delays) and (power == -1 or moving == -1 or paused == -1 or err == -1):
                log(f"[通信提示] 恢复状态回读瞬时异常 {state}，重试 {attempt + 1}/{len(delays)}")
                time.sleep(delays[attempt])
                continue
            raise RuntimeError(f"状态异常，上电、运动、暂停、错误码分别为 {state}")
        angles = None
        for attempt in range(len(delays) + 1):
            check_stop()
            angles = robot.get_angles()
            if isinstance(angles, list) and len(angles) == 6 and all(
                    isinstance(v, (int, float)) and math.isfinite(v) for v in angles):
                return paused, err, angles
            if attempt < len(delays):
                log(f"[通信提示] 六轴角度回读异常 ({angles})，重试 {attempt + 1}/{len(delays)}")
                time.sleep(delays[attempt])
        raise RuntimeError(f"六轴角度回读失败（{angles}）")

    paused, err, baseline = sample()
    initial_error = err
    initial_pause = paused
    if not paused and err == 0:
        if not quiet:
            print("控制器未暂停且无错误码，没有发送停止、清错或恢复指令。", flush=True)
        return
    register()
    def verify():
        cur_paused, cur_err, angles = sample()
        if cur_paused and not initial_pause:
            raise RuntimeError("恢复期间出现新暂停，停止操作")
        if cur_err and cur_err != initial_error:
            raise RuntimeError(f"恢复过程中出现新错误 {cur_err}，禁止继续")
        if any(abs(a - b) > .5 for a, b in zip(angles, baseline)):
            raise RuntimeError("关节角变化超过 0.5°，请检查现场")
        return cur_paused, cur_err

    if paused:
        print("已暂停，先停止旧动作。预期六轴保持原位。", flush=True)
        check_stop()
        with command_lock:
            if send_stop(robot, force=True) != 1:
                raise RuntimeError("未收到停止确认，不发送恢复指令")
        time.sleep(.45)
        for _ in range(3):
            time.sleep(.12)
            paused, err = verify()
    paused, err = verify()
    if err != 0:
        print(f"检测到错误码 {err}，正在清除错误寄存器…", flush=True)
        check_stop()
        robot.clear_error_information()
        time.sleep(.15)
        paused, err = verify()
        if err != 0:
            raise RuntimeError(f"错误码 {err} 未能清除，请检查现场或重启控制器")
    paused, err = verify()
    if err:
        raise RuntimeError("错误未解除，禁止恢复")
    if paused:
        print("已确认静止，准备解除暂停。若出现意外运动请立即断电。", flush=True)
        with command_lock:
            check_stop()
            robot._stop_confirmed = False
            ack = robot.resume()
            if ack != 1:
                raise RuntimeError(f"恢复应答异常（{ack}），请重新诊断")
            try:
                robot._stop_confirmed = False
            except Exception:
                pass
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
